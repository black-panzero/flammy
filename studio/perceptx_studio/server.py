"""Studio hub: WebSocket API (/ui, /phone) per protocol/STUDIO_API.md, command routing, relays."""
from __future__ import annotations

import asyncio
import collections
import json
import logging
import math
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Optional, Set

from websockets.asyncio.server import ServerConnection, broadcast, serve

from . import __version__, protocol as P, registry
from .http_static import StaticServer
from .link import RobotLink
from .logs import LogBuffer
from .missions import MissionRunner, Places
from .phone import PhoneLink
from .recorder import Recorder
from .sim_robot import TERRAINS, SimRobot
from .sims import load_sim, sim_status
from .trainer import Trainer

log = logging.getLogger("studio.server")

STUDIO_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = STUDIO_DIR.parent
UI_STATE_HZ = 30.0
UI_JOINTS_HZ = 20.0


@dataclass
class Config:
    http_port: int = 8080
    ws_port: int = 8765
    host: str = "0.0.0.0"
    robot_addr: str = "auto"
    sim: bool = False
    web_dir: Path = STUDIO_DIR / "web"
    data_dir: Path = STUDIO_DIR / "data"
    repo_root: Path = REPO_ROOT
    robot_port: int = 4210
    sim_port: int = 4211
    sim_host: str = "127.0.0.1"
    http: bool = True
    robot: str = "flamy"                                  # active robot at startup (--robot)
    sim_factory: Optional[Callable[[], Any]] = None       # override for the startup robot's sim
    sim_factories: Dict[str, Callable[[], Any]] = field(default_factory=dict)  # per-robot overrides


class Studio:
    def __init__(self, cfg: Config, logbuf: Optional[LogBuffer] = None) -> None:
        self.cfg = cfg
        self.logbuf = logbuf or LogBuffer()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self._loop_thread = 0
        self.ui: Set[ServerConnection] = set()
        self.robots = registry.load_robots(cfg.repo_root / "robots")
        ids = [r["id"] for r in self.robots]
        if ids and cfg.robot not in ids:
            log.warning("unknown robot %r (have %s); using %s", cfg.robot, ", ".join(ids), ids[0])
        self.robot_id = cfg.robot if cfg.robot in ids or not ids else ids[0]
        self.schema = registry.params_schema(self.manifest())
        self.link = RobotLink(self._on_link_frame, self._send_link, robot_port=cfg.robot_port,
                              sim_addr=("127.0.0.1", cfg.sim_port))
        self.link.rtt_param_id = self._rtt_param_id()
        f = self.sim_factory(self.robot_id)
        self.sim = SimRobot(host=cfg.sim_host, port=cfg.sim_port, factory=f, on_change=self._send_sim)
        self.sim.robot_id = self.robot_id
        self.last_joints: Optional[Dict[str, Any]] = None
        self._last_ui_joints = 0.0
        self._sim_wanted = cfg.sim  # the operator is working against the sim (kept across robot switches)
        self.phone = PhoneLink()
        self.recorder = Recorder(cfg.data_dir)
        self.trainer = Trainer(cfg.repo_root, cfg.data_dir, self.broadcast)
        self.places = Places(cfg.data_dir)
        self.missions = MissionRunner(self, self.places, self.broadcast)
        self.direct = False             # user explicitly connected UDP → don't route via phone
        self.last_state: Optional[Dict[str, Any]] = None
        self.last_info: Optional[Dict[str, Any]] = None
        self._rx_times: Dict[str, Deque[float]] = {"link": collections.deque(), "phone": collections.deque()}
        self._last_ui_state = 0.0
        self._ws_server: Any = None
        self._http: Optional[StaticServer] = None
        self._tasks: list = []
        self._last_link_msg: Optional[str] = None
        self._phone_missions: Set[str] = set()

    # ================================================================ lifecycle
    async def start(self) -> None:
        self.loop = asyncio.get_running_loop()
        self._loop_thread = threading.get_ident()
        self.logbuf.sink = self._log_sink
        self.cfg.data_dir.mkdir(parents=True, exist_ok=True)
        self._ws_server = await serve(self._ws_handler, self.cfg.host, self.cfg.ws_port,
                                      ping_interval=5, ping_timeout=20, max_size=8 << 20)
        self.ws_port = self._ws_server.sockets[0].getsockname()[1]
        if self.cfg.http:
            self._http = StaticServer(self.cfg.web_dir, self.cfg.host, self.cfg.http_port, self.ws_port,
                                      robots_dir=self.cfg.repo_root / "robots")
            self._http.start()
        log.info("websocket API on ws://localhost:%d/ui and /phone", self.ws_port)
        self._tasks.append(asyncio.create_task(self._status_loop()))
        if self.cfg.sim:
            await self.start_sim()
            if self.sim.running:
                await self.link.connect("sim")
        elif self.cfg.robot_addr and self.cfg.robot_addr != "none":
            await self.link.connect("real", self.cfg.robot_addr)

    async def stop(self) -> None:
        log.info("shutting down")
        for t in self._tasks:
            t.cancel()
        await self.missions.shutdown()
        await self.trainer.shutdown()
        await self.link.close()
        await asyncio.to_thread(self.sim.stop)
        self.recorder.stop()
        if self._ws_server is not None:
            self._ws_server.close()
            await self._ws_server.wait_closed()
        if self._http is not None:
            await asyncio.to_thread(self._http.stop)
        self.logbuf.sink = None

    async def start_sim(self, scenario: Optional[str] = None) -> bool:
        ok = await asyncio.to_thread(self.sim.start, scenario)
        if not ok:
            self.logbuf.add("error", f"{self.manifest().get('name', self.robot_id)} sim unavailable: {self.sim.error}",
                            "studio")
        return ok

    # ================================================================ robots
    def manifest(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        rid = robot_id or self.robot_id
        return next((r for r in self.robots if r["id"] == rid), {"id": rid, "name": rid})

    def holonomic(self) -> bool:
        return (self.manifest().get("drive") or {}).get("interface") == "holonomic"

    def joint_names(self) -> list:
        return [str(j) for j in self.manifest().get("joints") or []]

    def sim_factory(self, robot_id: str) -> Callable[[], Any]:
        if robot_id in self.cfg.sim_factories:
            f = self.cfg.sim_factories[robot_id]
        elif robot_id == self.cfg.robot and self.cfg.sim_factory is not None:
            f = self.cfg.sim_factory
        else:
            return load_sim(robot_id, self.cfg.repo_root)

        def factory() -> Any:  # tag test/override factories with the robot they build
            return f()
        factory.robot_id = robot_id  # type: ignore[attr-defined]
        return factory

    def _rtt_param_id(self) -> int:
        ids = [p["id"] for p in self.schema]
        return 20 if 20 in ids or not ids else ids[0]

    def _sim_available(self, robot_id: str) -> tuple:
        if robot_id in self.cfg.sim_factories or (robot_id == self.cfg.robot and self.cfg.sim_factory):
            return True, None
        return sim_status(robot_id, self.cfg.repo_root)

    def robots_summary(self) -> list:
        out = []
        for r in self.robots:
            ok, why = self._sim_available(r["id"])
            out.append({**r, "sim_available": ok, "sim_error": why})
        return out

    def robot_message(self) -> Dict[str, Any]:
        ok, why = self._sim_available(self.robot_id)
        m = self.manifest()
        return {"type": "robot", "active": self.robot_id, "name": m.get("name", self.robot_id),
                "drive": m.get("drive") or {}, "holonomic": self.holonomic(), "joints": self.joint_names(),
                "params_schema": self.schema, "sim_available": ok, "sim_error": why}

    async def select_robot(self, robot_id: str) -> None:
        """Make another robot active: stop the sim → new factory → start (if the sim was in use)."""
        if robot_id not in {r["id"] for r in self.robots}:
            raise ValueError(f"unknown robot {robot_id!r}")
        if robot_id == self.robot_id:
            self.broadcast(self.robot_message())
            self._send_link()
            self._send_sim()
            return
        on_sim = self.sim.running or self.link.target == "sim" or self._sim_wanted
        self.missions.abort()
        await asyncio.to_thread(self.sim.stop)
        if self.link.target == "sim":
            await self.link.close()
        self.robot_id = robot_id
        self.schema = registry.params_schema(self.manifest())
        self.link.rtt_param_id = self._rtt_param_id()
        self.sim.set_factory(self.sim_factory(robot_id), robot_id)
        self.last_state = self.last_info = self.last_joints = None
        name = self.manifest().get("name", robot_id)
        self.logbuf.add("info", f"active robot: {name}", "studio")
        self.broadcast(self.robot_message())
        if on_sim:
            self._sim_wanted = True
            if await self.start_sim():
                await self.link.connect("sim")
            else:
                self._send_sim()
        self._send_link()

    # ================================================================ broadcast helpers
    def broadcast(self, msg: Dict[str, Any]) -> None:
        if self.loop is not None and threading.get_ident() != self._loop_thread:
            self.loop.call_soon_threadsafe(self.broadcast, msg)
            return
        if self.ui:
            broadcast(self.ui, json.dumps(msg, separators=(",", ":"), default=_json_default))

    def _log_sink(self, entry: Dict[str, Any]) -> None:
        self.broadcast(entry)

    def transport(self) -> str:
        if self.direct and self.link.connected:
            return "udp"
        if self.phone.owns_robot:
            return "via_phone"
        return "udp" if self.link.target != "none" else "none"

    def link_status(self) -> Dict[str, Any]:
        tr = self.transport()
        if tr == "via_phone":
            src = (self.phone.last_state or {}).get("src")
            return {"type": "link", "target": "sim" if src == P.SRC_SIM else "real", "transport": tr,
                    "addr": f"phone {self.phone.name}" + (f" ({self.phone.addr})" if self.phone.addr else ""),
                    "rtt_ms": self.phone.rtt_ms, "connected": True, "robot": self.robot_id}
        st = self.link.status()
        return {"type": "link", "target": st["target"], "transport": tr, "addr": st["addr"],
                "rtt_ms": st["rtt_ms"], "connected": st["connected"], "robot": self.robot_id}

    def _send_link(self) -> None:
        msg = self.link_status()
        self._last_link_msg = json.dumps(msg)
        self.broadcast(msg)

    def _send_sim(self) -> None:
        self.broadcast({"type": "sim", **self.sim.status()})

    def _send_recording(self) -> None:
        self.broadcast({"type": "recording", **self.recorder.status()})

    async def _status_loop(self) -> None:
        while True:
            await asyncio.sleep(1.0)
            msg = self.link_status()
            if json.dumps(msg) != self._last_link_msg or self.link.connected:
                self._send_link()
            if self.sim.running:
                self._send_sim()
            if self.recorder.active:
                self._send_recording()

    # ================================================================ robot telemetry
    def _on_link_frame(self, fr: P.Frame, addr: Any) -> None:
        t = fr.type
        try:
            d = P.to_dict(fr)
        except Exception as e:
            log.debug("undecodable frame 0x%02x: %s", t, e)
            return
        if t == P.STATE:
            self._on_state(d, "link")
        elif t == P.PARAM:
            self.broadcast({"type": "param", "id": d["id"], "name": registry.param_name(d["id"], self.schema),
                            "value": d["value"]})
        elif t == P.JOINTS:
            self._on_joints(d)
        elif t == P.INFO:
            self.last_info = d
            self.broadcast(d)
        elif t == P.LOG:
            self.logbuf.add(d["level"], d["text"], "robot")
        elif t == P.ACK:
            if d["status"] != 0:
                why = {1: "refused", 2: "bad payload", 3: "not owner"}.get(d["status"], str(d["status"]))
                tn = P.TYPE_NAMES.get(d["acked_type"], hex(d["acked_type"]))
                self.logbuf.add("warn", f"robot {why}: {tn}", "robot")

    def _on_joints(self, d: Dict[str, Any]) -> None:
        angles = d.get("angles_rad") or []
        names = self.joint_names()
        if len(names) != len(angles):
            names = (names + [f"j{i}" for i in range(len(names), len(angles))])[:len(angles)]
        msg = {"type": "joints", "robot": self.robot_id, "names": names, "angles_rad": angles}
        self.last_joints = msg
        now = time.monotonic()
        if now - self._last_ui_joints >= 1.0 / UI_JOINTS_HZ - 0.002:
            self._last_ui_joints = now
            self.broadcast(msg)

    def _on_state(self, d: Dict[str, Any], source: str) -> None:
        now = time.monotonic()
        q = self._rx_times[source]
        q.append(now)
        while q and now - q[0] > 1.0:
            q.popleft()
        active = "phone" if self.transport() == "via_phone" else "link"
        if source != active:
            return
        d["type"] = "state"
        d["rx_hz"] = len(q)
        self.last_state = d
        self.recorder.state(d)
        if now - self._last_ui_state >= 1.0 / UI_STATE_HZ - 0.002:
            self._last_ui_state = now
            self.broadcast(d)

    # ================================================================ command routing
    def _phone_cmd(self, msg: Dict[str, Any]) -> None:
        asyncio.ensure_future(self.phone.send(msg))

    def robot_drive(self, v: float, w: float, vy: float = 0.0) -> None:
        """v, vy in m/s, w in rad/s. DRIVE3 when strafing (vy != 0) or the robot is holonomic."""
        three = vy != 0.0 or self.holonomic()
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "drive", "v": v, "w": w, **({"vy": vy} if three else {})})
        else:
            self.link.drive(v * 1000.0, w * 1000.0, vy * 1000.0 if three else None)

    def robot_estop(self) -> None:
        """ESTOP on every path we have."""
        self.link.estop()
        if self.phone.connected:
            self._phone_cmd({"type": "estop"})
        if self.sim.running and self.link.target != "sim":
            self.sim.estop()
        self.missions.abort()
        self.logbuf.add("warn", "E-STOP", "studio")

    def robot_arm(self, on: bool) -> None:
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "arm", "on": on})
        else:
            self.link.send(P.ARM, P.arm(on))

    def robot_mode(self, mode: str) -> None:
        if mode not in P.MODES:
            raise ValueError(f"unknown mode {mode!r}")
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "mode", "mode": mode})
        else:
            self.link.send(P.MODE, P.mode(P.MODES.index(mode)))

    def robot_param_set(self, pid: int, value: float) -> None:
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "param_set", "id": pid, "name": registry.param_name(pid, self.schema),
                             "value": value})
        else:
            self.link.param_set(pid, value)

    def robot_param_save(self) -> None:
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "param_save"})
        else:
            self.link.send(P.PARAM_SAVE)

    # RobotIO for the Studio-side mission planner
    def latest_state(self) -> Optional[Dict[str, Any]]:
        return self.last_state

    def mission_drive(self, v: float, w: float) -> None:
        self.robot_drive(v, w)

    def mission_arm_balance(self) -> None:
        self.robot_arm(True)
        if "balance" in (self.manifest().get("capabilities") or ["balance"]):
            self.robot_mode("balance")

    async def _ensure_robot(self) -> bool:
        """For Studio missions: make sure some robot is linked (auto-start the sim if nothing is)."""
        if self.link.connected or self.transport() == "via_phone":
            return True
        if self.link.target == "none":
            if not await self.start_sim():
                return False
            await self.link.connect("sim")
        for _ in range(30):
            if self.link.connected and self.last_state is not None:
                return True
            await asyncio.sleep(0.1)
        return self.link.connected

    # ================================================================ websocket
    async def _ws_handler(self, ws: ServerConnection) -> None:
        path = ws.request.path.split("?", 1)[0].rstrip("/") if ws.request else ""
        if path == "/ui":
            await self._ui_session(ws)
        elif path == "/phone":
            await self._phone_session(ws)
        else:
            await ws.close(1008, "use /ui or /phone")

    async def _ui_session(self, ws: ServerConnection) -> None:
        for msg in self._welcome():
            await ws.send(json.dumps(msg, separators=(",", ":"), default=_json_default))
        self.ui.add(ws)
        log.info("UI client connected (%d total)", len(self.ui))
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    if not isinstance(msg, dict):
                        raise ValueError("not an object")
                except ValueError as e:
                    self.logbuf.add("warn", f"bad UI message: {e}", "studio")
                    continue
                try:
                    await self.handle_ui(msg)
                except (ValueError, KeyError) as e:  # bad request from the UI: no traceback
                    log.warning("UI %s rejected: %s", msg.get("type"), e)
                    self.logbuf.add("error", f"{msg.get('type')} failed: {e}", "studio")
                except Exception as e:
                    log.exception("UI %s failed", msg.get("type"))
                    self.logbuf.add("error", f"{msg.get('type')} failed: {e}", "studio")
        finally:
            self.ui.discard(ws)
            log.info("UI client disconnected (%d left)", len(self.ui))

    def _welcome(self) -> list:
        out: list = [
            {"type": "hello", "studio_version": __version__, "robots": self.robots_summary(),
             "active_robot": self.robot_id, "params_schema": self.schema},
            self.robot_message(),
            self.link_status(),
            {"type": "sim", **self.sim.status()},
            self.phone.status(),
            {"type": "recording", **self.recorder.status()},
            self.places.message(),
        ]
        if self.last_info:
            out.append(self.last_info)
        for pid, value in sorted(self.link.params.items()):
            out.append({"type": "param", "id": pid, "name": registry.param_name(pid, self.schema), "value": value})
        out += self.logbuf.snapshot()
        out += self.missions.history
        if self.missions.busy and self.missions.current:
            out.append(self.missions.current.message())
        out += [{"type": "train", **j} for j in self.trainer.jobs.values()]
        if self.last_state:
            out.append(self.last_state)
        if self.last_joints:
            out.append(self.last_joints)
        return out

    async def handle_ui(self, msg: Dict[str, Any]) -> None:
        t = msg.get("type")
        if t in ("drive", "estop", "arm", "mode", "claim", "param_set", "param_save", "connect", "mission", "say",
                 "robot"):
            self.recorder.command(msg)
        if t == "drive":
            v, w, vy = _num(msg.get("v")), _num(msg.get("w")), _num(msg.get("vy"))
            self.robot_drive(v, w, vy)
        elif t == "robot":
            if msg.get("action", "select") != "select":
                raise ValueError(f"unknown robot action {msg.get('action')!r}")
            await self.select_robot(str(msg.get("id")))
        elif t == "estop":
            self.robot_estop()
        elif t == "arm":
            self.robot_arm(bool(msg.get("on")))
        elif t == "mode":
            self.robot_mode(str(msg.get("mode")))
        elif t == "claim":
            self.link.send(P.CLAIM, P.claim(bool(msg.get("force"))))
            if self.link.target != "none":
                self.direct = True
            self._send_link()
        elif t == "param_set":
            key = msg["id"] if msg.get("id") is not None else msg.get("name")
            try:
                pid = registry.resolve_param(key, self.schema)
            except (KeyError, ValueError):
                raise ValueError(f"{self.manifest().get('name', self.robot_id)} has no param {key!r}") from None
            self.robot_param_set(pid, _num(msg.get("value")))
        elif t == "param_save":
            self.robot_param_save()
        elif t == "connect":
            await self._connect(str(msg.get("target", "sim")), msg.get("addr"))
        elif t == "record":
            if msg.get("on"):
                self.recorder.start({"link": self.link_status(), "robot": self.robot_id})
            else:
                self.recorder.stop()
            self._send_recording()
        elif t == "sim":
            await self._sim_action(msg)
        elif t == "train":
            self.trainer.start(str(msg.get("kind")), msg.get("config") or {})
        elif t == "mission":
            await self._mission(msg)
        elif t == "place":
            pose = None
            if self.last_state:
                x, y, h = self.last_state.get("x_mm", 0) / 1000, self.last_state.get("y_mm", 0) / 1000, \
                    math.radians(self.last_state.get("heading_deg", 0))
                pose = (x, y, h)
            err = self.places.apply(msg, pose)
            if err:
                self.logbuf.add("warn", err, "studio")
            self.broadcast(self.places.message())
            if self.phone.connected:
                await self.phone.send({k: v for k, v in msg.items()})
        elif t == "say":
            if not await self.phone.send({"type": "say", "text": str(msg.get("text", ""))}):
                self.logbuf.add("warn", "say: no phone connected", "studio")
        else:
            self.logbuf.add("warn", f"unknown UI message type {t!r}", "studio")

    async def _connect(self, target: str, addr: Optional[str]) -> None:
        if target == "none":
            self.direct = False
            await self.link.close()
            return
        if target == "sim" and not self.sim.running:
            if not await self.start_sim():
                self._send_link()
                return
        if target not in ("sim", "real"):
            raise ValueError(f"unknown target {target!r}")
        self._sim_wanted = target == "sim"
        self.direct = True
        self.last_state = None
        await self.link.connect(target, addr)

    async def _sim_action(self, msg: Dict[str, Any]) -> None:
        action = msg.get("action")
        scenario = msg.get("scenario")
        if action == "start":
            self._sim_wanted = True
            if await self.start_sim(scenario) and self.link.target in ("none", "sim") and not self.link.connected:
                await self.link.connect("sim")
        elif action == "stop":
            self._sim_wanted = False
            await asyncio.to_thread(self.sim.stop)
        elif action == "reset":
            self.sim.reset(scenario)
        elif action == "push":
            self.sim.push(_num(msg.get("force_n"), 2.0), _num(msg.get("duration_s"), 0.2))
            self.logbuf.add("info", f"sim push {_num(msg.get('force_n'), 2.0):.1f} N", "studio")
        elif action == "terrain":
            name = str(msg.get("name", ""))
            if name not in TERRAINS:
                raise ValueError(f"unknown terrain {name!r} (use {', '.join(TERRAINS)})")
            self.sim.set_terrain(name)
            if not hasattr(self.sim.sim, "set_terrain") and self.sim.running:
                self.logbuf.add("info", f"{self.manifest().get('name')} sim has no terrains", "studio")
        else:
            raise ValueError(f"unknown sim action {action!r}")
        if msg.get("phone_mass_g") is not None:  # optional extra used by the Simulation page
            self.sim.set_phone_mass(_num(msg.get("phone_mass_g"), 174.0))
            self.sim.phone_mass_g = _num(msg.get("phone_mass_g"), 174.0)
        if scenario and action == "push":
            self.sim.scenario = scenario
        self._send_sim()

    async def _mission(self, msg: Dict[str, Any]) -> None:
        action = msg.get("action")
        if action == "start":
            text = str(msg.get("text", "")).strip()
            if self.phone.connected:
                mid = self.missions.new_id()
                self._phone_missions.add(mid)
                await self.phone.send({"type": "mission", "action": "start", "text": text, "id": mid})
                self.broadcast({"type": "mission", "id": mid, "title": text, "status": "queued",
                                "steps": [{"label": "Sent to Flamy's brain (phone)", "status": "done"}],
                                "report": {}})
                return
            if not await self._ensure_robot():
                self.broadcast({"type": "mission", "id": self.missions.new_id(), "title": text, "status": "failed",
                                "steps": [], "report": {"text": "no robot or simulation available",
                                                        "verdict": "failure", "confidence": 1.0}})
                return
            self.missions.start(text)
        elif action == "abort":
            aborted = self.missions.abort()
            if self.phone.connected:
                await self.phone.send({"type": "mission", "action": "abort", "id": msg.get("id")})
            elif not aborted:
                self.logbuf.add("info", "no mission running", "studio")
        else:
            raise ValueError(f"unknown mission action {action!r}")

    async def _phone_session(self, ws: ServerConnection) -> None:
        attached = False
        try:
            async for raw in ws:
                try:
                    msg = json.loads(raw)
                    if not isinstance(msg, dict):
                        raise ValueError("not an object")
                except ValueError:
                    continue
                t = msg.get("type")
                if t == "hello":
                    if self.phone.connected and self.phone.ws is not ws:
                        log.info("new phone replaces %s", self.phone.name)
                    self.phone.attach(ws, msg)
                    attached = True
                    self.broadcast(self.phone.status())
                    self._send_link()
                    continue
                if not attached:  # tolerate phones that skip hello
                    self.phone.attach(ws, {})
                    attached = True
                    self.broadcast(self.phone.status())
                self._handle_phone(msg)
        finally:
            if self.phone.detach(ws):
                self.broadcast(self.phone.status())
                self._send_link()

    def _handle_phone(self, msg: Dict[str, Any]) -> None:
        t = msg.get("type")
        if t == "state":
            was = self.transport()
            self.phone.on_state(msg)
            self._on_state(dict(msg), "phone")
            if self.transport() != was:
                self._send_link()
        elif t in ("phone_frame", "phone_pose", "speech", "emote", "info", "param"):
            self.broadcast(msg)
            if t in ("speech", "emote"):
                self.recorder.event(t, msg)
        elif t == "mission":
            self.recorder.event("mission", msg)
            self.broadcast(msg)
        elif t == "places":
            self.places.replace(msg.get("places") or [])
            self.broadcast(self.places.message())
        elif t == "log":
            self.logbuf.add(msg.get("level", "info"), msg.get("text", ""), "phone", msg.get("t"))
        elif t == "phone":
            self.phone.update_status(msg)
            self.broadcast(self.phone.status())
        else:
            log.debug("phone sent unknown %r", t)


def _num(x: Any, default: float = 0.0) -> float:
    try:
        v = float(x)
    except (TypeError, ValueError):
        return default
    return v if math.isfinite(v) else default


def _json_default(o: Any) -> Any:
    if isinstance(o, (bytes, bytearray)):
        return o.hex()
    if isinstance(o, Path):
        return str(o)
    return str(o)
