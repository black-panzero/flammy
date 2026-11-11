"""Studio hub: WebSocket API (/ui, /phone) per protocol/STUDIO_API.md, command routing, relays."""
from __future__ import annotations

import asyncio
import collections
import json
import logging
import math
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Optional, Set

from websockets.asyncio.server import ServerConnection, broadcast, serve

from . import __version__, protocol as P, registry
from . import setup as setup_mod
from .firmware import FirmwareRunner, SerialError
from .http_static import StaticServer
from .link import RobotLink
from .logs import LogBuffer
from .missions import MissionRunner, Places
from .phone import PhoneLink
from .recorder import Recorder
from .sim_robot import TERRAINS, SimRobot
from .sims import load_sim, sim_status
from .trainer import Trainer
from .arena import Arena
from .tune import TuneError, TuneStore, live_params
from .workspace import Workspace, data_layout, discover, migrate_legacy

log = logging.getLogger("studio.server")

STUDIO_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = STUDIO_DIR.parent
UI_STATE_HZ = 30.0
UI_JOINTS_HZ = 20.0
UI_TELEM_HZ = 30.0   # imu / actuators relay (STUDIO_API.md)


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
    robot: Optional[str] = None                           # active robot at startup (--robot); None = last session
    sim_factory: Optional[Callable[[], Any]] = None       # override for the startup robot's sim
    sim_factories: Dict[str, Callable[[], Any]] = field(default_factory=dict)  # per-robot overrides
    pio: Optional[str] = None                             # firmware: pio executable (None = $PERCEPTX_PIO / ~/.local/bin / PATH)
    pio_lock: Optional[str] = None                        # firmware: shared flock file (None = /tmp/perceptx_pio.lock)


class Studio:
    def __init__(self, cfg: Config, logbuf: Optional[LogBuffer] = None) -> None:
        self.cfg = cfg
        self.logbuf = logbuf or LogBuffer()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self._loop_thread = 0
        self.ui: Set[ServerConnection] = set()
        self.data_root = Path(cfg.data_dir)
        self.ws_root, self.shared_dir = data_layout(self.data_root)
        self.migrated = migrate_legacy(self.data_root)
        self.workspaces: Dict[str, Workspace] = discover(cfg.repo_root, self.data_root)
        self.robots = [w.manifest for w in self.workspaces.values()]
        self.robot_id = self._startup_robot()
        self._start_robot = self.robot_id       # cfg.sim_factory belongs to this one
        self.schema = self.active.schema
        self.link = RobotLink(self._on_link_frame, self._send_link, robot_port=cfg.robot_port,
                              sim_addr=("127.0.0.1", cfg.sim_port))
        self.link.rtt_param_id = self._rtt_param_id()
        f = self.sim_factory(self.robot_id)
        self.sim = SimRobot(host=cfg.sim_host, port=cfg.sim_port, factory=f, on_change=self._send_sim)
        self.sim.robot_id = self.robot_id
        self.last_joints: Optional[Dict[str, Any]] = None
        self._last_ui_joints = 0.0
        self.last_telem: Dict[str, Dict[str, Any]] = {}      # "imu" / "actuators" -> last relayed message
        self._last_ui_telem: Dict[str, float] = {"imu": 0.0, "actuators": 0.0}
        self._telem_rx: Dict[str, Deque[float]] = {"imu": collections.deque(), "actuators": collections.deque()}
        self._sim_wanted = cfg.sim  # the operator is working against the sim (kept across robot switches)
        self.phone = PhoneLink()
        self.recorder = Recorder(self.active.data_dir)
        self.trainer = Trainer(self.broadcast, self.active)
        self.arena = Arena(self.broadcast, self.robot_id, log=lambda lv, tx: self.logbuf.add(lv, tx, "studio"))
        self.firmware = FirmwareRunner(self.broadcast, cfg.pio, cfg.pio_lock)
        self.places = Places(self.shared_dir)
        self.missions = MissionRunner(self, self.places, self._mission_emit)
        self.missions.history = self.active.mission_history()
        self._switching = False
        self._saved_addr: Optional[str] = None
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
        self.setup_run: Optional[setup_mod.SkillRun] = None   # the running (or last) setup skill
        self.current_move: Optional[str] = None                 # running expressive move (from the robot LOG)

    # ================================================================ lifecycle
    async def start(self) -> None:
        self.loop = asyncio.get_running_loop()
        self._loop_thread = threading.get_ident()
        self.logbuf.sink = self._log_sink
        self.cfg.data_dir.mkdir(parents=True, exist_ok=True)
        for d in ("datasets", "phone"):
            (self.shared_dir / d).mkdir(parents=True, exist_ok=True)
        self.active.ensure_dirs()
        self.active.touch_session(activated=True)
        if self.migrated:
            self.logbuf.add("info", f"moved {len(self.migrated)} item(s) of old studio/data into the workspace layout",
                            "studio")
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
        await asyncio.to_thread(self.arena.shutdown)
        await self.firmware.shutdown()
        self._remember_link()
        self.active.touch_session()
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

    # ================================================================ workspaces
    def _startup_robot(self) -> str:
        """--robot wins, else the workspace opened last (session.json), else the first in switcher order."""
        ids = list(self.workspaces)
        want = self.cfg.robot
        if want and want in ids:
            return want
        if want:
            log.warning("unknown robot %r (have %s)", want, ", ".join(ids) or "none")
        last = max(self.workspaces.values(), key=lambda w: w.session().get("activated_t") or 0.0, default=None)
        if last is not None and last.session().get("activated_t"):
            return last.id
        return ids[0] if ids else (want or "flamy")

    @property
    def active(self) -> Workspace:
        ws = self.workspaces.get(self.robot_id)
        if ws is None:  # no robots/ at all: a bare workspace so Studio still runs
            ws = self.workspaces[self.robot_id] = Workspace({"id": self.robot_id, "name": self.robot_id},
                                                            self.cfg.repo_root, self.data_root)
        return ws

    def manifest(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        rid = robot_id or self.robot_id
        ws = self.workspaces.get(rid)
        return ws.manifest if ws else {"id": rid, "name": rid}

    def holonomic(self) -> bool:
        return (self.manifest().get("drive") or {}).get("interface") == "holonomic"

    def joint_names(self) -> list:
        return [str(j) for j in self.manifest().get("joints") or []]

    def sim_factory(self, robot_id: str) -> Callable[[], Any]:
        if robot_id in self.cfg.sim_factories:
            f = self.cfg.sim_factories[robot_id]
        elif robot_id == self._start_robot and self.cfg.sim_factory is not None:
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
        if robot_id in self.cfg.sim_factories or (robot_id == self._start_robot and self.cfg.sim_factory):
            return True, None
        return sim_status(robot_id, self.cfg.repo_root)

    def robots_summary(self) -> list:
        out = []
        for rid, ws in self.workspaces.items():
            ok, why = self._sim_available(rid)
            out.append({**ws.manifest, "sim_available": ok, "sim_error": why})
        return out

    def ws_status(self, robot_id: str) -> str:
        """WorkspaceCard.status: "sim" | "online" (real robot linked) | "offline". Only the active one is live."""
        if robot_id != self.robot_id:
            return "offline"
        st = self.link_status()
        if st["connected"]:
            return "sim" if st["target"] == "sim" else "online"
        return "sim" if self.sim.running else "offline"

    def workspace_cards(self) -> list:
        return [ws.card(self.ws_status(rid), self._sim_available(rid)) for rid, ws in self.workspaces.items()]

    def workspace_message(self) -> Dict[str, Any]:
        return self.active.descriptor(self.ws_status(self.robot_id), self._sim_available(self.robot_id))

    def firmware_message(self) -> Dict[str, Any]:
        """`firmware`: the descriptor's firmware facts + pio path, history, current job and monitor state."""
        return {**self.active.firmware_message(), **self.firmware.status(self.active)}

    def robot_message(self) -> Dict[str, Any]:
        ok, why = self._sim_available(self.robot_id)
        m = self.manifest()
        return {"type": "robot", "active": self.robot_id, "name": m.get("name", self.robot_id),
                "drive": m.get("drive") or {}, "holonomic": self.holonomic(), "joints": self.joint_names(),
                "params_schema": self.schema, "sim_available": ok, "sim_error": why}

    def armed(self) -> bool:
        """The robot is armed (BALANCING / ACTIVE / ARMED_WAIT) per the latest live STATE."""
        if not (self.link.connected or self.transport() == "via_phone") or not self.last_state:
            return False
        return self.last_state.get("state_name") in ("balancing", "active", "armed_wait")

    def _remember_link(self) -> None:
        """Persist the active workspace's hardware address (link.json) when it is on a real robot."""
        st = self.link.status()
        if st["target"] == "real" and st["addr"] and st["addr"] != self._saved_addr:
            self._saved_addr = st["addr"]
            self.active.save_link("real", st["addr"])

    def _send_workspace_state(self) -> None:
        """Everything a page needs after connect / a switch: descriptor, robot, link, sim, setup, firmware."""
        self.broadcast(self.workspace_message())
        self.broadcast(self.robot_message())
        self._send_link()
        self._send_sim()
        self.broadcast(self.active.setup_message())
        self.broadcast(self.firmware_message())

    async def _reply(self, ws: Optional[ServerConnection], msg: Dict[str, Any]) -> None:
        if ws is None:
            self.broadcast(msg)
            return
        try:
            await ws.send(json.dumps(msg, separators=(",", ":"), default=_json_default))
        except Exception:  # client went away
            pass

    async def switch_workspace(self, robot_id: str, confirm: bool = False,
                               requester: Optional[ServerConnection] = None) -> str:
        """WORKSPACE_CONTRACT.md switch flow. Returns the workspace_switch status."""
        frm = self.robot_id
        if robot_id not in self.workspaces:
            await self._reply(requester, {"type": "workspace_switch", "status": "refused", "from": frm,
                                          "to": robot_id, "reason": f"unknown robot {robot_id!r}"})
            raise ValueError(f"unknown robot {robot_id!r}")
        if robot_id == frm:
            self._send_workspace_state()
            await self._reply(requester, {"type": "workspace_switch", "status": "ok", "from": frm, "to": robot_id,
                                          "reason": None})
            return "ok"
        if self._switching:
            await self._reply(requester, {"type": "workspace_switch", "status": "refused", "from": frm,
                                          "to": robot_id, "reason": "A switch is already in progress"})
            return "refused"
        if self.armed():
            await self._reply(requester, {"type": "workspace_switch", "status": "refused", "from": frm,
                                          "to": robot_id, "reason": "Disarm first"})
            return "refused"
        if self.firmware.flashing():
            await self._reply(requester, {"type": "workspace_switch", "status": "refused", "from": frm,
                                          "to": robot_id, "reason": "A firmware upload is running"})
            return "refused"
        if self.trainer.busy and not confirm:
            await self._reply(requester, {"type": "workspace_switch", "status": "confirm", "from": frm,
                                          "to": robot_id, "reason": "Training job running; switching stops it"})
            return "confirm"
        self._switching = True
        try:
            await self._do_switch(robot_id)
        finally:
            self._switching = False
        self.broadcast({"type": "workspace_switch", "status": "ok", "from": frm, "to": robot_id, "reason": None})
        return "ok"

    async def _do_switch(self, robot_id: str) -> None:
        old = self.active
        on_sim = self.sim.running or self.link.target == "sim" or self._sim_wanted
        # ---- teardown, in contract order
        self._remember_link()
        self.link.stop_drive()
        if self.recorder.active:
            self.recorder.stop()
            self._send_recording()
        if await self.trainer.stop_all():
            self.logbuf.add("info", f"{old.name} training stopped by the workspace switch", "studio")
        self.missions.abort()
        if self.setup_run and not self.setup_run.finished:
            self.setup_run.abort("workspace switched")
            self._finish_setup_run()
        self.firmware.monitor_stop()    # the serial port belongs to the robot we leave
        await asyncio.to_thread(self.sim.stop)
        await self.link.close()
        self.direct = False
        old.touch_session(on_sim=on_sim)
        # ---- activate
        self.robot_id = robot_id
        ws = self.active
        ws.ensure_dirs()
        ws.touch_session(activated=True)
        self.schema = ws.schema
        self.link.rtt_param_id = self._rtt_param_id()
        self.sim.set_factory(self.sim_factory(robot_id), robot_id)
        self.recorder.dir = ws.data_dir / "recordings"
        self.trainer.bind(ws)
        self.arena.set_robot(robot_id)
        self.missions.history = ws.mission_history()
        self.last_state = self.last_info = self.last_joints = None
        self.last_telem = {}
        self._saved_addr = None
        self.logbuf.add("info", f"active robot: {ws.name}", "studio")
        self.broadcast(self.robot_message())
        # ---- restore the link: sim if we were on sim, else this robot's last hardware address
        if on_sim:
            self._sim_wanted = True
            if await self.start_sim():
                await self.link.connect("sim")
        elif ws.last_addr():
            await self.link.connect("real", ws.last_addr())
        self._evaluate_checks(broadcast_changes=False)
        self._send_workspace_state()

    async def select_robot(self, robot_id: str) -> None:
        """The old `robot` select (alias of `workspace` select; same refusal rules)."""
        await self.switch_workspace(robot_id)

    def _mission_emit(self, msg: Dict[str, Any]) -> None:
        if msg.get("status") in ("done", "failed", "aborted"):
            self.active.save_mission(msg)
        self.broadcast(msg)

    def _param_snapshot(self) -> None:
        if not self.link.params:
            return
        try:
            TuneStore(self.active).save(time.strftime("PARAM_SAVE %Y-%m-%d %H:%M:%S"),
                                        live_params(self.link.params, self.schema), source="param_save")
        except TuneError as e:
            log.debug("param snapshot skipped: %s", e)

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
            if self.link.connected:
                self._remember_link()
            self._setup_tick()
            self._evaluate_checks()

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
        elif t in (P.IMU, P.ACTUATORS):
            self._on_telem(d, "link")
        elif t == P.INFO:
            self.last_info = d
            self.broadcast(d)
        elif t == P.LOG:
            self.logbuf.add(d["level"], d["text"], "robot")
            self._setup_log(d["text"])
            self._move_log(d["text"])
        elif t == P.ACK:
            if d["acked_type"] == P.SKILL:
                self._setup_ack(d["status"])
            if d["status"] != 0:
                why = {1: "refused", 2: "bad payload", 3: "not owner", 4: "unknown skill"}.get(d["status"], str(d["status"]))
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

    def _on_telem(self, d: Dict[str, Any], source: str) -> None:
        """FWP1 IMU / ACTUATORS (or the phone's relayed dicts) -> `imu` / `actuators` at <= 30 Hz + recorder."""
        kind = d.get("type")
        if kind not in ("imu", "actuators"):
            return
        active = "phone" if self.transport() == "via_phone" else "link"
        if source != active:
            return
        now = time.monotonic()
        q = self._telem_rx[kind]
        q.append(now)
        while q and now - q[0] > 1.0:
            q.popleft()
        if now - self._last_ui_telem[kind] < 1.0 / UI_TELEM_HZ - 0.002:
            return
        self._last_ui_telem[kind] = now
        msg = {k: v for k, v in d.items() if k not in ("seq", "src")}
        msg.update(type=kind, robot=self.robot_id, rx_hz=len(q))
        self.last_telem[kind] = msg
        self.recorder.event(kind, {k: v for k, v in msg.items() if k != "type"})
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

    def robot_stand(self, mode: Any, angle_deg: Any = None) -> None:
        """UI `stand` -> FWP1 STAND (mode stow/deploy/auto, rest angle from the ground in deg, 0 = param)."""
        if isinstance(mode, str):
            if mode not in P.STAND_MODES:
                raise ValueError(f"unknown stand mode {mode!r} (use {', '.join(P.STAND_MODES)})")
            m = P.STAND_MODES.index(mode)
        else:
            m = int(_num(mode, -1))
            if not 0 <= m < len(P.STAND_MODES):
                raise ValueError(f"unknown stand mode {mode!r}")
        ang = _num(angle_deg)
        if ang and not 1.0 <= ang <= 60.0:
            raise ValueError(f"stand angle_deg {ang} outside 1..60")
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "stand", "mode": P.STAND_MODES[m], "angle_deg": ang})
        else:
            self.link.send(P.STAND, P.stand(m, ang * 100.0))

    def robot_skill(self, skill: Any, action: Any = "start", arg: Any = None) -> None:
        """UI `skill` -> FWP1 SKILL. Turn args in deg -> cdeg, drive_straight in m -> mm."""
        if isinstance(skill, str) and not skill.lstrip("-").isdigit():
            if skill not in P.SKILL_IDS or skill in ("none", "catch"):
                raise ValueError(f"unknown skill {skill!r}")
            sid = P.SKILL_IDS[skill]
        else:
            sid = int(_num(skill, -1))
            if not 0 < sid < 256:
                raise ValueError(f"unknown skill {skill!r}")
        if isinstance(action, str):
            if action not in ("start", "stop"):
                raise ValueError(f"unknown skill action {action!r}")
            act = 1 if action == "start" else 0
        else:
            act = 1 if action is None or bool(action) else 0
        a = _num(arg)
        wire = a * 1000.0 if sid == P.SKILL_IDS["drive_straight"] else (
            a * 100.0 if sid in (P.SKILL_IDS["turn_left"], P.SKILL_IDS["turn_right"], P.SKILL_IDS["spin_in_place"])
            else a)
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "skill", "skill": P.SKILLS.get(sid, sid), "action": "start" if act else "stop",
                             **({"arg": a} if arg is not None else {})})
        else:
            self.link.send(P.SKILL, P.skill(sid, act, wire))

    def robot_move(self, name: Any, action: Any = "start", arg: Any = None) -> Dict[str, Any]:
        """UI / LLM `move` -> FWP1 SKILL(id, start|stop, arg) on the same link (and owner rules) as DRIVE.
        `name` is a manifest `moves:` name (or its id). Returns the resolved move row."""
        mv = self.active.moves()
        row = mv.get(str(name)) or next((r for r in mv.values() if str(r["id"]) == str(name)), None)
        if row is None:
            have = ", ".join(mv) or "none"
            raise ValueError(f"{self.manifest().get('name', self.robot_id)} has no move {name!r} (moves: {have})")
        act = "stop" if action in ("stop", 0, False) else "start"
        a = int(max(-32768, min(32767, _num(arg)))) if arg is not None else 0
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "move", "name": row["name"], "id": row["id"], "action": act,
                             **({"arg": a} if arg is not None else {})})
        else:
            self.link.send(P.SKILL, P.skill(row["id"], 1 if act == "start" else 0, a))
        return row

    def _move_log(self, text: str) -> None:
        """Robot LOG `move <name> start|done|stopped: <why>|refused: <why>` -> UI `move` status."""
        m = MOVE_LOG_RE.match(text)
        if not m:
            return
        name, what, why = m.group(1), m.group(2), (m.group(3) or "").strip()
        status = {"start": "running"}.get(what, what)
        self.current_move = name if status == "running" else (None if self.current_move == name else self.current_move)
        msg = {"type": "move", "robot": self.robot_id, "name": name, "status": status}
        if why:
            msg["reason"] = why
        self.recorder.event("move", msg)
        self.broadcast(msg)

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
                    await self.handle_ui(msg, ws)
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
             "active_robot": self.robot_id, "params_schema": self.schema,
             "workspaces": self.workspace_cards(), "active_workspace": self.robot_id},
            self.workspace_message(),
            self.robot_message(),
            self.link_status(),
            {"type": "sim", **self.sim.status()},
            self.active.setup_message(),
            *([self.setup_run.message()] if self.setup_run and self.setup_run.robot == self.robot_id else []),
            self.firmware_message(),
            *self.firmware.replay(self.robot_id),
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
        out += [{"type": "train", **j} for j in self.trainer.jobs_for(self.robot_id)]
        out.append(self.arena.status())
        if self.last_state:
            out.append(self.last_state)
        if self.last_joints:
            out.append(self.last_joints)
        out += [self.last_telem[k] for k in ("imu", "actuators") if k in self.last_telem]
        return out

    async def handle_ui(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        t = msg.get("type")
        if self.arena.handles(msg):          # arena, skills, skill_promote (studio/perceptx_studio/arena.py)
            for out in await asyncio.to_thread(self.arena.handle, msg):   # stop() may join the sim thread
                await self._reply(ws, out)
            return
        if t in ("drive", "estop", "arm", "mode", "claim", "param_set", "param_save", "connect", "mission", "say",
                 "robot", "workspace", "stand", "skill", "move"):
            self.recorder.command(msg)
        if t == "drive":
            v, w, vy = _num(msg.get("v")), _num(msg.get("w")), _num(msg.get("vy"))
            self.robot_drive(v, w, vy)
        elif t in ("workspace", "robot"):  # `robot` select = the old alias of `workspace` select
            if msg.get("action", "select") != "select":
                raise ValueError(f"unknown {t} action {msg.get('action')!r}")
            await self.switch_workspace(str(msg.get("id")), bool(msg.get("confirm")), ws)
        elif t == "setup":
            if msg.get("action", "set") != "set":
                raise ValueError(f"unknown setup action {msg.get('action')!r}")
            self.broadcast(self.active.set_setup(str(msg.get("step")), bool(msg.get("done"))))
        elif t == "action":  # setup-step actions: mode.<mode> | firmware.<action> | skill.<name> (STUDIO_API.md "Setup")
            await self._setup_action(msg, ws)
        elif t == "tune":
            await self._tune(msg, ws)
        elif t == "estop":
            self.robot_estop()
        elif t == "arm":
            self.robot_arm(bool(msg.get("on")))
        elif t == "mode":
            self.robot_mode(str(msg.get("mode")))
        elif t == "stand":
            self.robot_stand(msg.get("mode"), msg.get("angle_deg"))
        elif t == "skill":
            self.robot_skill(msg.get("skill"), msg.get("action", "start"), msg.get("arg"))
        elif t == "move":   # expressive moves / emotes (robot.yaml `moves:`; STUDIO_API.md "Moves")
            self.robot_move(msg.get("name"), msg.get("action", "start"), msg.get("arg"))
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
            self._param_snapshot()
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
        elif t == "firmware":
            await self._firmware(msg, ws)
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

    # ================================================================ setup (W4)
    def _robot_connected(self) -> bool:
        return bool(self.link.connected or self.transport() == "via_phone")

    async def _setup_action(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        """`action` {name, step?, confirm?, arg?, stop?, context?}: mode.<mode> | firmware.<action> | skill.<name>.

        context "setup" (default): the Setup page, physical hardware only: skills and modes need a real-robot link.
        context "sim": Simulate & Train runs the very same skill process against the sim robot; its results are
        kept separately and never tick Setup steps."""
        name = str(msg.get("name", ""))
        step = msg.get("step")
        step = str(step) if step is not None else None
        rid = self.robot_id
        context = "sim" if msg.get("context") == "sim" else "setup"
        if context == "sim":
            step = None  # a sim run never belongs to a Setup step

        async def refuse(reason: str, **extra: Any) -> None:
            await self._reply(ws, setup_mod.action_message(rid, name, "refused", step, reason=reason,
                                                           context=context, **extra))
        if not name.startswith("firmware.") and not msg.get("stop"):
            target = self.link_status()["target"] if self._robot_connected() else "none"
            if context == "setup" and target != "real":
                return await refuse("Setup is for the physical robot. Flash it, power it on and connect to it "
                                    "(run this check against the sim from Simulate & Train)")
            if context == "sim" and target != "sim":
                return await refuse("Start the sim robot first")
        if name.startswith("mode."):
            mode = name.split(".", 1)[1]
            if mode not in P.MODES:
                return await refuse(f"unknown mode {mode!r}")
            if not self._robot_connected():
                return await refuse("No robot connected: start the sim or connect to the robot first")
            self.robot_mode(mode)
            self.broadcast(setup_mod.action_message(rid, name, "done", step, [f"MODE {mode} sent"]))
        elif name.startswith("firmware."):
            act = name.split(".", 1)[1]
            if act not in ("build", "upload", "clean", "test"):
                return await refuse(f"unknown firmware action {act!r}")
            await self._firmware({"action": act, "env": msg.get("env"), "port": msg.get("port")}, ws)
            self.broadcast(setup_mod.action_message(rid, name, "done", step,
                                                    [f"firmware {act} started: progress on the Firmware page"]))
        elif name.startswith("skill."):
            await self._skill_action(name, name.split(".", 1)[1], step, msg, refuse)
        else:
            await refuse(f"unknown action {name!r} (use mode.<mode>, firmware.<action> or skill.<name>)")

    async def _skill_action(self, action: str, skill: str, step: Optional[str], msg: Dict[str, Any],
                            refuse: Callable[..., Any]) -> None:
        spec = self.active.skills().get(skill)
        if spec is None:
            return await refuse(f"{self.active.name} has no skill {skill!r}")
        run = self.setup_run
        if msg.get("stop"):
            if not self._robot_connected():
                return await refuse("No robot connected")
            self._send_skill(spec["id"], 0, 0)
            if not (run and not run.finished and run.name == skill):
                self.broadcast(setup_mod.action_message(self.robot_id, action, "done", step,
                                                        [f"SKILL {skill} stop sent"]))
            return
        if run and not run.finished:
            return await refuse(f"{run.spec['title']} is still running")
        connected = self._robot_connected()
        why = setup_mod.check_needs(spec, self.last_state if connected else None, connected, bool(msg.get("confirm")))
        if why:
            return await refuse(why[0], skill=skill, needs=spec["needs"], needs_confirm=why[1])
        arg = msg.get("arg")
        arg = int(_num(arg, spec["arg"])) if arg is not None else spec["arg"]
        self.setup_run = setup_mod.SkillRun(self.robot_id, spec, step, self.link_status()["target"])
        self.setup_run.context = "sim" if msg.get("context") == "sim" else "setup"
        self._send_skill(spec["id"], 1, arg)
        self.broadcast(self.setup_run.message())

    def _send_skill(self, sid: int, act: int, arg: int) -> None:
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "skill", "skill": sid, "action": "start" if act else "stop", "arg": arg})
        else:
            self.link.send(P.SKILL, P.skill(sid, act, max(-32768, min(32767, int(arg)))))

    def _setup_log(self, text: str) -> None:
        run = self.setup_run
        if run is None or run.finished or run.robot != self.robot_id:
            return
        if run.feed(text):
            self._finish_setup_run()
        else:
            self.broadcast(run.message())

    def _setup_ack(self, status: int) -> None:
        run = self.setup_run
        if run is None or run.finished or status == 0:
            return
        run.ack(status)
        if self.loop is not None:
            self.loop.call_later(0.45, self._setup_tick)

    def _setup_tick(self) -> None:
        run = self.setup_run
        if run is None or run.finished:
            return
        if run.timeout():
            if run.robot == self.robot_id and self._robot_connected():
                self._send_skill(run.spec["id"], 0, 0)
            self._finish_setup_run()
        elif run.settle():
            self._finish_setup_run()

    def _finish_setup_run(self) -> None:
        run = self.setup_run
        if run is None:
            return
        self.broadcast(run.message())
        if run.result is not None and run.status in ("done", "failed") \
                and run.result.get("reason") != "workspace switched":
            ws = self.workspaces.get(run.robot)
            if ws is not None:
                ws.save_skill_result(run.name, run.result)
        if run.robot == self.robot_id:
            self._evaluate_checks()

    def _evaluate_checks(self, broadcast_changes: bool = True) -> None:
        """Run every step's `check:` over live telemetry -> check_status, on a real-robot link only (Setup is for
        physical hardware). Off hardware every check is "unknown". Auto-pass (persist done, auto: true) when it
        passes; only skill results measured on the real robot count."""
        ws = self.active
        checks = ws.setup_checks()
        if not checks:
            return
        ls = self.link_status()
        connected, target = bool(ls["connected"]), ls["target"]
        if not (connected and target == "real"):
            new = {sid: {"status": "unknown", "error": "no hardware link"} for sid in checks}
            changed = new != ws.check_status
            ws.check_status = new
            if broadcast_changes and changed:
                self.broadcast(ws.setup_message())
            return
        results = {k: v for k, v in ws.skill_results().items() if isinstance(v, dict) and v.get("link") == target}
        ns = setup_mod.namespace(self.last_state if connected else None,
                                 self.last_telem.get("imu") if connected else None, target, connected,
                                 self.sim.running, results, live_params(self.link.params, self.schema))
        names = ws.check_names()
        new = {}
        for sid, expr in checks.items():
            st, err = setup_mod.run_check(expr, ns, names)
            new[sid] = {"status": st, "error": err}
        changed = new != ws.check_status
        ws.check_status = new
        steps = {str(s.get("id")): s for s in ws.ws.get("setup") or [] if isinstance(s, dict)}
        done = {s["id"]: s["done"] for s in ws.setup_steps()}
        auto = [sid for sid, c in new.items() if c["status"] == "pass" and not done.get(sid)]
        for sid in auto:
            ws.set_setup(sid, True, auto=True)
            self.logbuf.add("info", f"{ws.name} setup: '{sid}' passed its check ({checks[sid]})", "studio")
        if broadcast_changes and (changed or auto):
            self.broadcast(ws.setup_message())

    # ================================================================ tune (W4)
    async def _tune(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        """`tune` {action: snapshots|save|restore|delete|diff|export|import|apply_result, ...} (STUDIO_API.md "Tune")."""
        action = str(msg.get("action", ""))
        store = TuneStore(self.active)
        live = live_params(self.link.params, self.schema)
        rid = self.robot_id

        def result(**kw: Any) -> Dict[str, Any]:
            return {"type": "tune_result", "robot": rid, "action": action, "ok": True, **kw}
        try:
            if action == "snapshots":
                await self._reply(ws, self._tune_snapshots(store))
            elif action == "save":
                snap = store.save(str(msg.get("name") or ""), msg.get("params") or live, note=msg.get("note"))
                await self._reply(ws, result(snapshot=snap))
                self.broadcast(self._tune_snapshots(store))
            elif action == "restore":
                snap = store.find(str(msg.get("id") or msg.get("name") or ""))
                applied, skipped = self._apply_params(snap["params"], bool(msg.get("save")))
                await self._reply(ws, result(id=snap["id"], name=snap["name"], applied=applied, skipped=skipped,
                                             saved=bool(msg.get("save"))))
            elif action == "delete":
                snap = store.find(str(msg.get("id") or msg.get("name") or ""))
                store.delete(snap["id"])
                await self._reply(ws, result(id=snap["id"], name=snap["name"]))
                self.broadcast(self._tune_snapshots(store))
            elif action == "diff":
                a_ref = msg.get("a") or msg.get("name") or msg.get("id") or "@robot"
                b_ref = msg.get("b") or msg.get("against") or "@default"
                la, a = store.resolve(a_ref, live)
                lb, b = store.resolve(b_ref, live)
                await self._reply(ws, {"type": "tune_diff", "robot": rid, "a": a_ref, "b": b_ref, "a_name": la,
                                       "b_name": lb, **store.diff(a, b, bool(msg.get("all")))})
            elif action == "export":
                data = store.export(msg.get("id") or msg.get("name"), live)
                await self._reply(ws, result(data=data, filename=f"{rid}-params-{re_slug(data['name'])}.json"))
            elif action == "import":
                snap, skipped = store.import_(msg.get("data"), msg.get("name"), bool(msg.get("force")))
                await self._reply(ws, result(snapshot=snap, skipped=skipped))
                self.broadcast(self._tune_snapshots(store))
            elif action == "apply_result":
                label, params, skipped = store.training_params(msg.get("job_id"), msg.get("file"))
                if not self._robot_connected():
                    raise TuneError("No robot connected: start the sim or connect to the robot first")
                backup = store.save(f"before {label}", live, source="restore_backup") \
                    if live and msg.get("backup", True) else None
                applied, bad = self._apply_params(params, bool(msg.get("save")))
                snap = store.save(label, params, source="training") if msg.get("snapshot", True) else None
                await self._reply(ws, result(job=label, applied=applied, skipped=skipped + bad, params=params,
                                             backup=backup, snapshot=snap, saved=bool(msg.get("save"))))
                self.broadcast(self._tune_snapshots(store))
            else:
                raise TuneError(f"unknown tune action {action!r}")
        except TuneError as e:
            await self._reply(ws, {"type": "tune_result", "robot": rid, "action": action, "ok": False,
                                   "error": str(e)})

    def _tune_snapshots(self, store: TuneStore) -> Dict[str, Any]:
        return {"type": "tune_snapshots", "robot": self.robot_id, "snapshots": store.list()}

    def _apply_params(self, params: Dict[str, Any], save: bool) -> tuple:
        """PARAM_SET every known param (+ PARAM_SAVE). -> (applied count, [skipped names])."""
        if not self._robot_connected():
            raise TuneError("No robot connected: start the sim or connect to the robot first")
        applied, skipped = 0, []
        for k, v in params.items():
            try:
                pid = registry.resolve_param(k, self.schema)
            except (KeyError, ValueError):
                skipped.append(str(k))
                continue
            self.robot_param_set(pid, _num(v))
            applied += 1
        if save and applied:
            self.robot_param_save()
        return applied, skipped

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
        self.active.save_link(target, addr if target == "real" and addr and addr != "auto" else None)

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
            terrains = list(TERRAINS) + [t for t in (self.active.ws.get("sim") or {}).get("terrains") or []
                                         if t not in TERRAINS]
            if name not in terrains:
                raise ValueError(f"unknown terrain {name!r} (use {', '.join(terrains)})")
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

    async def _firmware(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        """Firmware page (STUDIO_API.md "Firmware"): build / upload / clean / test, cancel, ports, monitor."""
        action = str(msg.get("action", ""))
        fw, active = self.firmware, self.active

        def reply(m: Dict[str, Any]) -> None:
            asyncio.ensure_future(self._reply(ws, m))
        port = msg.get("port") or None
        if action in ("build", "upload", "clean", "test"):
            env = msg.get("env") or None
            job_id = fw.start(active, action, str(env) if env else None, str(port) if port else None,
                              armed=self.armed(), reply=reply)
            if job_id is None and action == "upload":
                self.logbuf.add("warn", f"{active.name} upload refused", "studio")
        elif action == "cancel":
            if not await fw.cancel():
                reply({"type": "firmware_job", "robot": active.id, "job_id": None, "action": "cancel",
                       "status": "refused", "reason": "no firmware job running"})
        elif action == "ports":
            reply(await fw.ports(active))
        elif action == "monitor":
            try:
                fw.monitor_start(active, str(port) if port else None, int(_num(msg.get("baud"))) or None)
            except SerialError as e:
                reply({"type": "firmware_monitor", "robot": active.id, "open": False, "port": port,
                       "baud": msg.get("baud"), "error": str(e)})
        elif action == "send":
            eol = {"lf": "\n", "crlf": "\r\n", "cr": "\r", "none": ""}.get(str(msg.get("eol", "lf")), "\n")
            try:
                fw.monitor_send(str(msg.get("line", "")), eol)
            except SerialError as e:
                reply({"type": "firmware_monitor", "robot": active.id, **fw.monitor_status(), "error": str(e)})
        elif action == "stop":
            if not fw.monitor_stop():
                reply({"type": "firmware_monitor", "robot": active.id, "open": False, "port": None, "baud": None,
                       "error": None})
        elif action == "status":
            reply(self.firmware_message())
            for m in fw.replay(active.id):
                reply(m)
        else:
            raise ValueError(f"unknown firmware action {action!r}")

    async def _mission(self, msg: Dict[str, Any]) -> None:
        action = msg.get("action")
        if action == "start":
            text = str(msg.get("text", "")).strip()
            if self.phone.connected:
                mid = self.missions.new_id()
                self._phone_missions.add(mid)
                await self.phone.send({"type": "mission", "action": "start", "text": text, "id": mid})
                self.broadcast({"type": "mission", "id": mid, "title": text, "status": "queued",
                                "steps": [{"label": f"Sent to {self.active.name}'s brain (phone)",
                                           "status": "done"}],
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
        elif t in ("imu", "actuators"):
            self._on_telem(dict(msg), "phone")
        elif t in ("phone_frame", "phone_pose", "speech", "emote", "info", "param"):
            self.broadcast(msg)
            if t in ("speech", "emote"):
                self.recorder.event(t, msg)
        elif t == "mission":
            self.recorder.event("mission", msg)
            if msg.get("status") in ("done", "failed", "aborted") and msg.get("id"):
                self.active.save_mission(msg)
            self.broadcast(msg)
        elif t == "places":
            self.places.replace(msg.get("places") or [])
            self.broadcast(self.places.message())
        elif t == "log":
            self.logbuf.add(msg.get("level", "info"), msg.get("text", ""), "phone", msg.get("t"))
            if self.transport() == "via_phone":
                self._setup_log(str(msg.get("text", "")))
                self._move_log(str(msg.get("text", "")))
        elif t == "phone":
            self.phone.update_status(msg)
            self.broadcast(self.phone.status())
        else:
            log.debug("phone sent unknown %r", t)


MOVE_LOG_RE = re.compile(r"^move (\w+) (start|done|stopped|refused)\b:?\s*(.*)$")


def re_slug(name: str) -> str:
    return re.sub(r"[^\w.-]+", "_", str(name)).strip("._")[:40] or "params"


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
