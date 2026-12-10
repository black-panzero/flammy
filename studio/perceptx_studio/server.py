"""Studio hub: WebSocket API (/ui, /phone, /face) per protocol/STUDIO_API.md, command routing, relays."""
from __future__ import annotations

import asyncio
import collections
import json
import logging
import math
import random
import re
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Deque, Dict, Optional, Set, Tuple

from websockets.asyncio.server import ServerConnection, broadcast, serve

from . import __version__, protocol as P, registry
from . import setup as setup_mod
from .firmware import FirmwareRunner, SerialError, glob_ports
from .http_static import StaticServer
from .link import RobotLink, parse_wifi_status, serial_port_of
from . import run_report
from .logs import LogBuffer
from .missions import MissionRunner, Places
from .pathplan import Geometry, Odometer, PathError, Paths, box_cells, calibrated_scale, plan as plan_path
from .pad_link import PadLink
from .phone import PhoneLink
from .recorder import Recorder
from .sessions import NAV_IDLE_MODES, Session
from .sim_robot import TERRAINS, SimRobot
from .sims import load_sim, sim_status
from .trainer import Trainer
from .arena import Arena
from .tune import TuneError, TuneStore, live_params
from .workspace import Workspace, data_layout, discover, migrate_legacy, read_json, write_json

log = logging.getLogger("studio.server")

STUDIO_DIR = Path(__file__).resolve().parent.parent
REPO_ROOT = STUDIO_DIR.parent
UI_STATE_HZ = 30.0
UI_JOINTS_HZ = 20.0
UI_TELEM_HZ = 30.0   # imu / actuators relay (STUDIO_API.md)
PHONE_STATE_HZ = 10.0        # `state` to a role-phone /ui connection (STUDIO_API.md "Phone app")
PHONE_DRIVE_RECENT_S = 1.0   # a phone that drove this recently and drops -> stop the robot
PHONE_DRIVE_SILENCE_S = 0.6  # ... or goes silent this long after a non-zero drive
PHONE_NAV_FRESH_S = 3.0      # `phone_nav` older than this is not put in the welcome
DISCOVER_S = 1.5
ARMED_STATES = ("armed_wait", "balancing", "wheels_test", "active", "getting_up", "lowering")
USB_RECONNECT_S = 1.5   # after an upload: the board resets and boots in ~1 s


async def scan_wifi() -> tuple:
    """Nearby Wi-Fi networks as this computer sees them (NetworkManager), strongest first, one row per name:
    ([{ssid, band, signal, secure, ok}], current_ssid). `ok` = has 2.4 GHz (the ESP32 has no 5 GHz)."""
    try:
        proc = await asyncio.create_subprocess_exec(
            "nmcli", "-t", "-f", "IN-USE,SSID,FREQ,SIGNAL,SECURITY", "dev", "wifi", "list",
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.DEVNULL, stdin=asyncio.subprocess.DEVNULL)
        out, _ = await asyncio.wait_for(proc.communicate(), 15.0)
    except (OSError, asyncio.TimeoutError):
        return [], None
    by: Dict[str, Dict[str, Any]] = {}
    current = None
    for line in out.decode("utf-8", "replace").splitlines():
        parts = re.split(r"(?<!\\):", line)
        if len(parts) < 5:
            continue
        use, ssid, freq, sig, sec = (x.replace("\\:", ":") for x in parts[:5])
        if not ssid:
            continue
        mhz = int(re.sub(r"\D", "", freq) or 0)
        band = "2.4 GHz" if mhz and mhz < 3000 else "5 GHz" if mhz else ""
        n = by.setdefault(ssid, {"ssid": ssid, "bands": set(), "signal": 0, "secure": bool(sec and sec != "--")})
        n["bands"].add(band)
        n["signal"] = max(n["signal"], int(sig or 0))
        if use.strip() == "*":
            current = ssid
    nets = [{"ssid": n["ssid"], "band": " + ".join(sorted(b for b in n["bands"] if b)), "signal": n["signal"],
             "secure": n["secure"], "ok": "2.4 GHz" in n["bands"]} for n in by.values()]
    nets.sort(key=lambda n: (not n["ok"], -n["signal"]))
    return nets, current


class WebPhone:
    """A /ui connection that said `client {role: "phone"}`: the phone web app (web/phone.html)."""
    __slots__ = ("info", "w", "h", "want", "state_tx", "drive_t", "moving")

    def __init__(self, addr: Optional[str]) -> None:
        # `info` is what Studio windows see in `phone.web`
        self.info: Dict[str, Any] = {"name": "Phone", "addr": addr, "role": "phone", "standalone": False,
                                     "secure": False, "showing": "", "sensors": {}}
        self.w: Optional[int] = None
        self.h: Optional[int] = None
        self.want: frozenset = frozenset()
        self.state_tx = 0.0     # last `state` sent to it (10 Hz)
        self.drive_t = 0.0      # last `drive` it sent
        self.moving = False     # ... and whether that one was non-zero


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
    https_port: Optional[int] = None                      # HTTPS for the phone's sensors (None = off; 0 = any free port)
    wss_port: int = 0                                     # its WebSocket (TLS) port
    robot: Optional[str] = None                           # active robot at startup (--robot); None = last session
    sim_factory: Optional[Callable[[], Any]] = None       # override for the startup robot's sim
    sim_factories: Dict[str, Callable[[], Any]] = field(default_factory=dict)  # per-robot overrides
    pio: Optional[str] = None                             # firmware: pio executable (None = $PERCEPTX_PIO / ~/.local/bin / PATH)
    pio_lock: Optional[str] = None                        # firmware: shared flock file (None = /tmp/perceptx_pio.lock)
    pad_watch: bool = True                                # watch USB / Bluetooth game controllers (pad_link.py)


class Studio:
    def __init__(self, cfg: Config, logbuf: Optional[LogBuffer] = None) -> None:
        self.cfg = cfg
        self.logbuf = logbuf or LogBuffer()
        self.loop: Optional[asyncio.AbstractEventLoop] = None
        self._loop_thread = 0
        self.ui: Set[ServerConnection] = set()               # every /ui connection
        self.ui_phones: Dict[ServerConnection, WebPhone] = {}   # the ones that are the phone app
        self._ui_plain: Set[ServerConnection] = set()        # the rest (desktop windows): they get everything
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
        # the game controller on this laptop (USB / Bluetooth): is it really connected (pad_link.py)
        self.pad = PadLink(self.broadcast, supported=None if cfg.pad_watch else False)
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
        self.firmware.on_finish = self._on_firmware_done
        self._usb_resume: Optional[str] = None   # the USB port the link gave up for an upload
        self._pitch_hist: Deque[tuple] = collections.deque()   # (t, pitch_deg) of the last ~0.6 s, for `trim_here`
        self._imu_cal_log: Optional[str] = None   # the robot's answer to the last imu_cal command
        self._auto_rec = False                    # the recording running now was started by an arm (stops itself)
        self._runaway: Deque[tuple] = collections.deque()   # (t, pitch, |v|) while balancing, for the live warning
        self._runaway_warned = False
        self._auto_rec_idle: Optional[float] = None
        self._tilt_task: Optional[asyncio.Task] = None
        self.places = Places(self.shared_dir)
        self.missions = MissionRunner(self, self.places, self._mission_emit)
        self.missions.history = self.active.mission_history()
        # Missions map: saved paths + calibrated wheel odometry of the active robot (pathplan.py)
        self.paths = Paths(self.active.path("paths.json"))
        self.odom = Odometer(self._odom_saved().get("scale", 1.0))
        self._last_ui_odom = 0.0
        self.obstacles: list = []        # obstacles reported in metres (`obstacle` message: a camera, a range sensor)
        self._run_blocked: list = []     # the map's blocked cells of the path being driven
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
        # the shared face: what the Face tab and every face display (the phone, /face) show
        self.faces: Dict[ServerConnection, Dict[str, Any]] = {}
        saved = read_json(self.shared_dir / "face.json", {})
        saved = saved if isinstance(saved, dict) else {}
        self.face: Dict[str, Any] = {"expr": _face_word(saved.get("expr")) or "neutral",
                                     "theme": _face_word(saved.get("theme")) or "classic", "from": "studio",
                                     "look": saved.get("look") if saved.get("look") in FACE_LOOKS else "wander"}
        self._ws_tls: Any = None
        self.tls: Optional[Dict[str, Any]] = None      # {"ca", "cert", "key", "https_port", "wss_port"} when HTTPS is on
        self._last_face_frame = 0.0
        self._face_gaze = (0.0, 0.0)
        self.phone_sensors: Optional[Dict[str, Any]] = None   # last `phone_sensors` relayed (memory only)
        self._face_before_move: Optional[str] = None
        self.phone_nav: Optional[Dict[str, Any]] = None       # last `phone_nav` relayed (the phone's autopilot)
        self._phone_nav_t = 0.0
        self._drive_src: Any = None                           # the connection the last `drive` came from
        self._scan_waiters: Optional[list] = None             # connections waiting for a running `discover`
        self.sessions: Dict[ServerConnection, Session] = {}   # every connection on /ui, /face and /phone
        self.started = time.time()
        self._sessions_sig: Any = None                        # what the last `sessions` said (without the times)
        self._sessions_tx = 0.0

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
        log.info("websocket API on ws://localhost:%d/ui, /phone and /face", self.ws_port)
        if self.cfg.https_port is not None:
            await self._start_tls()
        self._tasks.append(asyncio.create_task(self._face_life_loop()))
        self._tasks.append(asyncio.create_task(self._status_loop()))
        self._tasks.append(asyncio.create_task(self._phone_drive_watch()))
        await self.pad.start()
        if self.cfg.sim:
            await self.start_sim()
            if self.sim.running:
                await self.link.connect("sim")
        elif self.cfg.robot_addr and self.cfg.robot_addr != "none":
            addr = self.cfg.robot_addr
            if addr == "auto":
                addr = self._saved_robot_addr() or "auto"
            self.link.serial_baud = self.firmware.tool(self.active).monitor_baud()
            await self.link.connect("real", addr)

    def _saved_robot_addr(self) -> Optional[str]:
        """Where this workspace's robot was last reached: its USB port if that board is plugged in, else the
        Wi-Fi address it reported, else the last address used."""
        d = self.active.link_settings()
        last, wifi = d.get("last_addr"), d.get("wifi_addr")
        port = serial_port_of(last)
        if port:
            if Path(port).exists():
                return last
            return wifi or None
        return last or wifi

    def usb_ports(self) -> list:
        return glob_ports()

    def _default_usb_port(self) -> Optional[str]:
        ports = glob_ports()
        best = next((p for p in ports if p.get("likely_esp32")), ports[0] if ports else None)
        return best["port"] if best else None

    async def stop(self) -> None:
        log.info("shutting down")
        for t in self._tasks:
            t.cancel()
        await self.missions.shutdown()
        await self.trainer.shutdown()
        await asyncio.to_thread(self.arena.shutdown)
        await self.firmware.shutdown()
        await self.pad.stop()
        self._remember_link()
        self.active.touch_session()
        await self.link.close()
        await asyncio.to_thread(self.sim.stop)
        self.recorder.stop()
        for srv in (self._ws_server, self._ws_tls):
            if srv is not None:
                srv.close()
                await srv.wait_closed()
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
        self.broadcast(self.paths_message())
        self.broadcast(self.obstacles_message())
        self.broadcast(self.pad_profile_message())
        self.broadcast(self.odom_message())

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
        self.paths = Paths(ws.path("paths.json"))
        self.odom = Odometer(self._odom_saved().get("scale", 1.0))
        self.obstacles, self._run_blocked = [], []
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
            self.link.serial_baud = self.firmware.tool(ws).monitor_baud()
            await self.link.connect("real", ws.last_addr())
        self._evaluate_checks(broadcast_changes=False)
        self._send_workspace_state()
        self._face_before_move = None
        self._send_face()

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
    def broadcast(self, msg: Dict[str, Any], skip: Any = None) -> None:
        """To every Studio window, and to each phone app connection that asked for this type (`client.want`;
        `state` at 10 Hz for those)."""
        if self.loop is not None and threading.get_ident() != self._loop_thread:
            self.loop.call_soon_threadsafe(self.broadcast, msg, skip)
            return
        to: Any = self._ui_plain
        if self.ui_phones:
            t = msg.get("type")
            extra = [ws for ws, p in self.ui_phones.items() if t in p.want or t == "hello"]
            if extra and t == "state":
                now = time.monotonic()
                extra = [ws for ws in extra if now - self.ui_phones[ws].state_tx >= 1.0 / PHONE_STATE_HZ - 0.002]
                for ws in extra:
                    self.ui_phones[ws].state_tx = now
            if extra:
                to = self._ui_plain.union(extra)
        if skip is not None and skip in to:
            to = to - {skip}
        if to:
            broadcast(to, json.dumps(msg, separators=(",", ":"), default=_json_default))

    def _log_sink(self, entry: Dict[str, Any]) -> None:
        self.broadcast(entry)

    # ================================================================ the shared face (STUDIO_API.md "Face")
    def face_message(self) -> Dict[str, Any]:
        ws = self.active
        return {"type": "face", **self.face, "robot": self.robot_id, "robot_name": ws.name,
                "orientation": (ws.face() or {}).get("orientation", "landscape")}

    def face_displays_message(self) -> Dict[str, Any]:
        port = self._http.port if self._http is not None else self.cfg.http_port
        ips = lan_addresses()
        on_app = [{**{k: p.info[k] for k in ("name", "addr", "standalone", "secure", "sensors")}, "w": p.w, "h": p.h,
                   "role": "phone"} for p in self.ui_phones.values() if p.info["showing"] == "face"]
        return {"type": "face_displays", "displays": list(self.faces.values()) + on_app,
                "urls": [f"http://{ip}:{port}/face.html" for ip in ips],
                "secure_urls": [f"https://{ip}:{self.tls['https_port']}/face.html" for ip in ips] if self.tls else []}

    def _to_faces(self, msg: Dict[str, Any], skip: Any = None) -> None:
        to = set(self.faces) - {skip}
        if to:
            broadcast(to, json.dumps(msg, separators=(",", ":"), default=_json_default))

    def face_look(self, x: Any, y: Any, skip: Any = None) -> None:
        """Where the eyes look (-1..1, + right, + up): one message to every window and face display, so the
        eyes move together everywhere."""
        msg = {"type": "face_look", "x": round(max(-1.0, min(1.0, _num(x))), 3),
               "y": round(max(-1.0, min(1.0, _num(y))), 3)}
        self._face_gaze = (msg["x"], msg["y"])
        self.broadcast(msg, skip)
        self._to_faces(msg, skip)

    def face_blink(self) -> None:
        self.broadcast({"type": "face_blink"})
        self._to_faces({"type": "face_blink"})

    def face_react(self, expr: Any, ms: Any = 2500, source: str = "phone screen") -> None:
        """A short reaction (shaken -> dizzy ...): shown everywhere for `ms`, then the shared face comes back."""
        e = _face_word(expr)
        if e is None:
            raise ValueError("face_react: expr must be a short word")
        msg = {"type": "face_react", "expr": e, "ms": int(max(300, min(10000, _num(ms, 2500)))), "from": source}
        self.broadcast(msg)
        self._to_faces(msg)

    async def _face_life_loop(self) -> None:
        """The face's idle life, decided once here: glances (look mode "wander") and blinks."""
        rnd = random.Random()
        loop = asyncio.get_running_loop()
        next_look, next_blink = loop.time() + 1.5, loop.time() + 2.0
        while True:
            await asyncio.sleep(0.05)
            if not self.ui and not self.faces:
                continue
            t = loop.time()
            if t >= next_blink:
                self.face_blink()
                next_blink = t + (0.32 if rnd.random() < 0.2 else 2.5 + rnd.random() * 3.5)   # sometimes twice
            if t >= next_look:
                next_look = t + 1.2 + rnd.random() * 2.6
                if self.face.get("look") == "wander":
                    if rnd.random() < 0.3:
                        self.face_look(0, 0)
                    else:
                        self.face_look((rnd.random() * 2 - 1) * 0.5, (rnd.random() * 2 - 1) * 0.32)

    async def _start_tls(self) -> None:
        """HTTPS + WSS next to the plain ports. iOS only gives a web page the motion sensors, camera,
        microphone, location and wake lock on a secure address; the phone trusts our own CA once (/ca.crt)."""
        from . import tls as tls_mod
        try:
            t = await asyncio.to_thread(tls_mod.ensure, self.shared_dir / "tls", lan_addresses())
            ctx = tls_mod.server_context(t["cert"], t["key"])
            self._ws_tls = await serve(self._ws_handler, self.cfg.host, self.cfg.wss_port, ssl=ctx,
                                       ping_interval=5, ping_timeout=20, max_size=8 << 20)
            wss_port = self._ws_tls.sockets[0].getsockname()[1]
            self.tls = {**t, "wss_port": wss_port, "https_port": None}
            if self._http is not None:
                self.tls["https_port"] = self._http.start_tls(self.cfg.https_port, wss_port, t["cert"], t["key"], t["ca"])
            log.info("secure address for the phone: https port %s, wss port %d", self.tls["https_port"], wss_port)
        except Exception as e:  # no TLS is not fatal: the phone face still works, without sensors
            self.tls = None
            log.warning("HTTPS not started (%s): the phone face works, its sensors will not", e)

    def _send_face(self) -> None:
        if self.loop is not None and threading.get_ident() != self._loop_thread:
            self.loop.call_soon_threadsafe(self._send_face)
            return
        msg = self.face_message()
        self.broadcast(msg)
        if self.faces:
            broadcast(set(self.faces), json.dumps(msg, separators=(",", ":")))

    def set_face(self, expr: Any = None, theme: Any = None, source: str = "studio", save: bool = True,
                 look: Any = None) -> None:
        """Change the shared face. `expr` / `theme` are ids of web/js/face/face_model.js (the clients resolve
        aliases and ignore ids they do not know); anything that is not a short word is refused."""
        e, th = _face_word(expr), _face_word(theme)
        if expr is not None and e is None or theme is not None and th is None:
            raise ValueError("face: expr and theme must be short words")
        if look is not None and look not in FACE_LOOKS:
            raise ValueError(f"face: look is one of {', '.join(FACE_LOOKS)}")
        if e is None and th is None and look is None:
            raise ValueError("face needs expr, theme or look")
        if look is not None:
            self.face["look"] = look
            if look == "still":
                self.face_look(0, 0)
        if e is not None:
            self.face["expr"] = e
            if not source.startswith("move "):
                self._face_before_move = None   # a newer choice wins over "back to the face before the move"
        if th is not None:
            self.face["theme"] = th
        self.face["from"] = source
        if save and not source.startswith("move "):
            try:
                write_json(self.shared_dir / "face.json", {k: self.face[k] for k in ("expr", "theme", "look")})
            except OSError as err:
                log.debug("face not saved: %s", err)
        self._send_face()

    # ================================================================ sessions (STUDIO_API.md "Sessions")
    def sessions_message(self) -> Dict[str, Any]:
        """`sessions`: this Studio process (the host) and every connected device, with the role each one has
        right now. `brain` is the id of the session doing perception / navigation for the robot, or null."""
        import platform
        import socket
        now = time.monotonic()
        owns = self.phone.owns_robot
        computing = (["virtual robot"] if self.sim.running else []) + (["missions"] if self.missions.busy else [])
        host = {"id": "studio", "kind": "host", "name": f"Studio on {socket.gethostname()}",
                "device": {"Linux": "Linux PC", "Windows": "Windows PC", "Darwin": "Mac"}.get(platform.system(), "PC"),
                "browser": None, "addr": None, "network": "this PC", "secure": None, "since": round(self.started, 1),
                "last_activity": round(time.time(), 1), "role": "host", "computing": computing}
        rows = [s.message(now, owns and ws is self.phone.ws) for ws, s in self.sessions.items()]
        brain = next((r["id"] for r in rows if r["role"] == "brain"), None)
        return {"type": "sessions", "sessions": [host] + rows, "brain": brain}

    def _send_sessions(self, only_if_changed: bool = False) -> None:
        msg = self.sessions_message()
        sig = [{k: v for k, v in r.items() if k != "last_activity"} for r in msg["sessions"]]
        if only_if_changed and sig == self._sessions_sig:
            return
        self._sessions_sig, self._sessions_tx = sig, time.monotonic()
        self.broadcast(msg)

    def phone_message(self) -> Dict[str, Any]:
        """`phone`: the native app's status (`connected` and the rest mean the native app only) plus `web`,
        the phone web app connections and face displays."""
        web = [dict(p.info) for p in self.ui_phones.values()]
        web += [{"name": d["name"], "addr": d["addr"], "role": "face", "standalone": d["standalone"],
                 "secure": d["secure"], "showing": "face", "sensors": d["sensors"]} for d in self.faces.values()]
        return {**self.phone.status(), "web": web}

    def _web_changed(self) -> None:
        self.broadcast(self.phone_message())
        self.broadcast(self.face_displays_message())
        self._send_sessions(only_if_changed=True)

    def _face_sensors(self, d: Dict[str, Any], msg: Dict[str, Any]) -> None:
        """The phone's own sensors (web/js/face_sensors.js), relayed to Studio windows as `phone_sensors`.
        `d` is the sender's entry (a face display or a phone app connection).
        Kept in memory only: nothing here is recorded or written to disk (it can hold a GPS position)."""
        status = msg.get("status")
        if isinstance(status, dict):
            clean = {str(k)[:16]: str(v)[:24] for k, v in list(status.items())[:12]}
            if clean != d["sensors"]:
                d["sensors"] = clean
                self._web_changed()
        out: Dict[str, Any] = {"type": "phone_sensors", "name": d["name"], "t": time.time()}
        for k in ("motion", "att", "mic", "geo", "battery", "screen", "net", "camera"):
            v = msg.get(k)
            if isinstance(v, dict):
                out[k] = {str(a)[:20]: (round(b, 6) if isinstance(b, float) and math.isfinite(b) else
                                        b if isinstance(b, (int, bool, str)) or b is None else None)
                          for a, b in list(v.items())[:16] if not isinstance(b, str) or len(b) <= 40}
        self.phone_sensors = out
        self.broadcast(out)

    def _face_frame(self, name: str, msg: Dict[str, Any]) -> None:
        """A camera frame from the phone page -> the same `phone_frame` the iOS app sends (Live page camera)."""
        b64 = msg.get("jpeg_b64")
        if not isinstance(b64, str) or not 100 < len(b64) < 1_500_000 or self.phone.connected:
            return                                  # the native app's camera wins when it is connected
        self._last_face_frame = time.monotonic()
        self.broadcast({"type": "phone_frame", "jpeg_b64": b64, "w": int(_num(msg.get("w"))), "h": int(_num(msg.get("h"))),
                        "t": time.time(), "detections": _detections(msg.get("detections")),
                        "camera": str(msg.get("camera") or "")[:12], "source": name})

    def _phone_nav(self, p: WebPhone, msg: Dict[str, Any], ws: Any = None) -> None:
        """The phone app's autopilot status -> `phone_nav` for Studio windows (the Live page camera pane)."""
        free = msg.get("free")
        free = [round(max(0.0, min(100.0, _num(x))), 3) for x in free[:3]] if isinstance(free, list) else []
        target = msg.get("target")
        if isinstance(target, dict):
            target = {str(k)[:16]: (round(v, 4) if isinstance(v, float) and math.isfinite(v) else
                                    v if isinstance(v, (int, bool)) or v is None else str(v)[:40])
                      for k, v in list(target.items())[:8] if isinstance(v, (int, float, bool, str)) or v is None}
        elif target is not None:
            target = str(target)[:40]
        out = {"type": "phone_nav", "name": p.info["name"], "t": time.time(),
               "mode": str(msg.get("mode") or "")[:16], "status": str(msg.get("status") or "")[:24],
               "reason": str(msg.get("reason") or "")[:80], "free": free if len(free) == 3 else None,
               "blocked": bool(msg.get("blocked")), "target": target,
               "v": round(_num(msg.get("v")), 3), "w": round(_num(msg.get("w")), 3)}
        self.phone_nav, self._phone_nav_t = out, time.monotonic()
        self.broadcast(out, skip=ws)

    def _client(self, ws: ServerConnection, msg: Dict[str, Any]) -> None:
        """`client` on /ui: the connection says what it is. role "phone" = the phone web app: it gets only
        the message types it lists in `want` and is listed in `phone.web`. Anything else = a Studio window."""
        if msg.get("role") != "phone":
            se = self.sessions.get(ws)
            if se is not None:
                se.kind, se.showing = "studio", ""
                if msg.get("name"):
                    se.name = str(msg["name"])[:40]
            if self.ui_phones.pop(ws, None) is not None:
                self._ui_plain.add(ws)
            self._web_changed()
            return
        p = self.ui_phones.get(ws)
        new = p is None
        if p is None:
            ra = getattr(ws, "remote_address", None)
            p = WebPhone(ra[0] if ra else None)
        before = (dict(p.info), p.w, p.h)
        if "name" in msg or new:
            p.info["name"] = str(msg.get("name") or "Phone")[:40]
        for k in ("standalone", "secure"):
            if k in msg:
                p.info[k] = bool(msg[k])
        if "showing" in msg:
            p.info["showing"] = str(msg.get("showing") or "")[:16]
        if "w" in msg:
            p.w = int(_num(msg.get("w"))) or None
        if "h" in msg:
            p.h = int(_num(msg.get("h"))) or None
        want = msg.get("want")
        if isinstance(want, list):
            p.want = frozenset(str(x)[:32] for x in want[:64] if isinstance(x, str))
        se = self.sessions.get(ws)
        if se is not None:
            se.kind, se.name, se.showing = "phone", p.info["name"], p.info["showing"]
        if new:
            self.ui_phones[ws] = p
            self._ui_plain.discard(ws)
            log.info("phone app connected: %s from %s", p.info["name"], p.info["addr"])
        if new or before != (p.info, p.w, p.h):
            self._web_changed()

    def _stop_for_phone(self, ws: Any, why: str) -> None:
        """Zero the drive setpoint because the phone that was driving is gone or silent. Nothing is done
        when a newer `drive` came from another connection."""
        if self._drive_src is not ws:
            return
        self._drive_src = None
        if self.transport() == "via_phone":
            self._phone_cmd({"type": "drive", "v": 0.0, "w": 0.0})
        else:
            self.link.stop_drive()
        self.logbuf.add("warn", f"drive stopped: {why}", "studio")

    async def _phone_drive_watch(self) -> None:
        """A phone app that stops sending `drive` after a non-zero command: stop now and say so. (On UDP the
        link's own silence rule and the robot's DRIVE ttl already ramp to zero; this adds the explicit zero,
        the log line and the via-phone path.)"""
        while True:
            await asyncio.sleep(0.2)
            now = time.monotonic()
            if self.ui and now - self._sessions_tx >= 1.0:     # role changes: at most one `sessions` a second
                self._send_sessions(only_if_changed=True)
            for ws, p in list(self.ui_phones.items()):
                if p.moving and now - p.drive_t > PHONE_DRIVE_SILENCE_S:
                    p.moving = False
                    self._stop_for_phone(ws, f"{p.info['name']} stopped sending drive commands")

    async def _discover(self, ws: Optional[ServerConnection]) -> None:
        """`discover`: which robots answer on this network -> `discovered` to whoever asked."""
        if self._scan_waiters is not None:
            self._scan_waiters.append(ws)
            return
        self._scan_waiters = [ws]
        try:
            robots = await self.link.scan(DISCOVER_S)
            err = None
        except OSError as e:
            robots, err = [], str(e)
        waiters, self._scan_waiters = self._scan_waiters, None
        for r in robots:
            r["robot"] = self._robot_for_name(r.get("name"))
        out = {"type": "discovered", "robots": robots, **({"error": err} if err else {})}
        for w in dict.fromkeys(waiters):
            await self._reply(w, out)

    def _robot_for_name(self, name: Any) -> Optional[str]:
        """The workspace an INFO name ("Flamy-A1B2") belongs to: the longest id or name it starts with."""
        n = re.sub(r"[^a-z0-9]", "", str(name or "").lower())
        best: Optional[str] = None
        size = 0
        for rid, w in self.workspaces.items():
            for cand in (rid, w.name):
                c = re.sub(r"[^a-z0-9]", "", str(cand).lower())
                if c and n.startswith(c) and len(c) > size:
                    best, size = rid, len(c)
        return best

    async def _face_session(self, ws: ServerConnection) -> None:
        """A face display: the phone showing the robot's face full screen (web/face.html). It gets `face`
        messages only (no telemetry) and may set the face itself."""
        ra = getattr(ws, "remote_address", None)
        self.faces[ws] = {"name": "Phone", "addr": ra[0] if ra else None, "standalone": False, "w": None, "h": None,
                          "secure": False, "sensors": {}}
        await ws.send(json.dumps(self.face_message(), separators=(",", ":")))
        gx, gy = self._face_gaze
        await ws.send(json.dumps({"type": "face_look", "x": gx, "y": gy}))
        self._web_changed()
        log.info("face display connected from %s (%d total)", self.faces[ws]["addr"], len(self.faces))
        try:
            async for raw in ws:
                if ws in self.sessions:
                    self.sessions[ws].last = time.time()
                try:
                    msg = json.loads(raw)
                    if not isinstance(msg, dict):
                        continue
                    t = msg.get("type")
                    if t == "hello":
                        d = self.faces[ws]
                        d["name"] = str(msg.get("name") or "Phone")[:40]
                        if ws in self.sessions and msg.get("name"):
                            self.sessions[ws].name = d["name"]
                        d["standalone"] = bool(msg.get("standalone"))
                        d["secure"] = bool(msg.get("secure"))
                        for k in ("w", "h"):
                            d[k] = int(_num(msg.get(k))) or None
                        self._web_changed()
                    elif t == "face":
                        self.set_face(msg.get("expr"), msg.get("theme"), "phone screen")
                    elif t == "face_react":
                        self.face_react(msg.get("expr"), msg.get("ms"))
                    elif t == "sensors":
                        self._face_sensors(self.faces[ws], msg)
                    elif t == "frame":
                        self._face_frame(self.faces[ws]["name"], msg)
                    elif t == "ping":
                        await ws.send('{"type":"pong"}')
                except ValueError as e:
                    log.debug("face display message refused: %s", e)
        finally:
            self.faces.pop(ws, None)
            self._web_changed()
            log.info("face display disconnected (%d left)", len(self.faces))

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
        saved = self.active.link_settings()
        return {"type": "link", "target": st["target"], "transport": tr, "addr": st["addr"],
                "rtt_ms": st["rtt_ms"], "connected": st["connected"], "robot": self.robot_id,
                "via": st["via"], "error": st["error"], "wifi": self.link.wifi, "wifi_failed": self.link.wifi_failed,
                "saved": {k: saved.get(k) for k in ("last_addr", "wifi_addr", "wifi_ssid")}}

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
            self.recorder.event("log", {"level": d["level"], "text": d["text"]})
            if d["text"].startswith("IMU mounting"):
                self._imu_cal_log = d["text"]
            if d["text"] in ("params saved", "IMU mounting saved"):
                # the robot's stored values are now what it runs: the Tune page's "saved" must follow, or its
                # Revert would send stale values (it once switched the balance law back)
                self.broadcast({"type": "param_saved"})
            w = parse_wifi_status(d["text"])
            if w and w["mode"] == "sta" and w["ip"]:
                self.active.save_wifi(w["ip"], w["ssid"])
            elif d["text"].startswith("Wi-Fi credentials cleared"):
                self.active.save_wifi(None, None)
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
        if kind == "imu" and isinstance(msg.get("ax"), (int, float)) and isinstance(msg.get("pitch"), (int, float)):
            st = self.last_state or {}
            self.odom.imu(msg["ax"], msg["pitch"], abs(st.get("v_left", 0)) + abs(st.get("v_right", 0)) < 4)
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
        self._auto_record(d.get("state_name"), now)
        self._watch_runaway(d, now)
        self._pitch_hist.append((now, d.get("pitch_deg")))
        while self._pitch_hist and now - self._pitch_hist[0][0] > 0.6:
            self._pitch_hist.popleft()
        self.recorder.state(d)
        geom = self.path_geometry()
        self.odom.update(d, geom.circumference_m, now, self.odom_measured())
        if now - self._last_ui_odom >= 0.1:
            self._last_ui_odom = now
            self.broadcast(self.odom_message(geom))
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
        face = (self.active.moves().get(name) or {}).get("face")
        if status == "running" and _face_word(face):       # the move's face, then back to the face before it
            if self._face_before_move is None:
                self._face_before_move = self.face["expr"]
            self.set_face(expr=face, source=f"move {name}")
        elif status in ("done", "stopped") and self._face_before_move is not None and self.current_move is None:
            before, self._face_before_move = self._face_before_move, None
            self.set_face(expr=before, source="studio", save=False)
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

    def mission_pose(self) -> Tuple[float, float, float]:
        return self.odom.pose()

    def mission_latency(self) -> float:
        """Seconds between what the planner sees and its answer acting on the robot: the telemetry's way here plus
        the command's way back (the link round trip) + the state period."""
        rtt = self.link.rtt_ms if self.transport() != "via_phone" else None
        return (min(600.0, float(rtt)) / 1000.0 if rtt else 0.0) + 0.03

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
        kind = {"/ui": "studio", "/phone": "app", "/face": "face"}.get(path)
        if kind is None:
            await ws.close(1008, "use /ui, /phone or /face")
            return
        ra, la = getattr(ws, "remote_address", None), getattr(ws, "local_address", None)
        try:
            ua = ws.request.headers.get("User-Agent") if ws.request else None
            secure = ws.transport.get_extra_info("ssl_object") is not None
        except Exception:
            ua, secure = None, False
        # an address of this machine: the one the client reached us on, when it is also where it comes from
        self.sessions[ws] = Session(kind, ra[0] if ra else None, [la[0]] if la else [], secure, ua)
        try:
            if path == "/ui":
                await self._ui_session(ws)
            elif path == "/phone":
                await self._phone_session(ws)
            else:
                await self._face_session(ws)
        finally:
            self.sessions.pop(ws, None)
            self._send_sessions()

    async def _ui_session(self, ws: ServerConnection) -> None:
        se = self.sessions.get(ws)
        for msg in self._welcome(se.id if se else None):
            await ws.send(json.dumps(msg, separators=(",", ":"), default=_json_default))
        self.ui.add(ws)
        self._ui_plain.add(ws)
        self._send_sessions()
        log.info("UI client connected (%d total)", len(self.ui))
        try:
            async for raw in ws:
                if se is not None:
                    se.last = time.time()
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
            self._ui_plain.discard(ws)
            p = self.ui_phones.pop(ws, None)
            if p is not None:       # the phone app went away: never leave the robot driving on its last command
                if p.moving and time.monotonic() - p.drive_t < PHONE_DRIVE_RECENT_S:
                    self._stop_for_phone(ws, f"{p.info['name']} disconnected while driving")
                if not self.ui_phones:
                    self.phone_nav = None
                self._web_changed()
                log.info("phone app disconnected: %s", p.info["name"])
            if self._drive_src is ws:
                self._drive_src = None
            log.info("UI client disconnected (%d left)", len(self.ui))

    def _welcome(self, session: Optional[str] = None) -> list:
        out: list = [
            {"type": "hello", "session": session, "studio_version": __version__, "robots": self.robots_summary(),
             "active_robot": self.robot_id, "params_schema": self.schema,
             "workspaces": self.workspace_cards(), "active_workspace": self.robot_id},
            self.workspace_message(),
            self.robot_message(),
            self.link_status(),
            self.pad.status(),
            {"type": "sim", **self.sim.status()},
            self.active.setup_message(),
            *([self.setup_run.message()] if self.setup_run and self.setup_run.robot == self.robot_id else []),
            self.firmware_message(),
            *self.firmware.replay(self.robot_id),
            self.phone_message(),
            self.sessions_message(),
            self.face_message(),
            self.face_displays_message(),
            {"type": "recording", **self.recorder.status()},
            self.places.message(),
            self.paths_message(),
            self.obstacles_message(),
            self.pad_profile_message(),
            self.odom_message(),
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
        if self.phone_nav and time.monotonic() - self._phone_nav_t < PHONE_NAV_FRESH_S:
            out.append(self.phone_nav)
        return out

    async def handle_ui(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        t = msg.get("type")
        phone = self.ui_phones.get(ws) if ws is not None and self.ui_phones else None
        if t == "client":                    # what this connection is (STUDIO_API.md "Phone app")
            if ws is not None:
                self._client(ws, msg)
            return
        if t == "discover":                  # runs beside the session: commands keep flowing meanwhile
            asyncio.ensure_future(self._discover(ws))
            return
        if phone is not None and t in ("sensors", "frame", "nav"):
            if t == "sensors":
                self._face_sensors(phone.info, msg)
            elif t == "frame":
                self._face_frame(phone.info["name"], msg)
            else:
                self._phone_nav(phone, msg, ws)
                se = self.sessions.get(ws)
                if se is not None:      # doing perception / navigation for the robot right now -> "brain"
                    se.nav_t = 0.0 if str(msg.get("mode") or "").lower() in NAV_IDLE_MODES else time.monotonic()
            return
        if self.arena.handles(msg):          # arena, skills, skill_promote (studio/perceptx_studio/arena.py)
            for out in await asyncio.to_thread(self.arena.handle, msg):   # stop() may join the sim thread
                await self._reply(ws, out)
            return
        if t in ("drive", "estop", "arm", "mode", "claim", "param_set", "param_save", "connect", "mission", "say",
                 "robot", "workspace", "stand", "skill", "move"):
            self.recorder.command(msg)
        if t == "drive":
            v, w, vy = _num(msg.get("v")), _num(msg.get("w")), _num(msg.get("vy"))
            self._drive_src = ws
            if phone is not None:
                phone.drive_t, phone.moving = time.monotonic(), bool(v or w or vy)
            if (v or w or vy) and ws in self.sessions:
                self.sessions[ws].drive_t = time.monotonic()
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
        elif t == "face":   # the shared face: Face tab -> every face display (STUDIO_API.md "Face")
            self.set_face(msg.get("expr"), msg.get("theme"), "phone screen" if phone is not None else "studio",
                          look=msg.get("look"))
        elif t == "face_look":   # the pointer in look mode "follow": the other windows and the phone follow it
            if self.face.get("look") == "follow":
                self.face_look(msg.get("x"), msg.get("y"), skip=ws)
        elif t == "face_blink":
            self.face_blink()
        elif t == "face_react":
            self.face_react(msg.get("expr"), msg.get("ms"), "phone screen" if phone is not None else "studio")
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
        elif t == "wifi":
            await self._wifi(msg, ws)
        elif t == "tilt_test":     # bench check: wheels follow the tilt (no balancing), see _tilt_loop
            await self._tilt_test(bool(msg.get("on")))
        elif t == "wheel_check":   # bench check: each wheel alone, forward then back, see _wheel_loop
            await self._tilt_test(True, wheels=True)
        elif t == "motor_start":   # measure the duty at which each wheel starts to turn, see _motor_start_loop
            await self._tilt_test(bool(msg.get("on", True)), start=True)
        elif t == "trim_here":     # "this is upright" (step 1) / "this is leaning forward" (step 2): IMU mounting
            await self._trim_here(ws, 2 if msg.get("forward") else 1)
        elif t == "robot_reset":   # reboot the board over the USB cable (clears latched faults)
            ok = bool(self.link.serial) and not self.armed() and await self.link.serial.reset_board()
            self.logbuf.add("info" if ok else "warn", f"{self.active.name} restarted over USB" if ok else
                            "restart needs the USB link and a disarmed robot", "studio")
            if ok:
                self.last_state = None
        elif t == "pad_link":    # the game controller: connect / disconnect / pair / listen (pad_link.py)
            asyncio.create_task(self.pad.request(msg))   # a Bluetooth connect can take 15 s: never block the session
        elif t == "usb_ports":
            await self._reply(ws, {"type": "usb_ports", "ports": self.usb_ports()})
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
        elif t == "path":        # Missions map: plan / run / save / delete a grid path (pathplan.py)
            await self._path(msg, ws)
        elif t == "obstacle":    # an obstacle in metres from a sensor (or a test): onto the map, round it if a path is driven
            self._obstacle(msg)
        elif t == "odom":        # wheel odometry: zero, trip reset, distance calibration
            self._odom_action(msg)
        elif t == "pad_profile":  # the game controller's buttons, kept per robot
            self._pad_profile(msg, ws)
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
            text = str(msg.get("text", ""))[:500]
            if not await self.phone.send({"type": "say", "text": text}):
                apps = {w for w, p in self.ui_phones.items() if "say" in p.want}
                if self.faces or apps:      # the phone page speaks it (speechSynthesis)
                    broadcast(set(self.faces) | apps, json.dumps({"type": "say", "text": text}))
                    self.broadcast({"type": "speech", "role": "flamy", "text": text, "final": True})
                else:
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
            lines = [f"MODE {mode} sent"]
            if mode == "wheels_test":      # the robot only turns its wheels while armed in this mode
                self.robot_arm(True)
                lines.append("ARM sent: the wheels now follow the drive controls (Live page)")
            self.broadcast(setup_mod.action_message(rid, name, "done", step, lines))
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
        self.link.serial_baud = self.firmware.tool(self.active).monitor_baud()
        if target == "real" and addr in ("usb", "usb:", "usb:auto"):
            port = self._default_usb_port()
            if not port:
                self.logbuf.add("warn", "no USB serial port found: plug the board in (data cable)", "studio")
                self._send_link()
                return
            addr = "usb:" + port
        self._usb_resume = None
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
        if action == "upload" and self.link.serial_path and not fw.busy and not self.armed():
            usb = self.link.serial_path
            port = port or usb
            if port == usb:
                self._usb_resume = usb
                self.logbuf.add("info", f"USB link paused: {usb} is needed for the upload", "studio")
                await self.link.close()
        if action == "monitor" and port and port == self.link.serial_path:
            reply({"type": "firmware_monitor", "robot": active.id, "open": False, "port": port,
                   "baud": msg.get("baud"), "error": f"the robot link is using {port} over USB: its logs are on the "
                                                     "Logs page (disconnect the robot to use the raw monitor)"})
            return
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

    def _auto_record(self, state: Optional[str], now: float) -> None:
        """Every armed run on the real robot is recorded: start when it arms, stop 2 s after it is back to
        idle / fallen / e-stop, then write a report (perceptx_studio/run_report.py) next to the recording."""
        if self.link.target != "real":
            return
        armed = state in ARMED_STATES
        if armed and not self.recorder.active:
            params = {registry.param_name(i, self.schema): v for i, v in sorted(self.link.params.items())}
            self.recorder.start({"auto": True, "robot": self.robot_id, "link": self.link_status(), "params": params,
                                 "info": self.last_info})
            self._auto_rec, self._auto_rec_idle = True, None
            self.logbuf.add("info", f"recording this run → {self.recorder.file.name}", "studio")
            self._send_recording()
        elif self._auto_rec and self.recorder.active:
            if armed:
                self._auto_rec_idle = None
            elif self._auto_rec_idle is None:
                self._auto_rec_idle = now
            elif now - self._auto_rec_idle > 2.0:
                path = self.recorder.file
                self.recorder.stop()
                self._auto_rec, self._auto_rec_idle = False, None
                self._send_recording()
                if path:
                    asyncio.ensure_future(self._report(path))

    def _watch_runaway(self, d: Dict[str, Any], now: float) -> None:
        """Balancing with the wheels pinned at max speed for 1.5 s while the pitch hardly moves = the wheels are
        not moving the body (robot held / on a stand / IMU off the robot). Warn once per arm."""
        if d.get("state_name") != "balancing":
            self._runaway.clear()
            if d.get("state_name") in ("idle", "estop"):
                self._runaway_warned = False
            return
        vmax = float(self.link.params.get(registry.resolve_param("max_speed_mm_s", self.schema), 900.0) or 900.0)
        v = abs((d.get("v_left") or 0) + (d.get("v_right") or 0)) / 2
        self._runaway.append((now, d.get("pitch_deg") or 0.0, v))
        while self._runaway and now - self._runaway[0][0] > 1.5:
            self._runaway.popleft()
        if self._runaway_warned or len(self._runaway) < 20 or now - self._runaway[0][0] < 1.4:
            return
        ps = [x[1] for x in self._runaway]
        if all(x[2] >= 0.9 * vmax for x in self._runaway) and max(ps) - min(ps) < 3.0:
            self._runaway_warned = True
            self.logbuf.add("warn", "Wheels at max speed but the body is not moving: balancing only works with the "
                                    "robot on the floor (the wheels must move the body). On a stand or held in the "
                                    "air the wheels keep speeding up. Use the Tilt test for bench checks.", "studio")

    async def _report(self, path: Path) -> None:
        try:
            out = await asyncio.to_thread(run_report.write_report, Path(path))
            self.logbuf.add("info", f"run recorded: {out['summary_line']} (report {out['report'].name})", "studio")
            self.broadcast({"type": "run_report", "robot": self.robot_id, "file": str(path), **{
                k: (str(v) if isinstance(v, Path) else v) for k, v in out.items()}})
        except Exception as e:  # a report must never break Studio
            log.warning("run report for %s failed: %s", path, e)

    async def _tilt_test(self, on: bool, wheels: bool = False, start: bool = False) -> None:
        """Tilt test (bench, wheels in the air): the wheels turn at a speed proportional to the lean from the
        upright point, nothing integrates, so they stop when you hold it upright. It checks the signs the
        balance loop relies on: lean forward -> both wheels forward. Runs in the wheels-test mode; ARM is
        Studio's, so DRIVE is accepted."""
        if self._tilt_task is not None:
            self._tilt_task.cancel()
            self._tilt_task = None
        if not on:
            self.link.stop_drive()
            self.robot_arm(False)
            self.robot_mode("balance")
            self.broadcast({"type": "tilt_test", "on": False})
            return
        if not (self.link.connected and self.link.target == "real"):
            self.logbuf.add("warn", "tilt test: connect the robot first", "studio")
            self.broadcast({"type": "tilt_test", "on": False})
            return
        state = lambda: (self.last_state or {}).get("state_name")
        if state() in ("resting", "fallen"):         # parked on the tail / down: go idle first (hold the robot)
            self.robot_mode("idle")
            await asyncio.sleep(0.3)
        self.robot_mode("wheels_test")
        await asyncio.sleep(0.3)
        if state() != "idle":                        # never ARM from anything else: it could start a get-up
            self.logbuf.add("warn", f"tilt test needs the robot idle (it is {state()}): disarm, lift it and try again",
                            "studio")
            self.robot_mode("balance")
            self.broadcast({"type": "tilt_test", "on": False})
            return
        self.robot_arm(True)
        await asyncio.sleep(0.5)
        if state() != "wheels_test":
            self.robot_arm(False)
            self.robot_mode("balance")
            self.logbuf.add("warn", f"tilt test: the robot went {state()} instead of the wheels test: disarmed",
                            "studio")
            self.broadcast({"type": "tilt_test", "on": False})
            return
        self._tilt_task = asyncio.create_task(self._motor_start_loop() if start else
                                              self._wheel_loop() if wheels else self._tilt_loop())
        self.broadcast({"type": "tilt_test", "on": True})
        if not wheels and not start:
            self.logbuf.add("info", "tilt test: lean the robot forward and back; the wheels follow the lean", "studio")

    async def _wheel_loop(self) -> None:
        """Wheel check (wheels in the air): each wheel alone, forward then back, so a motor that does not drive
        shows at once. One wheel is held at zero by a DRIVE whose turn part cancels its speed."""
        V, HOLD_S, PAUSE_S = 130.0, 2.5, 0.8     # the driven wheel runs at 2 V mm/s
        track = float(self.link.params.get(registry.resolve_param("track_mm", self.schema), 150.0)) or 150.0
        w = V / (track * 0.5) * 1000.0           # mrad/s that gives a differential of V
        steps = [("Left wheel forward", V, -w), ("Left wheel back", -V, w),
                 ("Right wheel forward", V, w), ("Right wheel back", -V, -w)]
        async def hold(v: float, wz: float, sec: float) -> bool:
            t0 = time.monotonic()
            while time.monotonic() - t0 < sec:
                if (self.last_state or {}).get("state_name") != "wheels_test":
                    return False
                self.link.drive(v, wz)
                await asyncio.sleep(0.04)
            return True
        try:
            for i, (name, v, wz) in enumerate(steps):
                self.logbuf.add("info", f"wheel check {i + 1}/4: {name}", "studio")
                self.broadcast({"type": "wheel_check", "step": i + 1, "of": len(steps), "name": name})
                if not (await hold(v, wz, HOLD_S) and await hold(0.0, 0.0, PAUSE_S)):
                    self.logbuf.add("warn", "wheel check stopped: the robot left the wheels test", "studio")
                    break
            else:
                self.logbuf.add("info", "wheel check done: all four moves should look the same strength", "studio")
        except asyncio.CancelledError:           # stopped from the UI: _tilt_test(False) disarms
            self.link.stop_drive()
            raise
        self.link.stop_drive()
        self._tilt_task = None
        self.robot_arm(False)
        self.robot_mode("balance")
        self.broadcast({"type": "tilt_test", "on": False})
        self.broadcast({"type": "wheel_check", "step": 0, "of": len(steps), "name": "done"})

    async def _motor_start_loop(self) -> None:
        """Motor start test (DC motors, robot on the floor resting on its body): the duty at which each wheel starts
        to turn, forward and back. A DC gear motor does nothing below that duty, and the firmware takes it out of
        every command (`deadband_dc`: duty = deadband + (1 - deadband) x command). Set too low, a balancing robot
        rocks and does not answer forward / back (Flamy 3, BRINGUP_LOG 2026-12-04: 0.60-0.65 real, 0.20 set).
        How: one wheel gets a small fixed command, the other is held at zero, and `deadband_dc` is raised in small
        steps; with a small command the duty is the deadband plus a little. The first step at which the gyro sees
        the robot move (it pivots on the other wheel) is that wheel's start duty. At the end `deadband_dc` is set a
        little under the lowest of the four (not saved: Tune > Save keeps it)."""
        V, STEP, STEP_S, D0, D1 = 50.0, 0.01, 0.12, 0.08, 0.90     # the driven wheel is asked for 2 V mm/s
        MOVE_YAW_DPS, MOVE_PITCH_DEG, UNDER = 4.0, 1.5, 0.93
        try:
            pid = registry.resolve_param("deadband_dc", self.schema)
        except (KeyError, ValueError):
            pid = None
        old = self.link.params.get(pid) if pid is not None else None
        track = float(self.link.params.get(registry.resolve_param("track_mm", self.schema), 150.0)) or 150.0
        w = V / (track * 0.5) * 1000.0
        steps = [("Left wheel forward", "duty_l", V, -w), ("Left wheel back", "duty_l", -V, w),
                 ("Right wheel forward", "duty_r", V, w), ("Right wheel back", "duty_r", -V, -w)]
        found: Dict[str, Optional[float]] = {}
        say = lambda step, name, **kw: self.broadcast({"type": "motor_start", "step": step, "of": len(steps),
                                                       "name": name, **kw})
        state = lambda: self.last_state or {}

        async def settle(sec: float) -> bool:
            t0 = time.monotonic()
            while time.monotonic() - t0 < sec:
                if state().get("state_name") != "wheels_test":
                    return False
                self.link.drive(0.0, 0.0)
                await asyncio.sleep(0.04)
            return True

        async def one(key: str, v: float, wz: float) -> Optional[float]:
            """Raise the deadband until the robot moves. Returns the duty then, None if it never moved."""
            self.robot_param_set(pid, D0)
            if not await settle(0.8):
                raise RuntimeError("left")
            p0, db, hits = float(state().get("pitch_deg", 0.0)), D0, 0
            while db <= D1 + 1e-6:
                self.robot_param_set(pid, db)
                t0 = time.monotonic()
                while time.monotonic() - t0 < STEP_S:
                    st = state()
                    if st.get("state_name") != "wheels_test":
                        raise RuntimeError("left")
                    self.link.drive(v, wz)
                    moved = abs(float(st.get("yaw_rate_dps", 0.0))) > MOVE_YAW_DPS or \
                        abs(float(st.get("pitch_deg", p0)) - p0) > MOVE_PITCH_DEG
                    hits = hits + 1 if moved else 0
                    if hits >= 2:                             # two samples in a row: not a single noisy reading
                        duty = abs(float((self.last_telem.get("actuators") or {}).get(key, 0.0))) or db
                        self.link.drive(0.0, 0.0)
                        return round(min(duty, db + 0.1), 3)
                    await asyncio.sleep(0.03)
                db += STEP
            self.link.drive(0.0, 0.0)
            return None

        ok = False
        try:
            if pid is None or old is None:
                self.logbuf.add("warn", "motor start test: this robot has no deadband_dc setting (DC motors only)", "studio")
            else:
                self.logbuf.add("info", "motor start test: robot on the floor, resting on its body, hands off. "
                                "Each wheel is nudged until it just moves", "studio")
                for i, (name, key, v, wz) in enumerate(steps):
                    say(i + 1, name)
                    found[name] = await one(key, v, wz)
                    self.logbuf.add("info", f"motor start test {i + 1}/4: {name}: " + (
                        f"starts at duty {found[name]:.2f}" if found[name] is not None else
                        f"no movement seen up to duty {D1:.2f}"), "studio")
                ok = True
        except RuntimeError:
            self.logbuf.add("warn", "motor start test stopped: the robot left the wheels test", "studio")
        except asyncio.CancelledError:           # stopped from the UI: _tilt_test(False) disarms
            self.link.stop_drive()
            if pid is not None and old is not None:
                self.robot_param_set(pid, float(old))
            raise
        self.link.stop_drive()
        vals = [v for v in found.values() if v is not None]
        new = None
        if ok and len(vals) == len(steps):
            new = round(max(0.0, min(0.9, UNDER * min(vals))), 2)
            self.robot_param_set(pid, new)
            spread = max(vals) - min(vals)
            self.logbuf.add("info" if spread < 0.12 else "warn",
                            f"motor start test done: wheels start at duty {min(vals):.2f} to {max(vals):.2f}"
                            + ("" if spread < 0.12 else " (uneven: check the weaker wheel, its wires and its driver channel)")
                            + f". deadband_dc set to {new:.2f} (was {float(old):.2f}); Tune > Save keeps it", "studio")
        elif pid is not None and old is not None:
            self.robot_param_set(pid, float(old))
            if ok:
                self.logbuf.add("warn", "motor start test: not every wheel moved, deadband_dc left at "
                                f"{float(old):.2f}. The robot must stand on the floor (it has to pivot for the gyro "
                                "to see a wheel start); if it did, that motor has no power", "studio")
        self._tilt_task = None
        self.robot_arm(False)
        self.robot_mode("balance")
        self.broadcast({"type": "tilt_test", "on": False})
        say(0, "done", start=found, deadband=new, was=(float(old) if old is not None else None))

    async def _tilt_loop(self) -> None:
        K_MM_S_PER_DEG, DEADBAND_DEG, V_MAX = 40.0, 1.0, 400.0
        started = time.monotonic()
        try:
            while True:
                await asyncio.sleep(0.04)
                st = self.last_state or {}
                if time.monotonic() - started > 1.5 and st.get("state_name") != "wheels_test":
                    self.logbuf.add("warn", f"tilt test stopped: the robot is {st.get('state_name')}", "studio")
                    break
                pid = registry.resolve_param("pitch_trim_deg", self.schema)
                e = float(st.get("pitch_deg") or 0.0) - float(self.link.params.get(pid, 0.0))
                e = 0.0 if abs(e) < DEADBAND_DEG else e - math.copysign(DEADBAND_DEG, e)
                v = max(-V_MAX, min(V_MAX, K_MM_S_PER_DEG * e))
                self.link.drive(v, 0.0)
        except asyncio.CancelledError:
            raise
        finally:
            self.link.stop_drive()
        self._tilt_task = None
        self.broadcast({"type": "tilt_test", "on": False})

    async def _trim_here(self, ws: Optional[ServerConnection] = None, step: int = 1) -> None:
        """"Set upright here" (step 1) / "Set forward" (step 2): the firmware learns how the IMU is mounted from
        gravity (param imu_cal), so the chip can sit in any orientation. Step 1: the pose held now becomes pitch 0
        (pitch_trim_deg -> 0). Step 2, leaning forward >= 8 deg: fixes which way is forward. Disarmed, held still.
        The robot stores the result itself; its log line is the answer."""
        async def result(ok: bool, text: str) -> None:
            self.logbuf.add("info" if ok else "warn", text, "studio")
            await self._reply(ws, {"type": "trim_result", "ok": ok, "text": text, "step": step})
        st = self.last_state or {}
        if not self._robot_connected() or not st:
            return await result(False, "Connect the robot first")
        if st.get("state_name") not in ("idle", "fallen", "resting"):
            return await result(False, "Disarm first, then hold it still")
        if "imu" in (st.get("fault_names") or []):
            return await result(False, "The IMU is not answering: check the MPU wires")
        try:
            pid = registry.resolve_param("imu_cal", self.schema)
        except (KeyError, ValueError):
            return await result(False, f"{self.active.name} has no IMU mounting calibration")
        self._imu_cal_log = None
        self.robot_param_set(pid, float(step))
        for _ in range(30):                      # the robot averages 0.5 s, then logs the outcome
            await asyncio.sleep(0.1)
            if self._imu_cal_log:
                break
        text = self._imu_cal_log
        if not text:
            return await result(False, "No answer from the robot (old firmware? flash it from the Firmware page)")
        ok = "failed" not in text and "refused" not in text
        if ok and step == 1:
            # the robot zeroed its own pitch_trim_deg: read it back so the Tune page and Live show it
            self.link.send(P.PARAM_GET, P.param_get(registry.resolve_param("pitch_trim_deg", self.schema)))
            text = "Upright set: this pose now reads 0°. Next: lean it forward and press Set forward."
        elif ok:
            text = "Forward set: leaning this way now reads positive pitch."
        await result(ok, text.replace("IMU mounting failed: ", "").replace("IMU mounting refused: ", "").capitalize()
                     if not ok else text)

    def _on_firmware_done(self, job: Dict[str, Any]) -> None:
        """After an upload: connect to the freshly flashed robot over USB (or give the link its port back)."""
        if job.get("action") != "upload" or job.get("robot") != self.robot_id:
            return
        resume, self._usb_resume = self._usb_resume, None
        if job.get("status") != "done" and not resume:
            return
        if self.link.connected and self.link.target == "real":
            return                              # already on the robot (over Wi-Fi)
        port = resume or job.get("port") or self._default_usb_port()
        if not port or re.match(r"^\d+\.\d+\.\d+\.\d+", str(port)):
            return                              # flashed over Wi-Fi: the link (Wi-Fi or USB) reconnects by itself

        async def go() -> None:
            await asyncio.sleep(USB_RECONNECT_S)
            if self.link.connected and self.link.target == "real":
                return
            if job.get("status") == "done":
                self.logbuf.add("info", f"flashed: connecting to {self.active.name} over USB {port}", "studio")
            await self._connect("real", "usb:" + port)
        asyncio.ensure_future(go())

    async def _wifi(self, msg: Dict[str, Any], ws: Optional[ServerConnection] = None) -> None:
        """`wifi`: set | forget | status | use (STUDIO_API.md "Robot Wi-Fi"). Credentials go to the robot only
        (FWP1 WIFI_SET over the current link); Studio never stores the password."""
        action = str(msg.get("action", ""))
        if action == "scan":           # the networks this computer sees (no robot needed)
            nets, current = await scan_wifi()
            await self._reply(ws, {"type": "wifi_networks", "networks": nets, "current": current})
            return

        async def result(ok: bool, text: str, **extra: Any) -> None:
            self.logbuf.add("info" if ok else "warn", text, "studio")
            await self._reply(ws, {"type": "wifi_result", "action": action, "ok": ok, "text": text, **extra})

        on_robot = self.link.connected and self.link.target == "real"
        if action in ("set", "forget", "status") and not on_robot:
            await result(False, f"Connect {self.active.name} first (USB is easiest)")
            return
        if action == "set":
            ssid, pw = str(msg.get("ssid") or "").strip(), str(msg.get("password") or "")
            if not ssid or len(ssid.encode()) > 32:
                await result(False, "Network name must be 1 to 32 bytes")
                return
            if len(pw.encode()) > 64 or 0 < len(pw) < 8:
                await result(False, "Wi-Fi passwords are 8 to 63 characters (empty for an open network)")
                return
            if self.armed():
                await result(False, "Disarm first")
                return
            self.link.wifi = {"mode": "joining", "ip": None, "ssid": ssid, "t": time.time()}
            self.link.wifi_set(ssid, pw)
            self._send_link()
            await result(True, f"sent: {self.active.name} is joining '{ssid}' (up to 20 s)")
        elif action == "forget":
            self.link.wifi_set("", "")
            await result(True, f"{self.active.name} forgets its network and opens its own hotspot")
        elif action == "status":
            self.link.send(P.HELLO, P.hello(P.SRC_STUDIO, self.link.name))
            await result(True, "asked the robot for its Wi-Fi status")
        elif action == "use":
            ip = str(msg.get("addr") or (self.link.wifi or {}).get("ip") or
                     self.active.link_settings().get("wifi_addr") or "").strip()
            if not ip:
                await result(False, "The robot has not reported a Wi-Fi address yet")
                return
            found = await self.link.scan(DISCOVER_S, dest=ip.split(":")[0])
            if not found:
                ssid = (self.link.wifi or {}).get("ssid") or self.active.link_settings().get("wifi_ssid") or "its network"
                await result(False, f"No answer from {ip}: put this computer on '{ssid}' and try again "
                                    "(the USB link stays up)")
                return
            await self._connect("real", ip)
            await result(True, f"connected over Wi-Fi at {ip}; Studio uses it from now on")
        else:
            raise ValueError(f"unknown wifi action {action!r}")

    # ================================================================ Missions map (pathplan.py)
    def path_geometry(self) -> Geometry:
        """Wheel diameter and track: the robot's live parameters when it has them, else robot.yaml `physical`."""
        phys = self.manifest().get("physical") or {}
        if (self.manifest().get("drive") or {}).get("interface") == "holonomic":
            return Geometry(None, None)             # legs, not wheels

        def one(param: str, key: str) -> Tuple[Optional[float], bool]:
            try:
                v = self.link.params.get(registry.resolve_param(param, self.schema))
            except KeyError:
                v = None
            if v:
                return float(v) / 1000.0, True
            m = phys.get(key)
            return (float(m) / 1000.0, False) if isinstance(m, (int, float)) and m > 0 else (None, False)

        d, live = one("wheel_diameter_mm", "wheel_diameter")
        tr, _ = one("track_mm", "track")
        return Geometry(d, tr, "robot" if live else "manifest")

    def odom_measured(self) -> bool:
        """False when the robot only estimates its wheel speed from the command (DC motors, no encoders)."""
        i = self.last_info or {}
        if i.get("motor") != "dc" or not isinstance(i.get("caps"), int):
            return True
        return bool(i["caps"] & 0x04)

    def _odom_saved(self) -> Dict[str, Any]:
        d = read_json(self.active.path("odometry.json"), {})
        try:
            d["scale"] = max(0.2, min(5.0, float(d.get("scale", 1.0))))
        except (TypeError, ValueError):
            d["scale"] = 1.0
        return d

    def odom_message(self, geom: Optional[Geometry] = None) -> Dict[str, Any]:
        m = self.odom.message(geom or self.path_geometry(), self.odom_measured())
        m["robot"] = self.robot_id
        m["calibration"] = {k: v for k, v in self._odom_cal.items() if k != "scale"} if self._odom_cal else None
        return m

    @property
    def _odom_cal(self) -> Dict[str, Any]:
        if getattr(self, "_odom_cal_for", None) != self.robot_id:
            self._odom_cal_for, self._odom_cal_d = self.robot_id, self._odom_saved()
        return self._odom_cal_d

    def _odom_action(self, msg: Dict[str, Any]) -> None:
        action = msg.get("action")
        if action == "zero":
            if self.missions.busy:
                raise ValueError("stop the mission before moving the map origin")
            self.odom.zero()
        elif action == "trip_reset":
            self.odom.trip_reset()
        elif action in ("calibrate", "scale"):
            try:
                if action == "calibrate":
                    commanded, measured = float(msg.get("commanded_m")), float(msg.get("measured_m"))
                    scale = calibrated_scale(self.odom.scale, commanded, measured)
                    cal = {"scale": scale, "commanded_m": commanded, "measured_m": measured, "at": time.time()}
                else:
                    scale = max(0.2, min(5.0, float(msg.get("value"))))
                    cal = {"scale": scale, "at": time.time()}
            except (TypeError, ValueError, PathError) as e:
                raise ValueError(f"distance calibration: {e}") from None
            self.odom.scale = scale
            write_json(self.active.path("odometry.json"), cal)
            self._odom_cal_for = None
            self.logbuf.add("info", f"{self.active.name} distance calibration x{scale:.3f}", "studio")
        else:
            raise ValueError(f"unknown odom action {action!r}")
        self.broadcast(self.odom_message())

    def paths_message(self) -> Dict[str, Any]:
        return {"type": "paths", "robot": self.robot_id, "paths": self.paths.items}

    def obstacles_message(self) -> Dict[str, Any]:
        return {"type": "obstacles", "robot": self.robot_id, "items": self.obstacles}

    def _blocked(self, cells: Any, cell: float) -> list:
        """The map's blocked cells plus the cells the reported obstacles cover."""
        out = {(int(c[0]), int(c[1])) for c in (cells or [])} | box_cells(self.obstacles, cell)
        return [list(c) for c in sorted(out)]

    def _plan_path(self, msg: Dict[str, Any]) -> Dict[str, Any]:
        return plan_path(*self._plan_args(msg), **self._plan_kw(msg))

    def _plan_args(self, msg: Dict[str, Any]) -> tuple:
        pose = self.odom.pose() if self.last_state else (0.0, 0.0, 0.0)
        cell = _num(msg.get("cell")) or 0.25
        return (pose, msg.get("waypoints") or [], self._blocked(msg.get("blocked"), cell), cell,
                self.path_geometry(), bool(msg.get("loop")))

    @staticmethod
    def _plan_kw(msg: Dict[str, Any]) -> Dict[str, Any]:
        return {"rejoin": msg.get("rejoin") is not False}     # default: leave the drawn line only round an obstacle

    def _push_blocked(self) -> None:
        """Hand the path being driven the obstacles as they are now; it re-routes when it has to."""
        m = self.missions.current
        if m is not None and m.path is not None and self.missions.busy:
            if m.set_blocked(self._blocked(self._run_blocked, m.path["cell"])):
                self.logbuf.add("info", f"{self.active.name}: obstacle on the route, taking a new one", "studio")

    def _obstacle(self, msg: Dict[str, Any]) -> None:
        """`obstacle` add / remove / clear: obstacles in metres, in the map frame or (frame "robot") ahead of the robot."""
        action = msg.get("action") or "add"
        source = str(msg.get("source") or "api")[:24]
        if action == "add":
            px, py, ph = self.odom.pose() if self.last_state else (0.0, 0.0, 0.0)
            for b in (msg.get("items") or [msg])[:50]:
                try:
                    x, y = float(b["x"]), float(b["y"])
                    w, hh = abs(float(b.get("w") or 0.2)), abs(float(b.get("h") or b.get("w") or 0.2))
                except (KeyError, TypeError, ValueError):
                    raise ValueError("obstacle add needs x and y in metres (w, h optional)") from None
                if not all(map(math.isfinite, (x, y, w, hh))) or max(w, hh) > 10:
                    raise ValueError("obstacle out of range")
                if (b.get("frame") or msg.get("frame")) == "robot":      # x ahead, y to the left of the robot
                    x, y = px + x * math.cos(ph) - y * math.sin(ph), py + x * math.sin(ph) + y * math.cos(ph)
                    w = hh = max(w, hh)
                oid = str(b.get("id") or f"o{int(time.time() * 1000):x}{len(self.obstacles)}")[:40]
                item = {"id": oid, "x": round(x, 3), "y": round(y, 3), "w": round(w, 3), "h": round(hh, 3),
                        "source": source, "t": time.time()}
                self.obstacles = [o for o in self.obstacles if o["id"] != oid][-199:] + [item]
        elif action == "remove":
            ids = {str(i) for i in (msg.get("ids") or [msg.get("id")])}
            self.obstacles = [o for o in self.obstacles if o["id"] not in ids]
        elif action == "clear":
            only = msg.get("source")
            self.obstacles = [o for o in self.obstacles if only and o["source"] != only]
        else:
            raise ValueError(f"unknown obstacle action {action!r}")
        self.broadcast(self.obstacles_message())
        self._push_blocked()

    async def _path(self, msg: Dict[str, Any], ws: Optional[ServerConnection]) -> None:
        action = msg.get("action")
        if action == "plan":
            out = await asyncio.to_thread(plan_path, *self._plan_args(msg), **self._plan_kw(msg))
            await self._reply(ws, {"type": "path_plan", "robot": self.robot_id, "req": msg.get("req"), **out})
        elif action == "run":
            name = str(msg.get("name") or "").strip()[:40]
            title = f"Follow {name}" if name else "Follow the path on the map"
            if not await self._ensure_robot():
                self.broadcast({"type": "mission", "id": self.missions.new_id(), "title": title, "status": "failed",
                                "steps": [], "report": {"text": "no robot or simulation available",
                                                        "verdict": "failure", "confidence": 1.0}})
                return
            self._run_blocked = [[int(c[0]), int(c[1])] for c in (msg.get("blocked") or [])]
            self.missions.start_path(title, self._plan_path(msg))
        elif action == "obstacles":     # the blocked cells changed on the map while the path is being driven
            self._run_blocked = [[int(c[0]), int(c[1])] for c in (msg.get("blocked") or [])]
            self._push_blocked()
        elif action == "save":
            try:
                self.paths.save(msg)
            except PathError as e:
                raise ValueError(str(e)) from None
            self.broadcast(self.paths_message())
        elif action == "delete":
            self.paths.delete(msg.get("id"))
            self.broadcast(self.paths_message())
        else:
            raise ValueError(f"unknown path action {action!r}")

    # ---- the game controller's buttons: one saved set per robot (data/workspaces/<id>/controller.json)
    def pad_profile_message(self, robot_id: Optional[str] = None) -> Dict[str, Any]:
        rid = robot_id or self.robot_id
        prof = read_json(self.workspaces[rid].path("controller.json"), None) if rid in self.workspaces else None
        return {"type": "pad_profile", "robot": rid, "profile": prof if isinstance(prof, dict) else None}

    def _pad_profile(self, msg: Dict[str, Any], ws: Optional[ServerConnection]) -> None:
        rid = str(msg.get("robot") or self.robot_id)
        if rid not in self.workspaces:
            raise ValueError(f"unknown robot {rid!r}")
        if msg.get("action") == "save":
            prof = msg.get("profile")
            if not isinstance(prof, dict) or not isinstance(prof.get("bindings"), dict):
                raise ValueError("pad_profile save needs a profile with bindings")
            write_json(self.workspaces[rid].path("controller.json"), {**prof, "robot": rid, "saved_at": time.time()})
            self.broadcast(self.pad_profile_message(rid), skip=ws)
        else:
            asyncio.ensure_future(self._reply(ws, self.pad_profile_message(rid)))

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
                se = self.sessions.get(ws)
                if se is not None:
                    se.last = time.time()
                if t == "hello":
                    if self.phone.connected and self.phone.ws is not ws:
                        log.info("new phone replaces %s", self.phone.name)
                    self.phone.attach(ws, msg)
                    attached = True
                    if se is not None:
                        se.name = str(self.phone.name)[:40]
                        if se.device in ("Unknown device", "Apple device") and msg.get("model"):
                            se.device = "iPhone" if str(msg["model"]).startswith("iPhone") else str(msg["model"])[:24]
                        self._send_sessions()
                    self.broadcast(self.phone_message())
                    self._send_link()
                    continue
                if not attached:  # tolerate phones that skip hello
                    self.phone.attach(ws, {})
                    attached = True
                    self.broadcast(self.phone_message())
                self._handle_phone(msg)
        finally:
            if self.phone.detach(ws):
                self.broadcast(self.phone_message())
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
            if t == "emote" and _face_word(msg.get("name")):
                self.set_face(expr=msg.get("name"), source="phone")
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
            self.broadcast(self.phone_message())
        else:
            log.debug("phone sent unknown %r", t)


MOVE_LOG_RE = re.compile(r"^move (\w+) (start|done|stopped|refused)\b:?\s*(.*)$")


FACE_LOOKS = ("wander", "follow", "still")
_FACE_WORD_RE = re.compile(r"^[a-z][a-z0-9_]{0,23}$")


def _face_word(x: Any) -> Optional[str]:
    return x if isinstance(x, str) and _FACE_WORD_RE.match(x) else None


def _detections(x: Any) -> list:
    """`frame.detections` from the phone app: [{label, conf, box: [x, y, w, h]}], box normalized 0..1.
    Anything malformed is dropped; at most 20 are kept."""
    out: list = []
    if not isinstance(x, list):
        return out
    for d in x[:40]:
        box = d.get("box") if isinstance(d, dict) else None
        if not isinstance(box, list) or len(box) != 4 or not all(
                isinstance(b, (int, float)) and not isinstance(b, bool) and math.isfinite(b) for b in box):
            continue
        out.append({"label": str(d.get("label") or "")[:24], "conf": round(max(0.0, min(1.0, _num(d.get("conf")))), 3),
                    "box": [round(max(-1.0, min(2.0, float(b))), 4) for b in box]})
        if len(out) == 20:
            break
    return out


def lan_addresses() -> list:
    """This PC's IPv4 addresses a phone could reach (the default route's first), never loopback."""
    import socket
    out: list = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(("192.0.2.1", 9))        # no packet is sent: this only picks the outgoing interface
            out.append(s.getsockname()[0])
        finally:
            s.close()
    except OSError:
        pass
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if ip not in out and not ip.startswith("127."):
                out.append(ip)
    except OSError:
        pass
    return [ip for ip in out if not ip.startswith("127.")]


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
