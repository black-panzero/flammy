"""SimRobot: runs a robot simulator (robots/<id>/sim/<id>_sim.py, loaded by perceptx_studio.sims from the
manifest `sim:` block, protocol/SIM_INTERFACE.md) in a real-time background thread and exposes it as an FWP1
UDP endpoint on 127.0.0.1:4211 (src = 4), so RobotLink — or the iPhone app, or any tool — talks to the
sim exactly like to the real robot. Robots with joints also get JOINTS frames at JOINTS_HZ; sims with imu() /
actuators() (Flamy) send IMU / ACTUATORS with every STATE, and drain_logs() becomes broadcast LOG frames.
"""
from __future__ import annotations

import inspect
import logging
import queue
import socket
import threading
import time
from typing import Any, Callable, Dict, List, Optional, Tuple

from . import protocol as P

log = logging.getLogger("studio.sim")

Addr = Tuple[str, int]
DT = 1.0 / 200.0
MAX_SUBSCRIBERS = 3
SUBSCRIBER_TTL_S = 5.0
JOINTS_HZ = 20.0
TERRAINS = ("flat", "rough", "rocks", "ramp")

# scenario name -> (randomize on reset, phone mass delta in grams or None)
NOMINAL_PHONE_G = 174.0
SCENARIOS: Dict[str, Tuple[bool, Optional[float]]] = {
    "flat_floor": (False, None),
    "default": (False, None),
    "randomized": (True, None),
    "heavy_phone": (False, 174.0 + 40),
    "light_phone": (False, 174.0 - 40),
}


def default_factory() -> Any:
    from .sims import load_sim  # lazy; robots/flamy/sim/flamy_sim.py
    return load_sim("flamy")()


class SimRobot:
    def __init__(self, host: str = "127.0.0.1", port: int = 4211,
                 factory: Callable[[], Any] = default_factory,
                 on_change: Optional[Callable[[], None]] = None) -> None:
        self.host, self.port = host, port
        self.factory = factory
        self.on_change = on_change or (lambda: None)
        self.scenario = "flat_floor"
        self.terrain = "flat"
        self.robot_id = getattr(factory, "robot_id", "flamy")
        self.phone_mass_g = NOMINAL_PHONE_G
        self.realtime_factor = 0.0
        self.error: Optional[str] = None
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._cmds: "queue.Queue[Tuple[str, tuple]]" = queue.Queue()
        self._subs: Dict[Addr, float] = {}
        self._seq = 0
        self._mass_changed = False
        self._handle_seq = False
        self._user_mass: Optional[float] = None
        self.sim: Any = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def status(self) -> Dict[str, Any]:
        return {"running": self.running, "realtime_factor": round(self.realtime_factor, 3),
                "scenario": self.scenario, "phone_mass_g": self.phone_mass_g, "robot": self.robot_id,
                "terrain": self.terrain, "error": None if self.running else self.error}

    def set_factory(self, factory: Callable[[], Any], robot_id: str) -> None:
        """Swap the robot (call while stopped; the next start() builds the new sim)."""
        self.factory, self.robot_id = factory, robot_id
        self.error, self.sim, self.terrain = None, None, "flat"
        self.scenario, self.phone_mass_g, self._user_mass, self._mass_changed = "flat_floor", NOMINAL_PHONE_G, None, False

    # ---------- control (thread-safe, called from the asyncio side) ----------
    def start(self, scenario: Optional[str] = None) -> bool:
        if self.running:
            if scenario:
                self._cmds.put(("scenario", (scenario,)))
            return True
        if scenario:
            self.scenario = scenario if scenario in SCENARIOS else "flat_floor"
        self.error = None
        self._stop.clear()
        self._ready.clear()
        self._thread = threading.Thread(target=self._run, name="sim", daemon=True)
        self._thread.start()
        self._ready.wait(timeout=10)
        if not self.running:
            log.error("sim failed to start: %s", self.error)
            self.on_change()
            return False
        self.on_change()
        return True

    def stop(self) -> None:
        if self._thread is None:
            return
        self._stop.set()
        self._thread.join(timeout=3)
        self._thread = None
        self.realtime_factor = 0.0
        log.info("sim stopped")
        self.on_change()

    def reset(self, scenario: Optional[str] = None) -> None:
        if scenario:
            self.scenario = scenario if scenario in SCENARIOS else "flat_floor"
        self._cmds.put(("scenario" if scenario else "reset", (scenario,) if scenario else ()))

    def push(self, force_n: float = 2.0, duration_s: float = 0.2) -> None:
        self._cmds.put(("push", (float(force_n), float(duration_s))))

    def set_phone_mass(self, grams: float) -> None:
        """Explicit phone mass override (kept across resets until a scenario sets its own)."""
        self._cmds.put(("phone_mass", (float(grams),)))

    def set_terrain(self, name: str) -> None:
        if name not in TERRAINS:
            raise ValueError(f"unknown terrain {name!r} (use {', '.join(TERRAINS)})")
        self.terrain = name
        self._cmds.put(("terrain", (name,)))

    def estop(self) -> None:
        """Direct ESTOP into the virtual firmware (in addition to the UDP path)."""
        self._cmds.put(("estop", ()))

    # ---------- thread ----------
    def _run(self) -> None:
        sock: Optional[socket.socket] = None
        try:
            self.sim = self.factory()
            try:
                self._handle_seq = "seq" in inspect.signature(self.sim.handle).parameters
            except (TypeError, ValueError):
                self._handle_seq = False
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((self.host, self.port))
            sock.setblocking(False)
            self._apply_scenario(self.scenario)
            if self.terrain != "flat" and hasattr(self.sim, "set_terrain"):
                self.sim.set_terrain(self.terrain)
        except Exception as e:
            self.error = str(e) if type(e).__name__ == "SimUnavailable" else f"{type(e).__name__}: {e}"
            if sock:
                sock.close()
            self._ready.set()
            return
        log.info("sim robot on udp %s:%d (FWP1, src=4)", self.host, self.port)
        self._ready.set()
        try:
            self._loop(sock)
        except Exception as e:  # pragma: no cover - surfaced via status/log
            self.error = f"{type(e).__name__}: {e}"
            log.exception("sim crashed")
        finally:
            sock.close()
            self._subs.clear()

    def _loop(self, sock: socket.socket) -> None:
        sim = self.sim
        next_t = time.perf_counter()
        next_telem = next_joints = sim.time
        has_joints = callable(getattr(sim, "joints", None))
        has_logs = callable(getattr(sim, "drain_logs", None))
        rtf_wall, rtf_sim = time.perf_counter(), sim.time
        last_time = sim.time
        while not self._stop.is_set():
            self._drain_cmds()
            self._drain_socket(sock)
            t0 = time.perf_counter()
            sim.step(DT)
            loop_us = int((time.perf_counter() - t0) * 1e6)
            if sim.time < last_time:    # a reset put the sim clock back: telemetry is scheduled on that clock
                next_telem = next_joints = rtf_sim = sim.time
            last_time = sim.time
            if sim.time >= next_telem:
                next_telem = sim.time + 1.0 / self._telem_hz()
                self._broadcast_state(sock, loop_us)
            if has_joints and sim.time >= next_joints:
                next_joints = sim.time + 1.0 / JOINTS_HZ
                self._broadcast_joints(sock)
            if has_logs:
                self._broadcast_logs(sock)
            now = time.perf_counter()
            if now - rtf_wall >= 1.0:
                self.realtime_factor = (sim.time - rtf_sim) / (now - rtf_wall)
                rtf_wall, rtf_sim = now, sim.time
            next_t += DT
            delay = next_t - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
            elif delay < -0.25:  # fell far behind (debugger, heavy load): don't try to catch up
                next_t = time.perf_counter()

    def _telem_hz(self) -> float:
        params = getattr(self.sim, "params", None)
        hz: Any = None
        if isinstance(params, dict):
            hz = params.get("telem_hz", params.get(20))
        try:
            return max(5.0, min(100.0, float(hz)))
        except (TypeError, ValueError):
            return 50.0

    def _drain_cmds(self) -> None:
        while True:
            try:
                cmd, args = self._cmds.get_nowait()
            except queue.Empty:
                return
            try:
                if cmd == "reset":
                    self._apply_scenario(self.scenario)
                elif cmd == "scenario":
                    self.scenario = args[0] if args[0] in SCENARIOS else "flat_floor"
                    self._apply_scenario(self.scenario)
                elif cmd == "phone_mass":
                    self._user_mass = args[0]
                    if hasattr(self.sim, "set_phone_mass"):
                        self.sim.set_phone_mass(args[0])
                    self.phone_mass_g = args[0]
                elif cmd == "push":
                    self.sim.push(*args)
                elif cmd == "terrain":
                    if hasattr(self.sim, "set_terrain"):
                        self.sim.set_terrain(args[0])
                elif cmd == "estop":
                    self.sim.handle(P.ESTOP, b"", P.SRC_STUDIO)
            except Exception as e:
                log.warning("sim %s failed: %s", cmd, e)

    def _apply_scenario(self, name: str) -> None:
        randomize, phone_g = SCENARIOS.get(name, (False, None))
        if phone_g is not None:
            self._user_mass = None
        grams = phone_g if phone_g is not None else (self._user_mass or NOMINAL_PHONE_G)
        if hasattr(self.sim, "set_phone_mass") and (grams != NOMINAL_PHONE_G or self._mass_changed):
            self.sim.set_phone_mass(grams)
            self._mass_changed = grams != NOMINAL_PHONE_G
        self.phone_mass_g = grams
        self.sim.reset(randomize=randomize)

    def _drain_socket(self, sock: socket.socket) -> None:
        for _ in range(64):
            try:
                data, addr = sock.recvfrom(512)
            except (BlockingIOError, InterruptedError):
                return
            except OSError:
                return
            try:
                fr = P.decode(data)
            except ValueError:
                continue
            self._subscribe(addr, fr.type)
            try:
                args = (fr.type, fr.payload, fr.src) + ((fr.seq,) if self._handle_seq else ())
                replies: List[Tuple[int, bytes]] = self.sim.handle(*args) or []
            except Exception as e:
                log.warning("sim handle(0x%02x) failed: %s", fr.type, e)
                replies = [(P.ACK, P.ack(fr.type, fr.seq, 2))]
            for t, p in replies:
                self._sendto(sock, t, p, addr)

    def _subscribe(self, addr: Addr, msg_type: int) -> None:
        now = time.monotonic()
        if msg_type in (P.HELLO, P.HEARTBEAT) or addr in self._subs:
            self._subs[addr] = now
        for a, t in list(self._subs.items()):
            if now - t > SUBSCRIBER_TTL_S:
                del self._subs[a]
        while len(self._subs) > MAX_SUBSCRIBERS:
            del self._subs[min(self._subs, key=self._subs.get)]

    def _broadcast_state(self, sock: socket.socket, loop_us: int) -> None:
        if not self._subs:
            return
        st = self.sim.state()
        if not getattr(st, "loop_us", 0):
            st.loop_us = loop_us
        frames = [(P.STATE, st.pack())]
        for name, typ in (("imu", P.IMU), ("actuators", P.ACTUATORS)):
            fn = getattr(self.sim, name, None)
            if callable(fn):
                try:
                    frames.append((typ, fn().pack()))
                except Exception as e:  # a sim bug must not kill telemetry
                    log.debug("sim %s() failed: %s", name, e)
        for addr in list(self._subs):
            for t, payload in frames:
                self._sendto(sock, t, payload, addr)

    def _broadcast_logs(self, sock: socket.socket) -> None:
        try:
            entries = self.sim.drain_logs() or []
        except Exception as e:
            log.debug("sim drain_logs() failed: %s", e)
            return
        for level, text in entries:
            for addr in list(self._subs):
                self._sendto(sock, P.LOG, P.log(int(level), str(text)), addr)

    def _broadcast_joints(self, sock: socket.socket) -> None:
        if not self._subs:
            return
        try:
            angles = list(self.sim.joints() or [])
        except Exception as e:  # a sim bug must not kill telemetry
            log.debug("sim joints() failed: %s", e)
            return
        if not angles:
            return
        payload = P.joints(angles)
        for addr in list(self._subs):
            self._sendto(sock, P.JOINTS, payload, addr)

    def _sendto(self, sock: socket.socket, t: int, p: bytes, addr: Addr) -> None:
        self._seq = (self._seq + 1) & 0xFF
        try:
            sock.sendto(P.encode(t, p, self._seq, P.SRC_SIM), addr)
        except OSError as e:
            log.debug("sim send to %s failed: %s", addr, e)
