"""RobotLink: Studio's FWP1-over-UDP link to a real Flamy (port 4210) or the sim robot (127.0.0.1:4211).

- discovery: broadcast HELLO to 255.255.255.255:<robot_port>, first INFO wins
- HEARTBEAT at 5 Hz keeps us subscribed to telemetry
- DRIVE (or DRIVE3 for holonomic commands) is re-sent (ttl 300 ms) only while the UI keeps sending drive messages; once the UI has been
  silent for > 300 ms we stop, so the robot's own TTL ramps the setpoint to 0
- RTT from PARAM_GET(rtt_param_id: telem_hz on Flamy, the first manifest param elsewhere) → PARAM round trips (1 Hz), HELLO → INFO on connect
- ESTOP is sent 3× (0 / 25 / 50 ms) for robustness against packet loss
"""
from __future__ import annotations

import asyncio
import logging
import time
from typing import Any, Callable, Dict, Optional, Tuple

from . import protocol as P

log = logging.getLogger("studio.link")

Addr = Tuple[str, int]
FrameCb = Callable[[P.Frame, Addr], None]

DRIVE_TTL_MS = 300
UI_SILENCE_S = 0.300
DRIVE_RESEND_S = 0.100
HEARTBEAT_S = 0.200
RTT_PROBE_S = 1.0
RTT_PARAM_ID = 20  # telem_hz
CONNECTED_TIMEOUT_S = 1.0
DISCOVERY_TIMEOUT_S = 10.0


class _Proto(asyncio.DatagramProtocol):
    def __init__(self, link: "RobotLink") -> None:
        self.link = link

    def datagram_received(self, data: bytes, addr: Any) -> None:
        self.link._on_datagram(data, (addr[0], addr[1]))

    def error_received(self, exc: Exception) -> None:
        log.debug("udp error: %s", exc)


class RobotLink:
    def __init__(self, on_frame: FrameCb, on_change: Optional[Callable[[], None]] = None,
                 robot_port: int = 4210, sim_addr: Addr = ("127.0.0.1", 4211),
                 name: str = "Perceptx Studio", broadcast_addr: str = "255.255.255.255") -> None:
        self.on_frame = on_frame
        self.on_change = on_change or (lambda: None)
        self.robot_port = robot_port
        self.sim_addr = sim_addr
        self.name = name
        self.broadcast_addr = broadcast_addr
        self.rtt_param_id = RTT_PARAM_ID  # must be a param the robot knows (else it ACKs "bad payload")
        self.target = "none"            # real | sim | none
        self.addr: Optional[Addr] = None
        self.rtt_ms: Optional[float] = None
        self.info: Optional[Dict[str, Any]] = None
        self.params: Dict[int, float] = {}
        self.last_rx = 0.0
        self._transport: Optional[asyncio.DatagramTransport] = None
        self._tasks: list = []
        self._seq = 0
        self._t0 = time.monotonic()
        self._drive: Tuple[float, float] = (0.0, 0.0)  # mm/s, mrad/s
        self._vy: Optional[float] = None               # mm/s; not None -> send DRIVE3
        self._last_ui_drive = 0.0
        self._last_drive_tx = 0.0
        self._rtt_sent: Optional[float] = None
        self._hello_sent: Optional[float] = None
        self._was_connected = False
        self._lock = asyncio.Lock()

    # ---------- status ----------
    @property
    def connected(self) -> bool:
        return self.addr is not None and (time.monotonic() - self.last_rx) < CONNECTED_TIMEOUT_S

    def status(self) -> Dict[str, Any]:
        return {"target": self.target, "addr": f"{self.addr[0]}:{self.addr[1]}" if self.addr else None,
                "rtt_ms": None if self.rtt_ms is None else round(self.rtt_ms, 1),
                "connected": self.connected}

    # ---------- lifecycle ----------
    async def connect(self, target: str, addr: Optional[str] = None) -> None:
        """target 'sim' → sim_addr; 'real' → addr ('ip' / 'ip:port') or broadcast discovery if None/'auto'."""
        async with self._lock:
            await self._connect(target, addr)

    async def _connect(self, target: str, addr: Optional[str]) -> None:
        await self._close()
        loop = asyncio.get_running_loop()
        self._transport, _ = await loop.create_datagram_endpoint(
            lambda: _Proto(self), local_addr=("0.0.0.0", 0), allow_broadcast=True)
        self.target = target
        self.info, self.params, self.rtt_ms, self.last_rx = None, {}, None, 0.0
        if target == "sim":
            self.addr = parse_addr(addr, self.sim_addr[1]) if addr and addr != "auto" else self.sim_addr
        elif addr and addr != "auto":
            self.addr = parse_addr(addr, self.robot_port)
        else:
            self.addr = None
            self._tasks.append(asyncio.create_task(self._discover()))
        if self.addr:
            self._send_hello(self.addr)
            log.info("link → %s %s:%d", target, *self.addr)
        self._tasks += [asyncio.create_task(self._heartbeat_loop()),
                        asyncio.create_task(self._drive_loop()),
                        asyncio.create_task(self._rtt_loop()),
                        asyncio.create_task(self._watch_loop())]
        self.on_change()

    async def close(self) -> None:
        async with self._lock:
            await self._close()

    async def _close(self) -> None:
        for t in self._tasks:
            t.cancel()
        for t in self._tasks:
            try:
                await t
            except (asyncio.CancelledError, Exception):
                pass
        self._tasks = []
        if self._transport is not None:
            self._transport.close()
            self._transport = None
        if self.target != "none":
            self.target, self.addr = "none", None
            self._was_connected = False
            self.on_change()

    # ---------- tx ----------
    def send(self, msg_type: int, payload: bytes = b"", addr: Optional[Addr] = None) -> bool:
        dest = addr or self.addr
        if self._transport is None or dest is None:
            return False
        self._seq = (self._seq + 1) & 0xFF
        self._transport.sendto(P.encode(msg_type, payload, self._seq, P.SRC_STUDIO), dest)
        return True

    def _send_hello(self, dest: Addr) -> None:
        self._hello_sent = time.monotonic()
        self.send(P.HELLO, P.hello(P.SRC_STUDIO, self.name), dest)

    def drive(self, v_mm_s: float, w_mrad_s: float, vy_mm_s: Optional[float] = None) -> None:
        """Called for every UI drive message (~20 Hz). Sent now, re-sent while the UI keeps talking.
        With vy_mm_s (holonomic robots, or any strafe request) the frame is DRIVE3 (vx = v)."""
        self._drive = (v_mm_s, w_mrad_s)
        self._vy = vy_mm_s
        self._last_ui_drive = time.monotonic()
        self._send_drive()

    def _send_drive(self) -> None:
        self._last_drive_tx = time.monotonic()
        if self._vy is not None:
            self.send(P.DRIVE3, P.drive3(self._drive[0], self._vy, self._drive[1], DRIVE_TTL_MS))
        else:
            self.send(P.DRIVE, P.drive(self._drive[0], self._drive[1], DRIVE_TTL_MS))

    def stop_drive(self) -> None:
        """Stop re-sending the last UI drive command and send one zero setpoint (workspace switch)."""
        self._last_ui_drive = 0.0
        if self._drive != (0.0, 0.0) or self._vy:
            self._drive, self._vy = (0.0, 0.0), (0.0 if self._vy is not None else None)
            self._send_drive()

    def estop(self) -> None:
        self._last_ui_drive = 0.0  # stop any drive re-sends
        loop = asyncio.get_running_loop()
        for i in range(3):
            loop.call_later(0.025 * i, self.send, P.ESTOP, b"")

    def param_set(self, pid: int, value: float) -> None:
        self.send(P.PARAM_SET, P.param_set(pid, value))

    # ---------- rx ----------
    def _on_datagram(self, data: bytes, addr: Addr) -> None:
        try:
            fr = P.decode(data)
        except ValueError as e:
            log.debug("bad frame from %s: %s", addr, e)
            return
        if self.addr is None:
            if fr.type != P.INFO:
                return
            self.addr = addr  # discovery answer
            log.info("discovered robot at %s:%d", *addr)
            if self._hello_sent is not None:
                self.rtt_ms = (time.monotonic() - self._hello_sent) * 1000
            self._send_hello(addr)  # unicast hello → full PARAM dump + telemetry subscription
        elif addr != self.addr:
            return
        now = time.monotonic()
        self.last_rx = now
        if fr.type == P.INFO:
            self.info = P.to_dict(fr)
            if self._hello_sent is not None and self.rtt_ms is None:
                self.rtt_ms = (now - self._hello_sent) * 1000
        elif fr.type == P.PARAM:
            d = P.to_dict(fr)
            self.params[d["id"]] = d["value"]
            if d["id"] == self.rtt_param_id and self._rtt_sent is not None:
                sample = (now - self._rtt_sent) * 1000
                self.rtt_ms = sample if self.rtt_ms is None else 0.7 * self.rtt_ms + 0.3 * sample
                self._rtt_sent = None
        if not self._was_connected:
            self._was_connected = True
            self.on_change()
        self.on_frame(fr, addr)

    async def scan(self, timeout_s: float = 1.5) -> list:
        """Ask "which robots are on this network": broadcast HELLO from a socket of its own (the current
        link is left alone) and collect every INFO that comes back within `timeout_s`."""
        found: Dict[Addr, Dict[str, Any]] = {}

        class _Scan(asyncio.DatagramProtocol):
            def datagram_received(self, data: bytes, addr: Any) -> None:
                try:
                    fr = P.decode(data)
                    if fr.type == P.INFO:
                        found.setdefault((addr[0], addr[1]), P.to_dict(fr))
                except Exception as e:
                    log.debug("scan: bad frame from %s: %s", addr, e)

        loop = asyncio.get_running_loop()
        tr, _ = await loop.create_datagram_endpoint(_Scan, local_addr=("0.0.0.0", 0), allow_broadcast=True)
        try:
            hello = P.encode(P.HELLO, P.hello(P.SRC_STUDIO, self.name), 0, P.SRC_STUDIO)
            end = loop.time() + timeout_s
            while loop.time() < end:
                tr.sendto(hello, (self.broadcast_addr, self.robot_port))
                await asyncio.sleep(min(0.5, max(0.0, end - loop.time())))
        finally:
            tr.close()
        return [{"addr": f"{a[0]}:{a[1]}", "name": d.get("name"), "board": d.get("board"), "fw": d.get("fw")}
                for a, d in found.items()]

    # ---------- loops ----------
    async def _discover(self) -> None:
        deadline = time.monotonic() + DISCOVERY_TIMEOUT_S
        log.info("discovering robot (broadcast HELLO → %s:%d)", self.broadcast_addr, self.robot_port)
        while self.addr is None and time.monotonic() < deadline:
            self._send_hello((self.broadcast_addr, self.robot_port))
            await asyncio.sleep(0.5)
        if self.addr is None:
            log.warning("no robot answered discovery; keeping on trying every 2 s")
            while self.addr is None:
                self._send_hello((self.broadcast_addr, self.robot_port))
                await asyncio.sleep(2.0)

    async def _heartbeat_loop(self) -> None:
        while True:
            t_ms = int((time.monotonic() - self._t0) * 1000)
            self.send(P.HEARTBEAT, P.heartbeat(t_ms))
            await asyncio.sleep(HEARTBEAT_S)

    async def _drive_loop(self) -> None:
        while True:
            await asyncio.sleep(0.02)
            now = time.monotonic()
            if now - self._last_ui_drive <= UI_SILENCE_S and now - self._last_drive_tx >= DRIVE_RESEND_S:
                self._send_drive()

    async def _rtt_loop(self) -> None:
        while True:
            await asyncio.sleep(RTT_PROBE_S)
            if self.addr is not None:
                self._rtt_sent = time.monotonic()
                self.send(P.PARAM_GET, P.param_get(self.rtt_param_id))
                if self.connected is False and self.target != "none" and time.monotonic() - self.last_rx > 3:
                    self._send_hello(self.addr)  # robot rebooted / sim restarted: resubscribe

    async def _watch_loop(self) -> None:
        while True:
            await asyncio.sleep(0.25)
            c = self.connected
            if c != self._was_connected:
                self._was_connected = c
                if not c:
                    log.warning("link to %s lost", self.target)
                self.on_change()


def parse_addr(s: str, default_port: int) -> Addr:
    s = s.strip()
    if s.count(":") == 1:
        host, port = s.split(":")
        return host, int(port)
    return s, default_port
