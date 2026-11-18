"""RobotLink: Studio's FWP1 link to a real Flamy over Wi-Fi UDP (port 4210) or USB serial, or the sim robot
(127.0.0.1:4211).

- USB: addr "usb:/dev/ttyUSB0" (or a bare /dev/tty* path). 115200 8N1, each frame COBS-encoded + 0x00 (the
  firmware's link_serial). Text lines the firmware prints before the first binary frame are ignored. If the
  board goes away (unplugged, reset by an upload) the port is reopened every second while the link stays up.

- discovery: broadcast HELLO to 255.255.255.255:<robot_port>, first INFO wins
- HEARTBEAT at 5 Hz keeps us subscribed to telemetry
- DRIVE (or DRIVE3 for holonomic commands) is re-sent (ttl 300 ms) only while the UI keeps sending drive messages; once the UI has been
  silent for > 300 ms we stop, so the robot's own TTL ramps the setpoint to 0
- RTT from PARAM_GET(rtt_param_id: telem_hz on Flamy, the first manifest param elsewhere) → PARAM round trips (1 Hz), HELLO → INFO on connect
- ESTOP is sent 3× (0 / 25 / 50 ms) for robustness against packet loss
"""
from __future__ import annotations

import asyncio
import errno
import struct
import logging
import os
import re
import time
from typing import Any, Callable, Dict, Optional, Tuple

try:  # POSIX only; on Windows the USB serial features are off and the Wi-Fi (UDP) link still works
    import fcntl
    import termios
except ImportError:  # pragma: no cover (Windows)
    fcntl = termios = None  # type: ignore[assignment]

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
SERIAL_BAUD = 115200
SERIAL_REOPEN_S = 1.0
USB_PREFIX = "usb:"
# what the firmware logs on every Wi-Fi change and every HELLO (robots/flamy/firmware/src/link_udp.cpp)
WIFI_FAILED = re.compile(r"^Wi-Fi join failed: '([^']*)': (.+)$")
WIFI_STATUS = re.compile(r"^Wi-Fi status: (STA|AP|JOINING)\s*(\d+\.\d+\.\d+\.\d+)?\s*'([^']*)'")


def serial_port_of(addr: Optional[str]) -> Optional[str]:
    """"usb:/dev/ttyUSB0" or "/dev/ttyUSB0" -> "/dev/ttyUSB0"; anything else (an IP) -> None."""
    if not addr:
        return None
    a = str(addr).strip()
    if a.startswith(USB_PREFIX):
        return a[len(USB_PREFIX):] or None
    return a if a.startswith("/dev/") else None


def parse_wifi_status(text: str) -> Optional[Dict[str, Any]]:
    """A robot LOG line -> {"mode": "sta"|"ap"|"joining", "ip", "ssid"} or None."""
    m = WIFI_STATUS.match(text or "")
    if not m:
        return None
    return {"mode": m.group(1).lower(), "ip": m.group(2), "ssid": m.group(3)}


def cobs_decode(data: bytes) -> bytes:
    """One COBS block without its 0x00 delimiter -> the frame. ValueError on malformed input."""
    out, i, n = bytearray(), 0, len(data)
    while i < n:
        code = data[i]
        if code == 0 or i + code > n:
            raise ValueError("bad COBS")
        out += data[i + 1:i + code]
        i += code
        if code < 0xFF and i < n:
            out.append(0)
    return bytes(out)


class SerialPort:
    """Raw 8N1 port on the event loop: COBS frames in (to `on_frame`) and out."""

    def __init__(self, path: str, on_frame: Callable[[bytes], None], on_lost: Callable[[str], None],
                 baud: int = SERIAL_BAUD) -> None:
        self.path = path
        self.baud = baud
        self.on_frame = on_frame
        self.on_lost = on_lost
        self.fd: Optional[int] = None
        self._buf = b""
        self.loop: Optional[asyncio.AbstractEventLoop] = None

    def open(self) -> None:
        if termios is None:
            raise OSError(errno.ENOTSUP, "the USB serial link needs Linux; on Windows connect the robot over Wi-Fi")
        try:
            fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as e:
            if e.errno == errno.EACCES:
                raise OSError(e.errno, f"permission denied on {self.path}: run  sudo usermod -aG dialout $USER  "
                                       "and log in again (or  sudo chmod a+rw " + self.path + "  for now)") from None
            if e.errno == errno.EBUSY:
                raise OSError(e.errno, f"{self.path} is busy (the serial monitor or an upload has it)") from None
            raise OSError(e.errno, f"cannot open {self.path}: {e.strerror}") from None
        try:
            a = termios.tcgetattr(fd)
            a[0] = 0
            a[1] = 0
            a[2] = (a[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | getattr(termios, "CRTSCTS", 0))) \
                | termios.CS8 | termios.CREAD | termios.CLOCAL
            a[2] &= ~termios.HUPCL                       # closing must not reset the board
            a[3] = 0
            a[4] = a[5] = getattr(termios, f"B{self.baud}", termios.B115200)
            a[6][termios.VMIN] = 0
            a[6][termios.VTIME] = 0
            termios.tcsetattr(fd, termios.TCSANOW, a)
            termios.tcflush(fd, termios.TCIFLUSH)
        except termios.error as e:
            os.close(fd)
            raise OSError(errno.ENOTTY, f"{self.path} is not a serial port ({e})") from None
        self.fd, self._buf = fd, b""
        self.loop = asyncio.get_running_loop()
        self.loop.add_reader(fd, self._readable)

    @property
    def is_open(self) -> bool:
        return self.fd is not None

    def _readable(self) -> None:
        if self.fd is None:
            return
        try:
            data = os.read(self.fd, 65536)
        except BlockingIOError:
            return
        except OSError as e:          # EIO: unplugged / re-enumerated
            self.close()
            self.on_lost(f"{self.path}: {e.strerror}")
            return
        if not data:
            return
        self._buf += data
        *chunks, self._buf = self._buf.split(b"\0")
        if len(self._buf) > 4096:     # text with no terminator: drop it
            self._buf = b""
        for c in chunks:
            if not c:
                continue
            try:
                self.on_frame(cobs_decode(c))
            except ValueError:
                pass                  # a text log line or noise

    def write(self, frame: bytes) -> bool:
        if self.fd is None:
            return False
        data = P.cobs_encode(frame)
        try:
            return os.write(self.fd, data) == len(data)
        except BlockingIOError:
            return False              # TX full: drop (like a lost datagram)
        except OSError as e:
            self.close()
            self.on_lost(f"{self.path}: {e.strerror}")
            return False

    async def reset_board(self) -> bool:
        """Pulse the dev board's EN through RTS (DTR released, so it boots the app, not the bootloader)."""
        if self.fd is None or fcntl is None:
            return False
        TIOCMBIS, TIOCMBIC, DTR, RTS = 0x5416, 0x5417, 0x002, 0x004
        try:
            fcntl.ioctl(self.fd, TIOCMBIC, struct.pack("I", DTR))
            fcntl.ioctl(self.fd, TIOCMBIS, struct.pack("I", RTS))
            await asyncio.sleep(0.12)
            fcntl.ioctl(self.fd, TIOCMBIC, struct.pack("I", RTS))
            return True
        except OSError:
            return False

    def close(self) -> None:
        fd, self.fd = self.fd, None
        if fd is None:
            return
        try:
            if self.loop:
                self.loop.remove_reader(fd)
        except Exception:
            pass
        try:
            os.close(fd)
        except OSError:
            pass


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
        self.serial: Optional[SerialPort] = None   # set when the link is over USB
        self.serial_baud = SERIAL_BAUD              # the robot's USB link speed (manifest firmware.monitor_baud)
        self.serial_error: Optional[str] = None
        self.wifi: Optional[Dict[str, Any]] = None  # the robot's last "Wi-Fi status" (mode, ip, ssid)
        self.wifi_failed: Optional[Dict[str, Any]] = None  # its last "Wi-Fi join failed" (ssid, why)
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

    @property
    def serial_path(self) -> Optional[str]:
        return self.serial.path if self.serial is not None else None

    @property
    def via(self) -> str:
        """How the link reaches the robot: "usb" | "wifi" | "sim" | "none"."""
        if self.target == "none":
            return "none"
        if self.target == "sim":
            return "sim"
        return "usb" if self.serial is not None else "wifi"

    def status(self) -> Dict[str, Any]:
        addr = (USB_PREFIX + self.serial.path) if self.serial is not None else \
            (f"{self.addr[0]}:{self.addr[1]}" if self.addr else None)
        return {"target": self.target, "addr": addr, "via": self.via,
                "rtt_ms": None if self.rtt_ms is None else round(self.rtt_ms, 1),
                "connected": self.connected, "error": self.serial_error}

    # ---------- lifecycle ----------
    async def connect(self, target: str, addr: Optional[str] = None) -> None:
        """target 'sim' → sim_addr; 'real' → addr ('ip' / 'ip:port') or broadcast discovery if None/'auto'."""
        async with self._lock:
            await self._connect(target, addr)

    async def _connect(self, target: str, addr: Optional[str]) -> None:
        await self._close()
        self.info, self.params, self.rtt_ms, self.last_rx = None, {}, None, 0.0
        self.serial_error = None
        port = serial_port_of(addr) if target == "real" else None
        if port:
            self.wifi = None
            self.serial = SerialPort(port, self._on_serial_frame, self._on_serial_lost, self.serial_baud)
            self.target = "real"
            self.addr = ("usb", 0)
            try:
                self.serial.open()
                self._send_hello(self.addr)
                log.info("link → real over USB %s (%d baud)", port, self.serial_baud)
            except OSError as e:
                self.serial_error = e.strerror or str(e)
                log.warning("USB link: %s", self.serial_error)
            self._tasks += [asyncio.create_task(self._heartbeat_loop()),
                            asyncio.create_task(self._drive_loop()),
                            asyncio.create_task(self._rtt_loop()),
                            asyncio.create_task(self._watch_loop()),
                            asyncio.create_task(self._serial_reopen_loop())]
            self.on_change()
            return
        loop = asyncio.get_running_loop()
        self._transport, _ = await loop.create_datagram_endpoint(
            lambda: _Proto(self), local_addr=("0.0.0.0", 0), allow_broadcast=True)
        self.target = target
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
        if self.serial is not None:
            self.serial.close()
            self.serial = None
        if self.target != "none":
            self.target, self.addr = "none", None
            self._was_connected = False
            self.on_change()

    # ---------- tx ----------
    def send(self, msg_type: int, payload: bytes = b"", addr: Optional[Addr] = None) -> bool:
        if self.serial is not None:
            self._seq = (self._seq + 1) & 0xFF
            return self.serial.write(P.encode(msg_type, payload, self._seq, P.SRC_STUDIO))
        dest = addr or self.addr
        if self._transport is None or dest is None:
            return False
        self._seq = (self._seq + 1) & 0xFF
        self._transport.sendto(P.encode(msg_type, payload, self._seq, P.SRC_STUDIO), dest)
        return True

    def wifi_set(self, ssid: str, password: str) -> bool:
        """WIFI_SET: the robot stores the network and joins it (empty ssid = forget it -> its own soft-AP)."""
        return self.send(P.WIFI_SET, P.wifi_set(ssid, password))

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
    def _on_serial_frame(self, data: bytes) -> None:
        self.serial_error = None
        self._on_datagram(data, self.addr or ("usb", 0))

    def _on_serial_lost(self, why: str) -> None:
        log.warning("USB link lost (%s); reopening", why)
        self.serial_error = f"board disconnected ({why})"
        self.on_change()

    async def _serial_reopen_loop(self) -> None:
        while True:
            await asyncio.sleep(SERIAL_REOPEN_S)
            sp = self.serial
            if sp is None or sp.is_open:
                continue
            try:
                sp.open()
                self.serial_error = None
                log.info("USB link: %s reopened", sp.path)
                self._send_hello(self.addr or ("usb", 0))
                self.on_change()
            except OSError as e:
                msg = e.strerror or str(e)
                if msg != self.serial_error:
                    self.serial_error = msg
                    self.on_change()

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
        elif fr.type == P.LOG:
            text = P.to_dict(fr).get("text", "")
            f = WIFI_FAILED.match(text)
            if f:
                self.wifi_failed = {"ssid": f.group(1), "why": f.group(2), "t": time.time()}
                self.on_change()
            w = parse_wifi_status(text)
            if w is not None and w["mode"] == "sta":
                self.wifi_failed = None
            if w is not None:
                changed = self.wifi is None or any(self.wifi.get(k) != w[k] for k in w)
                self.wifi = {**w, "t": time.time()}
                if changed:
                    self.on_change()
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

    async def scan(self, timeout_s: float = 1.5, dest: Optional[str] = None) -> list:
        """Ask "which robots are on this network": broadcast HELLO from a socket of its own (the current
        link is left alone) and collect every INFO that comes back within `timeout_s`. With `dest` (an IP)
        only that address is asked (can this laptop reach the robot there?)."""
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
                tr.sendto(hello, (dest or self.broadcast_addr, self.robot_port))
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
