"""PadLink: is a game controller (PS4 / PS5 / Xbox / any joystick) really connected to this laptop, and over what.

The browser's Gamepad API cannot answer that: it lists a pad as soon as the OS has an input device for it, and
says nothing about how it got there or whether it went away and came back. Studio decides it here, the same way it
decides the robot link (link.py), and the UI only drives from a pad when this says "connected".

Transports
- USB: the kernel makes an input device on bus 0003 when the cable is in (read from /proc/bus/input/devices).
- Bluetooth: the controller must be paired with the laptop once (system Bluetooth settings, or `pair` below). After
  that, pressing its PS / Home button connects it (bus 0005), or Studio asks BlueZ to connect it (`bluetoothctl`).

State, over time (so the page can say what happened, not only what is):
- "waiting":      no controller has connected since Studio started ("Not connected yet")
- "connecting":   asked BlueZ to connect a paired controller; waiting for it to answer
- "connected":    a controller's input device is present and in use (`transport` "usb" | "bluetooth")
- "lost":         it was connected and went away without anyone asking (cable out, off, out of range, battery)
- "disconnected": the user pressed Disconnect. Not picked up again until it is re-plugged / woken, or Connect

`listen` (on by default): a controller that appears (cable plugged, PS button pressed on a paired pad) is used at
once. Off: only the Connect button connects.

Linux only (procfs + BlueZ). Elsewhere `supported` is false and the UI falls back to the browser's own view.
"""
from __future__ import annotations

import asyncio
import glob
import logging
import os
import re
import shutil
import sys
import time
from typing import Any, Callable, Dict, List, Optional

log = logging.getLogger("studio.pad")

PROC_INPUT = "/proc/bus/input/devices"
POLL_S = 0.5
PAIRED_REFRESH_S = 30.0
BT_CONNECT_TIMEOUT_S = 15.0
BT_APPEAR_TIMEOUT_S = 6.0
PAIR_SCAN_S = 20.0
BUS_USB, BUS_BT = "0003", "0005"
TRANSPORT = {BUS_USB: "usb", BUS_BT: "bluetooth"}

# names BlueZ shows for game controllers (the icon "input-gaming" is the main test; names cover pads without one)
PAD_NAME = re.compile(r"wireless controller|dualshock|dualsense|xbox|gamepad|game ?pad|joy-?con|pro controller|"
                      r"8bitdo|controller", re.I)
MAC = re.compile(r"^[0-9A-F]{2}(:[0-9A-F]{2}){5}$", re.I)
FRIENDLY = {  # Sony / Microsoft vendor:product -> what people call it
    ("054c", "05c4"): "DualShock 4", ("054c", "09cc"): "DualShock 4", ("054c", "0ba0"): "DualShock 4 (USB dongle)",
    ("054c", "0ce6"): "DualSense", ("054c", "0df2"): "DualSense Edge",
    ("045e", "02ea"): "Xbox One controller", ("045e", "0b12"): "Xbox Series controller",
    ("045e", "0b13"): "Xbox Series controller",
}


def parse_input_devices(text: str) -> List[Dict[str, Any]]:
    """Game controllers in /proc/bus/input/devices text: the entries with a joystick handler (jsN). A PS4 pad also
    makes "Motion Sensors" and "Touchpad" entries; they have no js handler and are skipped."""
    out: List[Dict[str, Any]] = []
    for block in text.split("\n\n"):
        d: Dict[str, str] = {}
        for line in block.splitlines():
            if len(line) < 3 or line[1] != ":":
                continue
            k, rest = line[0], line[3:].strip()
            if k == "I":
                for kv in rest.split():
                    if "=" in kv:
                        a, b = kv.split("=", 1)
                        d[a.lower()] = b.lower()
            elif k == "N":
                d["name"] = rest.split("=", 1)[1].strip().strip('"') if "=" in rest else rest
            elif k == "U":
                d["uniq"] = rest.split("=", 1)[1].strip() if "=" in rest else ""
            elif k == "S":
                d["sysfs"] = rest.split("=", 1)[1].strip() if "=" in rest else ""
            elif k == "H":
                d["handlers"] = rest.split("=", 1)[1].strip() if "=" in rest else ""
        handlers = d.get("handlers", "").split()
        if not any(re.fullmatch(r"js\d+", h) for h in handlers):
            continue
        bus = d.get("bus", "")
        if bus not in TRANSPORT:
            continue
        vendor, product = d.get("vendor", ""), d.get("product", "")
        uniq = (d.get("uniq") or "").lower()
        out.append({
            "key": f"{TRANSPORT[bus]}:{uniq or d.get('sysfs', '')}",
            "transport": TRANSPORT[bus],
            "name": d.get("name", "Game controller"),
            "model": FRIENDLY.get((vendor, product)),
            "vendor": vendor, "product": product,
            "mac": uniq if MAC.match(uniq) else None,
            "event": next((h for h in handlers if h.startswith("event")), None),
        })
    return out


def read_input_devices() -> List[Dict[str, Any]]:
    try:
        with open(PROC_INPUT, encoding="utf-8", errors="replace") as f:
            return parse_input_devices(f.read())
    except OSError:
        return []


def read_battery(mac: Optional[str]) -> Optional[Dict[str, Any]]:
    """PlayStation pads report their battery as /sys/class/power_supply/ps-controller-battery-<mac>."""
    if not mac:
        return None
    for path in glob.glob(f"/sys/class/power_supply/*{mac.lower()}*"):
        try:
            with open(os.path.join(path, "capacity")) as f:
                pct = int(f.read().strip())
            status = ""
            try:
                with open(os.path.join(path, "status")) as f:
                    status = f.read().strip()
            except OSError:
                pass
            return {"percent": pct, "charging": status.lower() in ("charging", "full")}
        except (OSError, ValueError):
            continue
    return None


def parse_bt_info(text: str) -> Dict[str, Any]:
    """`bluetoothctl info <mac>` -> {name, icon, paired, trusted, connected}."""
    out: Dict[str, Any] = {}
    for line in text.splitlines():
        line = line.strip()
        if ":" not in line:
            continue
        k, v = line.split(":", 1)
        k, v = k.strip().lower(), v.strip()
        if k in ("name", "alias", "icon"):
            out.setdefault(k, v)
        elif k in ("paired", "trusted", "connected"):
            out[k] = v.lower() == "yes"
    return out


def is_pad(info: Dict[str, Any]) -> bool:
    return info.get("icon") == "input-gaming" or bool(PAD_NAME.search(info.get("name") or info.get("alias") or ""))


class Bluetooth:
    """The few `bluetoothctl` calls Studio needs (BlueZ 5.5x and later). Every call has a timeout."""

    def __init__(self, exe: Optional[str] = None) -> None:
        self.exe = exe or shutil.which("bluetoothctl")

    @property
    def available(self) -> bool:
        return bool(self.exe)

    async def run(self, *args: str, timeout: float = 5.0) -> str:
        if not self.exe:
            return ""
        proc = await asyncio.create_subprocess_exec(self.exe, *args, stdin=asyncio.subprocess.DEVNULL,
                                                    stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT)
        try:
            out, _ = await asyncio.wait_for(proc.communicate(), timeout)
        except asyncio.TimeoutError:
            proc.kill()
            await proc.wait()
            return ""
        return re.sub(r"\x1b\[[0-9;]*m", "", out.decode("utf-8", "replace"))

    async def powered(self) -> Optional[bool]:
        txt = await self.run("show")
        m = re.search(r"Powered:\s*(yes|no)", txt)
        return None if not m else m.group(1) == "yes"

    async def macs(self, which: str = "Paired") -> List[str]:
        txt = await self.run("devices", which)
        if "Too many arguments" in txt or not txt.strip():   # BlueZ < 5.65 has `paired-devices` instead
            txt = await self.run("paired-devices") if which == "Paired" else await self.run("devices")
        return [m.group(1) for m in re.finditer(r"^Device\s+([0-9A-F:]{17})", txt, re.M | re.I)]

    async def info(self, mac: str) -> Dict[str, Any]:
        return parse_bt_info(await self.run("info", mac))

    async def paired_pads(self) -> List[Dict[str, Any]]:
        out = []
        for mac in await self.macs("Paired"):
            info = await self.info(mac)
            if is_pad(info):
                out.append({"mac": mac.lower(), "name": info.get("alias") or info.get("name") or mac,
                            "connected": bool(info.get("connected")), "trusted": bool(info.get("trusted"))})
        return out

    async def connect(self, mac: str) -> bool:
        txt = await self.run("connect", mac, timeout=BT_CONNECT_TIMEOUT_S)
        return "Connection successful" in txt

    async def disconnect(self, mac: str) -> None:
        await self.run("disconnect", mac)

    async def scan_pads(self, seconds: float) -> List[Dict[str, Any]]:
        """Discover for `seconds`, then the controllers BlueZ has seen that are not paired yet."""
        await self.run("--timeout", str(int(seconds)), "scan", "on", timeout=seconds + 5)
        out = []
        for mac in await self.macs("Discovered") or []:
            info = await self.info(mac)
            if is_pad(info) and not info.get("paired"):
                out.append({"mac": mac.lower(), "name": info.get("alias") or info.get("name") or mac})
        return out

    async def pair(self, mac: str) -> bool:
        txt = await self.run("pair", mac, timeout=25)
        ok = "Pairing successful" in txt or "AlreadyExists" in txt
        if ok:
            await self.run("trust", mac)
        return ok


class PadLink:
    def __init__(self, on_change: Callable[[Dict[str, Any]], None],
                 read_devices: Callable[[], List[Dict[str, Any]]] = read_input_devices,
                 bluetooth: Optional[Bluetooth] = None,
                 battery: Callable[[Optional[str]], Optional[Dict[str, Any]]] = read_battery,
                 supported: Optional[bool] = None, clock: Callable[[], float] = time.time) -> None:
        self.on_change = on_change
        self.read_devices = read_devices
        self.bt = bluetooth if bluetooth is not None else Bluetooth()
        self.battery_of = battery
        self.clock = clock
        self.supported = (sys.platform.startswith("linux") and os.path.exists(PROC_INPUT)) if supported is None \
            else supported
        self.started = clock()
        self.listen = True
        self.state = "waiting"
        self.device: Optional[Dict[str, Any]] = None       # the controller in use (or last used)
        self.since: Optional[float] = None                 # when `state` began
        self.connected_at: Optional[float] = None
        self.lost_after_s: Optional[float] = None          # how long the last connection lasted
        self.reason: Optional[str] = None                  # why it was lost / disconnected
        self.error: Optional[str] = None                   # last failed request (cleared by the next success)
        self.connections = 0                               # times connected since Studio started
        self.present: List[Dict[str, Any]] = []
        self.paired: List[Dict[str, Any]] = []
        self.bt_powered: Optional[bool] = None
        self.pairing: Optional[Dict[str, Any]] = None      # {stage, text, found}
        self.battery: Optional[Dict[str, Any]] = None
        self._ignored: set = set()                         # keys present when the user pressed Disconnect
        self._busy = False                                 # a connect / pair request is running
        self._task: Optional[asyncio.Task] = None
        self._sent: Any = None
        self._paired_t = 0.0

    # ------------------------------------------------------------------ lifecycle
    async def start(self) -> None:
        if not self.supported:
            self._emit()
            return
        self._task = asyncio.create_task(self._loop())

    async def stop(self) -> None:
        if self._task:
            self._task.cancel()
            try:
                await self._task
            except (asyncio.CancelledError, Exception):
                pass

    async def _loop(self) -> None:
        await self.refresh_paired()
        while True:
            try:
                self.tick()
                if self.bt.available and self.clock() - self._paired_t > PAIRED_REFRESH_S and not self._busy:
                    await self.refresh_paired()
            except asyncio.CancelledError:
                raise
            except Exception:  # never let a parse problem stop the watch
                log.exception("controller watch failed")
            await asyncio.sleep(POLL_S)

    # ------------------------------------------------------------------ the watch
    def _set(self, state: str, **kw: Any) -> None:
        self.state, self.since = state, self.clock()
        for k, v in kw.items():
            setattr(self, k, v)

    def tick(self) -> None:
        """Compare what the kernel has now with what we were using; called every POLL_S."""
        now = self.clock()
        self.present = self.read_devices()
        keys = {d["key"] for d in self.present}
        self._ignored &= keys                       # unplugged / switched off: next time it may connect again
        cur = next((d for d in self.present if self.device and d["key"] == self.device["key"]), None)

        if self.state == "connected":
            if cur is None:
                was = self.device or {}
                self.lost_after_s = round(now - (self.connected_at or now), 1)
                why = "USB cable unplugged" if was.get("transport") == "usb" else \
                    "Bluetooth link dropped (controller off, out of range or battery flat)"
                # a pad that moved from USB to Bluetooth (or back) is the same controller: follow it
                same = next((d for d in self.present if was.get("mac") and d.get("mac") == was.get("mac")), None)
                if same is not None:
                    self._use(same, note=f"switched to {same['transport']}")
                else:
                    self._set("lost", reason=why)
                    log.info("controller lost: %s after %.0f s", why, self.lost_after_s)
            else:
                self.device = cur
        elif self.state != "connecting" and self.listen and not self._busy:
            pick = self._pick()
            if pick is not None:
                self._use(pick)
        self.battery = self.battery_of(self.device.get("mac")) if self.state == "connected" and self.device else None
        self._emit()

    def _pick(self, transport: Optional[str] = None, mac: Optional[str] = None) -> Optional[Dict[str, Any]]:
        cands = [d for d in self.present if d["key"] not in self._ignored
                 and (transport is None or d["transport"] == transport) and (mac is None or d.get("mac") == mac)]
        if not cands:
            return None
        prev = (self.device or {}).get("mac")
        return next((d for d in cands if prev and d.get("mac") == prev), None) or \
            next((d for d in cands if d["transport"] == "usb"), None) or cands[0]

    def _use(self, dev: Dict[str, Any], note: Optional[str] = None) -> None:
        first = self.connections == 0
        self.device = dev
        self.connections += 1
        self.connected_at = self.clock()
        self._set("connected", reason=note, error=None)
        self._ignored.discard(dev["key"])
        log.info("controller connected over %s: %s%s", dev["transport"], dev.get("model") or dev["name"],
                 "" if first else " (again)")

    # ------------------------------------------------------------------ requests from the Controller page
    async def request(self, msg: Dict[str, Any]) -> None:
        """Runs as its own task (a Bluetooth connect takes seconds), so it reports its own failures."""
        try:
            await self._request(msg)
        except asyncio.CancelledError:
            raise
        except ValueError as e:
            self._fail(str(e))
        except Exception as e:
            log.exception("controller request %s failed", msg.get("action"))
            self._busy = False
            self._fail(f"Controller {msg.get('action')} failed: {e}")

    async def _request(self, msg: Dict[str, Any]) -> None:
        action = msg.get("action")
        if action == "status":
            self._emit(force=True)
        elif action == "listen":
            self.listen = bool(msg.get("on", True))
            self.tick() if self.supported else self._emit()
        elif action == "refresh":
            await self.refresh_paired()
            self._emit(force=True)
        elif action == "connect":
            await self.connect(msg.get("transport") or "usb", msg.get("mac"))
        elif action == "disconnect":
            await self.disconnect()
        elif action == "pair":
            await self.pair(msg.get("mac"))
        elif action == "pair_cancel":
            self.pairing = None
            self._emit()
        else:
            raise ValueError(f"unknown pad_link action {action!r}")

    async def refresh_paired(self) -> None:
        if not self.bt.available:
            return
        self._paired_t = self.clock()
        try:
            self.bt_powered = await self.bt.powered()
            self.paired = await self.bt.paired_pads()
        except Exception as e:  # bluetoothd not running, etc.
            log.debug("bluetooth refresh failed: %s", e)

    async def connect(self, transport: str, mac: Optional[str] = None) -> None:
        if not self.supported:
            self._fail("Controller connection needs Studio on Linux; the page reads the browser instead")
            return
        mac = mac.lower() if mac else None
        self.present = self.read_devices()
        self._ignored.clear()
        if transport == "usb":
            dev = self._pick("usb")
            if dev is None:
                self._fail("No controller on USB. Plug the cable into the laptop, then press Connect")
                return
            self._use(dev)
            self._emit()
            return
        if transport != "bluetooth":
            raise ValueError(f"unknown transport {transport!r}")
        if not self.bt.available:
            self._fail("Bluetooth tools (bluez) are not installed on this laptop")
            return
        if not mac:
            mac = next((p["mac"] for p in self.paired), None)
            if not mac:
                self._fail("No paired controller. Press Pair new, or pair it once in the system Bluetooth settings")
                return
        dev = self._pick("bluetooth", mac)
        if dev is not None:
            self._use(dev)
            self._emit()
            return
        prev = (self.state, self.since)
        self._busy = True
        name = next((p["name"] for p in self.paired if p["mac"] == mac), mac)
        self._set("connecting", reason=f"Asking {name} to connect", error=None)
        self._emit()
        try:
            if self.bt_powered is False:
                await self.bt.run("power", "on")
            await self.bt.connect(mac)
            t0 = self.clock()
            dev = None
            while self.clock() - t0 < BT_APPEAR_TIMEOUT_S:
                self.present = self.read_devices()
                dev = self._pick("bluetooth", mac)
                if dev is not None:
                    break
                await asyncio.sleep(0.25)
        finally:
            self._busy = False
        if dev is not None:
            self._use(dev)
        else:
            self.state, self.since = prev
            self._fail(f"{name} did not answer. Press its PS button to wake it (it connects by itself), "
                       "or check it is charged")
        await self.refresh_paired()
        self._emit()

    async def disconnect(self) -> None:
        dev = self.device if self.state in ("connected", "connecting") else None
        if dev is None:
            self._emit()
            return
        self.lost_after_s = round(self.clock() - (self.connected_at or self.clock()), 1)
        self._ignored.add(dev["key"])
        self._set("disconnected", reason="Disconnected from the Controller page", error=None)
        self._emit()
        if dev["transport"] == "bluetooth" and dev.get("mac") and self.bt.available:
            await self.bt.disconnect(dev["mac"])   # also saves the controller's battery
            await self.refresh_paired()
            self._emit()

    async def pair(self, mac: Optional[str] = None) -> None:
        if not self.bt.available:
            self._fail("Bluetooth tools (bluez) are not installed on this laptop")
            return
        if self._busy:
            return
        self._busy = True
        try:
            if not mac:
                self.pairing = {"stage": "scanning", "found": [],
                                "text": "Hold Share and PS together until the light bar flashes fast…"}
                self._emit()
                found = await self.bt.scan_pads(PAIR_SCAN_S)
                if self.pairing is None:          # cancelled
                    return
                if not found:
                    self.pairing = None
                    self._fail("No controller in pairing mode was found. Hold Share + PS until the light flashes "
                               "fast, then try again")
                    return
                mac = found[0]["mac"]
                self.pairing = {"stage": "pairing", "found": found, "text": f"Pairing {found[0]['name']}…"}
            else:
                self.pairing = {"stage": "pairing", "found": [], "text": f"Pairing {mac}…"}
            self._emit()
            ok = await self.bt.pair(mac)
            self.pairing = None
            if not ok:
                self._fail("Pairing failed. Put the controller in pairing mode again (Share + PS) and retry")
                return
            await self.refresh_paired()
        finally:
            self._busy = False
        await self.connect("bluetooth", mac)

    def _fail(self, text: str) -> None:
        self.error = text
        log.info("controller: %s", text)
        self._emit(force=True)

    # ------------------------------------------------------------------ the message
    def status(self) -> Dict[str, Any]:
        dev = self.device or {}
        return {
            "type": "pad_link", "supported": self.supported, "state": self.state, "listen": self.listen,
            "transport": dev.get("transport") if self.state in ("connected", "lost", "disconnected") else None,
            "name": dev.get("model") or dev.get("name"), "device_name": dev.get("name"),
            "vendor": dev.get("vendor"), "product": dev.get("product"), "mac": dev.get("mac"),
            "since": self.since, "started": self.started, "connected_at": self.connected_at,
            "lost_after_s": self.lost_after_s, "connections": self.connections,
            "reason": self.reason, "error": self.error, "battery": self.battery,
            "usb": [{"name": d.get("model") or d["name"], "mac": d.get("mac")} for d in self.present
                    if d["transport"] == "usb"],
            "bluetooth": {"available": self.bt.available, "powered": self.bt_powered, "paired": self.paired},
            "pairing": self.pairing, "busy": self._busy,
        }

    def _emit(self, force: bool = False) -> None:
        msg = self.status()
        if force or msg != self._sent:
            self._sent = msg
            self.on_change(msg)
