"""Phone sensor head: a phone (Android or iPhone, any browser) streams its rear camera AND its
IMU (gravity from the accelerometer, rotation rate from the gyroscope) to this service, which
runs SLAM, the world model and room scans on them. This is how a PC without an MPU gets real
camera + IMU data; the native apps (adapters/android, adapters/ios) do the same on the phone.

Wire format (binary WebSocket message from /sensor.html):
    u32 header_len | header JSON | JPEG bytes
    header: {seq, w, h, hfov_deg, angle (screen orientation), down: [x,y,z] device frame (unit),
             gyro: [x,y,z] rad/s device frame (mean since the previous frame), imu_samples}

Device frame (W3C DeviceMotion): x right, y up (top of the phone), z out of the screen.
Camera optical frame of the streamed image: x right, y down, z out of the back of the phone.
"""
from __future__ import annotations

import json
import math
import queue
import struct
import time
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

import cv2
import numpy as np

from .sources import PROC_W, SensorFrame, bgr_to_inputs


def device_to_camera(v: List[float], angle_deg: float) -> List[float]:
    """Device vector -> rear-camera optical frame of an image shown upright at screen angle."""
    x0, y0, z0 = v[0], -v[1], -v[2]
    a = math.radians(angle_deg)
    return [math.cos(a) * x0 + math.sin(a) * y0, -math.sin(a) * x0 + math.cos(a) * y0, z0]


class PhoneSource:
    sensor_id = "phone"

    def __init__(self) -> None:
        self.q: "queue.Queue[bytes]" = queue.Queue(maxsize=4)
        self.connected = 0
        self.frames_in = 0
        self.dropped = 0
        self.sign = 0          # +1 / -1 once the gravity sign convention of this browser is known
        self.last_info: Dict[str, Any] = {}

    def push(self, data: bytes) -> None:
        """Called from the web server for every binary message. Never blocks: drops the oldest."""
        self.frames_in += 1
        try:
            self.q.put_nowait(data)
        except queue.Full:
            try:
                self.q.get_nowait()
                self.dropped += 1
            except queue.Empty:
                pass
            self.q.put_nowait(data)

    def frames(self) -> Iterator[SensorFrame]:
        while True:
            data = self.q.get()
            if data is None:
                return
            try:
                n = struct.unpack("<I", data[:4])[0]
                hdr = json.loads(data[4:4 + n])
                bgr = cv2.imdecode(np.frombuffer(data[4 + n:], np.uint8), cv2.IMREAD_COLOR)
            except Exception:
                continue
            if bgr is None:
                continue
            h, w = bgr.shape[:2]
            hfov = float(hdr.get("hfov_deg") or 0) or (63.0 if w >= h else 49.0)
            f_full = (w / 2) / math.tan(math.radians(hfov) / 2)
            s = PROC_W / w
            small, gray, uv = bgr_to_inputs(bgr)
            angle = float(hdr.get("angle", 0))
            grav = gyro = None
            if hdr.get("down"):
                g = device_to_camera(hdr["down"], angle)
                if self.sign == 0 and abs(g[1]) > 0.3:
                    # Browsers disagree on the sign of accelerationIncludingGravity; a phone held upright
                    # filming the room has gravity pointing DOWN the image (+y). Decide once.
                    self.sign = 1 if g[1] > 0 else -1
                if self.sign:
                    grav = [c * self.sign for c in g]
            if hdr.get("gyro"):
                gyro = device_to_camera(hdr["gyro"], angle)
            ok, jp = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            self.last_info = {"w": w, "h": h, "hfov_deg": hfov, "angle": angle, "imu": grav is not None,
                              "gravity_cam": grav, "sign": self.sign}
            yield SensorFrame(time.monotonic_ns(), gray, f_full * s, f_full * s, PROC_W / 2, gray.shape[0] / 2,
                              gravity=grav, gyro=gyro, uv=uv, jpeg=jp.tobytes() if ok else None, bgr=bgr,
                              sensor_id="phone", meta={"hfov_deg": hfov})


def tls_files(data_dir: Path) -> Optional[Dict[str, Path]]:
    """Server certificate signed by Studio's CA (data/shared/tls), so a phone that already trusts
    Studio trusts this too. Falls back to a fresh CA in perception/data/tls."""
    import importlib.util
    import shutil
    import socket

    repo = Path(__file__).resolve().parents[3]
    tls_py = repo / "studio" / "perceptx_studio" / "tls.py"
    if not tls_py.exists():
        return None
    spec = importlib.util.spec_from_file_location("px_studio_tls", tls_py)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)  # type: ignore[union-attr]
    folder = data_dir / "tls"
    folder.mkdir(parents=True, exist_ok=True)
    studio_ca = repo / "studio" / "data" / "shared" / "tls"
    for name in ("ca.key", "ca.crt"):
        if (studio_ca / name).exists() and not (folder / name).exists():
            shutil.copy2(studio_ca / name, folder / name)
            if name == "ca.key":
                (folder / name).chmod(0o600)
    addrs = []
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))   # no packet is sent: picks the LAN interface
        addrs.append(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    # every other IPv4 address of this PC too (e.g. Tailscale 100.x), so the phone can use any route
    try:
        import subprocess
        out = subprocess.run(["hostname", "-I"], capture_output=True, text=True, timeout=2).stdout.split()
        addrs += [a for a in out if a.count(".") == 3 and not a.startswith(("127.", "169.254.")) and a not in addrs]
    except Exception:
        pass
    files = mod.ensure(folder, addrs)
    return {"cert": files["cert"], "key": files["key"], "ca": files["ca"], "addresses": files.get("addresses", addrs),
            "context": mod.server_context(files["cert"], files["key"])}
