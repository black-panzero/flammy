"""Sensor providers. Every provider yields the same SensorFrame, whatever the hardware:
a PC / USB / Pi camera (OpenCV), a recorded session (replay) or the MuJoCo room (sim.py).

Truth never travels in a SensorFrame. Providers that know the truth (the simulator) hand it to a
separate `truth_sink` callback that only the evaluator / recorder sees.
"""
from __future__ import annotations

import json
import math
import struct
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional

import numpy as np

PROC_W, PROC_H = 320, 240  # processing resolution: what the core is tuned for on a phone CPU


@dataclass
class SensorFrame:
    t_ns: int
    gray: np.ndarray                    # PROC_H x PROC_W uint8
    fx: float
    fy: float
    cx: float
    cy: float
    gravity: Optional[List[float]] = None   # unit "down" in the camera optical frame
    gyro: Optional[List[float]] = None      # rad/s, camera optical frame
    camera_height: float = 0.0              # 0 = use the configured height
    uv: Optional[np.ndarray] = None         # optional NV12-style interleaved CbCr, half resolution
    depth: Optional[np.ndarray] = None      # optional metric depth (same intrinsics)
    jpeg: Optional[bytes] = None            # small preview for viewers
    bgr: Optional[np.ndarray] = None        # full-resolution colour frame (room scans record it)
    sensor_id: str = "camera"
    meta: Dict[str, Any] = field(default_factory=dict)


def bgr_to_inputs(bgr: np.ndarray, want_uv: bool = True):
    import cv2
    small = cv2.resize(bgr, (PROC_W, PROC_H), interpolation=cv2.INTER_AREA)
    ycc = cv2.cvtColor(small, cv2.COLOR_BGR2YCrCb)
    gray = np.ascontiguousarray(ycc[:, :, 0])
    uv = None
    if want_uv:
        half = cv2.resize(ycc, (PROC_W // 2, PROC_H // 2), interpolation=cv2.INTER_AREA)
        uv = np.ascontiguousarray(np.stack([half[:, :, 2], half[:, :, 1]], axis=-1).reshape(PROC_H // 2, PROC_W))  # Cb, Cr
    return small, gray, uv


def load_calibration(path: Optional[str]) -> Optional[Dict[str, Any]]:
    if not path:
        return None
    import yaml
    with open(path) as f:
        return yaml.safe_load(f)


class CameraSource:
    """A camera OpenCV can open: the PC's webcam, a USB camera, a Pi camera through V4L2, or a video file.

    Intrinsics come from a calibration file (pxperception calibrate) or, failing that, from the
    horizontal field of view (--hfov-deg), which is only an approximation.
    No IMU: gravity comes from the configured mount pitch unless the camera is fixed to a rig
    with a known pitch. Hold it steady at a known height and angle (see docs/PC_CAMERA_TEST.md)."""

    def __init__(self, device: str | int = 0, width: int = 640, height: int = 480, hfov_deg: float = 60.0,
                 calibration: Optional[str] = None, fps: float = 30.0):
        import cv2
        self.cv2 = cv2
        dev = int(device) if isinstance(device, str) and device.isdigit() else device
        self.cap = cv2.VideoCapture(dev)
        if not self.cap.isOpened():
            raise RuntimeError(f"cannot open camera {device!r}")
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        self.cap.set(cv2.CAP_PROP_FPS, fps)
        self.is_file = isinstance(dev, str)
        self.calib = load_calibration(calibration)
        self.maps = None
        self.hfov = math.radians(hfov_deg)
        self.sensor_id = f"opencv:{device}"

    def _intrinsics(self, w: int, h: int):
        s = PROC_W / w
        if self.calib:
            cw, ch = self.calib["width"], self.calib["height"]
            k = PROC_W / cw
            if self.maps is None and self.calib.get("dist"):
                K = np.array([[self.calib["fx"], 0, self.calib["cx"]], [0, self.calib["fy"], self.calib["cy"]], [0, 0, 1]])
                D = np.array(self.calib["dist"], dtype=np.float64)
                self.maps = self.cv2.initUndistortRectifyMap(K, D, None, K, (cw, ch), self.cv2.CV_16SC2)
            return self.calib["fx"] * k, self.calib["fy"] * k, self.calib["cx"] * k, self.calib["cy"] * k
        f = (w / 2) / math.tan(self.hfov / 2) * s
        return f, f, PROC_W / 2, PROC_H / 2

    def frames(self) -> Iterator[SensorFrame]:
        cv2 = self.cv2
        while True:
            ok, bgr = self.cap.read()
            if not ok:
                if self.is_file:
                    return
                time.sleep(0.01)
                continue
            t = time.monotonic_ns()
            h, w = bgr.shape[:2]
            fx, fy, cx, cy = self._intrinsics(w, h)
            if self.maps is not None:
                bgr = cv2.remap(bgr, self.maps[0], self.maps[1], cv2.INTER_LINEAR)
            small, gray, uv = bgr_to_inputs(bgr)
            ok, jp = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            yield SensorFrame(t, gray, fx, fy, cx, cy, uv=uv, jpeg=jp.tobytes() if ok else None, bgr=bgr,
                              sensor_id=self.sensor_id, meta={"hfov_deg": math.degrees(2 * math.atan(cx / fx))})

    def close(self) -> None:
        self.cap.release()


# ---- sessions: one recording format for physical and simulated runs ---------------------------
#
#   <session>/manifest.json        what was recorded, sensors, calibration, git commit, mode
#   <session>/camera.pxr           frames: [u32 header_len][header json][u32 n][zlib gray][u32 n][zlib uv]
#   <session>/truth/pose.jsonl     simulator / reference pose: evaluator only, never fed to the engine
#   <session>/results/...          written by experiments (metrics.json, report.md, world/)

class SessionWriter:
    def __init__(self, directory: str | Path, manifest: Dict[str, Any]):
        self.dir = Path(directory)
        (self.dir / "truth").mkdir(parents=True, exist_ok=True)
        self.manifest = dict(manifest)
        self.manifest.setdefault("schema_version", 1)
        self.manifest.setdefault("created_unix", time.time())
        self.cam = open(self.dir / "camera.pxr", "wb")
        self.truth = open(self.dir / "truth" / "pose.jsonl", "w")
        self.n = 0

    def write(self, f: SensorFrame) -> None:
        hdr = {"t_ns": f.t_ns, "fx": f.fx, "fy": f.fy, "cx": f.cx, "cy": f.cy, "gravity": f.gravity, "gyro": f.gyro,
               "camera_height": f.camera_height, "w": int(f.gray.shape[1]), "h": int(f.gray.shape[0]),
               "sensor_id": f.sensor_id, "has_uv": f.uv is not None}
        hb = json.dumps(hdr).encode()
        g = zlib.compress(f.gray.tobytes(), 3)
        u = zlib.compress(f.uv.tobytes(), 3) if f.uv is not None else b""
        self.cam.write(struct.pack("<I", len(hb)) + hb + struct.pack("<I", len(g)) + g + struct.pack("<I", len(u)) + u)
        self.n += 1

    def write_truth(self, t_ns: int, x: float, y: float, yaw: float, **extra: Any) -> None:
        self.truth.write(json.dumps({"t_ns": t_ns, "x": x, "y": y, "yaw": yaw, **extra}) + "\n")

    def close(self) -> None:
        self.cam.close()
        self.truth.close()
        self.manifest["frames"] = self.n
        (self.dir / "manifest.json").write_text(json.dumps(self.manifest, indent=2))


class ReplaySource:
    """Replays camera.pxr exactly. Truth stays in truth/pose.jsonl, which this class never opens."""

    def __init__(self, directory: str | Path):
        self.dir = Path(directory)
        self.manifest = json.loads((self.dir / "manifest.json").read_text()) if (self.dir / "manifest.json").exists() else {}

    def frames(self) -> Iterator[SensorFrame]:
        with open(self.dir / "camera.pxr", "rb") as fh:
            while True:
                b = fh.read(4)
                if len(b) < 4:
                    return
                hdr = json.loads(fh.read(struct.unpack("<I", b)[0]))
                n = struct.unpack("<I", fh.read(4))[0]
                gray = np.frombuffer(zlib.decompress(fh.read(n)), np.uint8).reshape(hdr["h"], hdr["w"])
                n = struct.unpack("<I", fh.read(4))[0]
                uv = np.frombuffer(zlib.decompress(fh.read(n)), np.uint8).reshape(hdr["h"] // 2, hdr["w"]) if n else None
                yield SensorFrame(hdr["t_ns"], gray, hdr["fx"], hdr["fy"], hdr["cx"], hdr["cy"], gravity=hdr.get("gravity"),
                                  gyro=hdr.get("gyro"), camera_height=hdr.get("camera_height", 0.0), uv=uv,
                                  sensor_id=hdr.get("sensor_id", "replay"))


def gravity_from_pitch(pitch_down: float) -> List[float]:
    return [0.0, math.cos(pitch_down), math.sin(pitch_down)]
