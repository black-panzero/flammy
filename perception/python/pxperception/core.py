"""ctypes binding to the portable C++ core (perception/core). Builds the library on first use.

    eng = Engine({"camera": {"height_m": 0.3, "pitch_down_rad": 0.5}})
    state = eng.process(gray, t_ns, fx, fy, cx, cy, gravity=(0, 0.88, 0.47), gyro=None)
    eng.json("pose"); eng.nav_command(t_ns)
"""
from __future__ import annotations

import ctypes as C
import json
import os
import shutil
import subprocess
import sys
from pathlib import Path
from typing import Any, Dict, Optional, Sequence

import numpy as np

CORE_DIR = Path(__file__).resolve().parents[2] / "core"
BUILD_DIR = Path(os.environ.get("PX_BUILD_DIR", CORE_DIR.parent / "build"))
LIB_NAME = {"darwin": "libpx_perception.dylib", "win32": "px_perception.dll"}.get(sys.platform, "libpx_perception.so")

TRACK_STATES = ["initializing", "tracking", "limited", "lost", "relocalizing"]
NAV_STATES = ["idle", "driving", "reached", "blocked", "no_path", "unsafe", "explored"]


class Frame(C.Structure):
    _fields_ = [
        ("timestamp_ns", C.c_int64), ("width", C.c_int32), ("height", C.c_int32),
        ("luma", C.POINTER(C.c_uint8)), ("luma_stride", C.c_int32),
        ("chroma_uv", C.POINTER(C.c_uint8)), ("chroma_stride", C.c_int32),
        ("fx", C.c_double), ("fy", C.c_double), ("cx", C.c_double), ("cy", C.c_double),
        ("gravity_cam", C.c_double * 3), ("has_gravity", C.c_int32),
        ("gyro_cam", C.c_double * 3), ("has_gyro", C.c_int32),
        ("camera_height_m", C.c_double),
    ]


class NavCommand(C.Structure):
    _fields_ = [("timestamp_ns", C.c_int64), ("v", C.c_double), ("w", C.c_double), ("ttl_ms", C.c_int32),
                ("active", C.c_int32), ("status", C.c_int32)]


class GridInfo(C.Structure):
    _fields_ = [("origin_x", C.c_double), ("origin_y", C.c_double), ("resolution", C.c_double),
                ("width", C.c_int32), ("height", C.c_int32), ("revision", C.c_int64)]


def _sources_newer_than(lib: Path) -> bool:
    if not lib.exists():
        return True
    t = lib.stat().st_mtime
    return any(p.stat().st_mtime > t for p in list((CORE_DIR / "src").glob("*")) + list((CORE_DIR / "include").rglob("*.h")))


def build_library(force: bool = False) -> Path:
    """Compile the core into perception/build (CMake if present, else one g++/clang++ call)."""
    lib = BUILD_DIR / LIB_NAME
    if not force and not _sources_newer_than(lib):
        return lib
    BUILD_DIR.mkdir(parents=True, exist_ok=True)
    cxx = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if cxx:
        srcs = sorted(str(p) for p in (CORE_DIR / "src").glob("*.cpp"))
        cmd = [cxx, "-std=c++17", "-O2", "-fPIC", "-shared", f"-I{CORE_DIR / 'include'}", *srcs, "-o", str(lib)]
        if sys.platform == "darwin":
            cmd.insert(1, "-dynamiclib")
        subprocess.run(cmd, check=True)
    elif shutil.which("cmake"):
        subprocess.run(["cmake", "-S", str(CORE_DIR), "-B", str(BUILD_DIR), "-DCMAKE_BUILD_TYPE=Release"], check=True)
        subprocess.run(["cmake", "--build", str(BUILD_DIR), "--target", "px_perception", "-j"], check=True)
    else:
        raise RuntimeError("no C++ compiler found: install g++ (apt install g++) or set CXX")
    return lib


_lib: Optional[C.CDLL] = None


def lib() -> C.CDLL:
    global _lib
    if _lib is None:
        path = Path(os.environ["PX_LIB"]) if os.environ.get("PX_LIB") else build_library()
        L = C.CDLL(str(path))
        L.px_engine_create.restype = C.c_void_p
        L.px_engine_create.argtypes = [C.c_char_p]
        L.px_engine_destroy.argtypes = [C.c_void_p]
        L.px_engine_process_frame.argtypes = [C.c_void_p, C.POINTER(Frame)]
        L.px_engine_set_floor_mask.argtypes = [C.c_void_p, C.POINTER(C.c_uint8), C.c_int32, C.c_int32, C.c_int32]
        L.px_engine_set_depth.argtypes = [C.c_void_p, C.POINTER(C.c_float), C.c_int32, C.c_int32, C.c_int32,
                                          C.c_double, C.c_double, C.c_double, C.c_double, C.c_char_p]
        L.px_engine_ingest_external_pose.argtypes = [C.c_void_p, C.c_int64, C.POINTER(C.c_double), C.c_int, C.c_char_p]
        L.px_engine_set_goal.argtypes = [C.c_void_p, C.c_char_p]
        L.px_engine_add_place.argtypes = [C.c_void_p, C.c_char_p]
        L.px_engine_nav_command.argtypes = [C.c_void_p, C.c_int64, C.POINTER(NavCommand)]
        L.px_engine_get_json.restype = C.c_char_p
        L.px_engine_get_json.argtypes = [C.c_void_p, C.c_char_p]
        L.px_engine_get_grid.argtypes = [C.c_void_p, C.POINTER(C.c_uint8), C.c_int32, C.POINTER(GridInfo)]
        L.px_engine_save.argtypes = [C.c_void_p, C.c_char_p]
        L.px_engine_load.argtypes = [C.c_void_p, C.c_char_p]
        L.px_engine_reset.argtypes = [C.c_void_p]
        _lib = L
    return _lib


class Engine:
    """One perception engine. Not thread-safe: use from one thread."""

    def __init__(self, config: Optional[Dict[str, Any]] = None):
        if isinstance(config, str):
            self.config, raw = {}, config.encode()
        else:
            self.config = dict(config or {})
            raw = json.dumps(self.config).encode()
        self._h = lib().px_engine_create(raw)
        if not self._h:
            raise ValueError("px_engine_create rejected the config")

    def close(self) -> None:
        if self._h:
            lib().px_engine_destroy(self._h)
            self._h = None

    def __del__(self) -> None:  # pragma: no cover
        try:
            self.close()
        except Exception:
            pass

    def process(self, gray: np.ndarray, t_ns: int, fx: float, fy: float, cx: float, cy: float,
                gravity: Optional[Sequence[float]] = None, gyro: Optional[Sequence[float]] = None,
                camera_height: float = 0.0, chroma_uv: Optional[np.ndarray] = None) -> int:
        g = np.ascontiguousarray(gray, dtype=np.uint8)
        f = Frame()
        f.timestamp_ns = int(t_ns)
        f.height, f.width = g.shape[:2]
        f.luma = g.ctypes.data_as(C.POINTER(C.c_uint8))
        f.luma_stride = g.strides[0]
        uv = None
        if chroma_uv is not None:
            uv = np.ascontiguousarray(chroma_uv, dtype=np.uint8)
            f.chroma_uv = uv.ctypes.data_as(C.POINTER(C.c_uint8))
            f.chroma_stride = uv.strides[0]
        f.fx, f.fy, f.cx, f.cy = fx, fy, cx, cy
        if gravity is not None:
            f.gravity_cam[:] = list(gravity)
            f.has_gravity = 1
        if gyro is not None:
            f.gyro_cam[:] = list(gyro)
            f.has_gyro = 1
        f.camera_height_m = camera_height
        return lib().px_engine_process_frame(self._h, C.byref(f))

    def set_depth(self, depth: np.ndarray, fx: float, fy: float, cx: float, cy: float, source: str = "depth") -> int:
        d = np.ascontiguousarray(depth, dtype=np.float32)
        return lib().px_engine_set_depth(self._h, d.ctypes.data_as(C.POINTER(C.c_float)), d.shape[1], d.shape[0],
                                         d.shape[1], fx, fy, cx, cy, source.encode())

    def set_floor_mask(self, mask: np.ndarray) -> int:
        m = np.ascontiguousarray(mask, dtype=np.uint8)
        return lib().px_engine_set_floor_mask(self._h, m.ctypes.data_as(C.POINTER(C.c_uint8)), m.shape[1], m.shape[0], m.shape[1])

    def external_pose(self, t_ns: int, T_world_cam: np.ndarray, tracking: int = 1, source: str = "external") -> int:
        T = np.ascontiguousarray(T_world_cam, dtype=np.float64).reshape(16)
        return lib().px_engine_ingest_external_pose(self._h, int(t_ns), T.ctypes.data_as(C.POINTER(C.c_double)),
                                                    tracking, source.encode())

    def set_goal(self, goal: Dict[str, Any]) -> int:
        return lib().px_engine_set_goal(self._h, json.dumps(goal).encode())

    def add_place(self, name: str) -> int:
        return lib().px_engine_add_place(self._h, name.encode())

    def nav_command(self, now_ns: int) -> Dict[str, Any]:
        c = NavCommand()
        lib().px_engine_nav_command(self._h, int(now_ns), C.byref(c))
        return {"v": c.v, "w": c.w, "ttl_ms": c.ttl_ms, "active": bool(c.active), "status": NAV_STATES[c.status]}

    def json(self, what: str) -> Dict[str, Any]:
        return json.loads(lib().px_engine_get_json(self._h, what.encode()).decode())

    def grid(self) -> tuple[np.ndarray, Dict[str, Any]]:
        """Occupancy window: uint8 (0 unknown, 1 free, 2 occupied, 3 dynamic), row 0 = lowest y."""
        info = GridInfo()
        lib().px_engine_get_grid(self._h, None, 0, C.byref(info))
        out = np.zeros((max(0, info.height), max(0, info.width)), dtype=np.uint8)
        if out.size:
            lib().px_engine_get_grid(self._h, out.ctypes.data_as(C.POINTER(C.c_uint8)), out.size, C.byref(info))
        return out, {"origin": [info.origin_x, info.origin_y], "resolution": info.resolution, "revision": info.revision}

    def save(self, directory: str | Path) -> int:
        return lib().px_engine_save(self._h, str(directory).encode())

    def load(self, directory: str | Path) -> int:
        return lib().px_engine_load(self._h, str(directory).encode())

    def reset(self) -> int:
        return lib().px_engine_reset(self._h)
