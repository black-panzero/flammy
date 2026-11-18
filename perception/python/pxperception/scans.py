"""Room-scan jobs for the service: live capture (frames from the running camera) or an uploaded
video, processed in a background thread so the robot's perception loop never waits on it."""
from __future__ import annotations

import json
import re
import threading
import time
import uuid
from pathlib import Path
from typing import Any, Callable, Dict, List, Optional

import cv2

SCAN_DIR = Path(__file__).resolve().parents[2] / "data" / "scans"


def _safe_id(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9_.-]", "_", s)[:64]


class ScanManager:
    def __init__(self, publish: Callable[[Dict[str, Any]], None], root: Path = SCAN_DIR):
        self.publish = publish
        self.root = root
        self.root.mkdir(parents=True, exist_ok=True)
        self.lock = threading.Lock()
        self.live: Optional[Dict[str, Any]] = None   # {"id", "writer", "frames", "params"}
        self.busy = False

    def new_id(self, prefix: str) -> str:
        return f"{time.strftime('%Y%m%d-%H%M%S')}-{prefix}-{uuid.uuid4().hex[:4]}"

    # ---- listing ----------------------------------------------------------------------------
    def list(self) -> List[Dict[str, Any]]:
        out = []
        for d in sorted(self.root.iterdir(), reverse=True):
            if not d.is_dir():
                continue
            meta = {}
            if (d / "job.json").exists():
                try:
                    meta = json.loads((d / "job.json").read_text())
                except ValueError:
                    pass
            summary = {}
            if (d / "scan.json").exists():
                try:
                    s = json.loads((d / "scan.json").read_text())
                    summary = {k: s.get(k) for k in ("error", "frame", "A_multiview", "B_monocular_depth", "C_temporal_fusion")}
                except ValueError:
                    pass
            out.append({"id": d.name, "status": meta.get("status", "done" if summary else "unknown"), **meta, "summary": summary,
                        "files": sorted(p.name for p in d.iterdir() if p.is_file() and p.suffix in (".bin", ".ply", ".png", ".json"))})
        return out

    def _write_job(self, sid: str, **kw: Any) -> None:
        p = self.root / sid / "job.json"
        meta = json.loads(p.read_text()) if p.exists() else {}
        meta.update(kw)
        p.write_text(json.dumps(meta, indent=2))

    # ---- live capture -----------------------------------------------------------------------
    def start_live(self, params: Dict[str, Any]) -> str:
        with self.lock:
            if self.live:
                return self.live["id"]
            sid = self.new_id("live")
            (self.root / sid).mkdir(parents=True)
            self.live = {"id": sid, "writer": None, "frames": 0, "params": params, "hfov": None, "t0": time.monotonic()}
            self._write_job(sid, status="recording", source="live camera", params=params, created=time.time())
        self.publish({"type": "scan_progress", "id": sid, "stage": "recording", "fraction": 0.0})
        return sid

    def live_frame(self, bgr, hfov: Optional[float], gravity=None) -> None:
        """Called by the engine worker for every camera frame while a live scan records."""
        lv = self.live
        if not lv or bgr is None:
            return
        if lv["writer"] is None:
            h, w = bgr.shape[:2]
            lv["writer"] = cv2.VideoWriter(str(self.root / lv["id"] / "input.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 15, (w, h))
            lv["hfov"] = hfov
            lv["imu"] = open(self.root / lv["id"] / "imu.jsonl", "w")
        lv["writer"].write(bgr)
        # IMU per video frame (gravity in the camera optical frame): the scan's "up" comes from it
        lv["imu"].write(json.dumps({"i": lv["frames"], "gravity": list(gravity) if gravity is not None else None}) + "\n")
        lv["frames"] += 1
        if lv["frames"] % 15 == 0:
            self.publish({"type": "scan_progress", "id": lv["id"], "stage": "recording", "fraction": 0.0,
                          "frames": lv["frames"], "seconds": round(time.monotonic() - lv["t0"], 1)})

    def stop_live(self) -> Optional[str]:
        with self.lock:
            lv, self.live = self.live, None
        if not lv:
            return None
        if lv["writer"] is not None:
            lv["writer"].release()
            lv["imu"].close()
        params = dict(lv["params"])
        if lv["hfov"] and not params.get("hfov_deg"):
            params["hfov_deg"] = lv["hfov"]
        if lv["frames"] < 30:
            self._write_job(lv["id"], status="failed", error="too short: turn a full circle, about 20-40 s")
            self.publish({"type": "scan_done", "id": lv["id"], "error": "too short"})
            return lv["id"]
        self.process(lv["id"], str(self.root / lv["id"] / "input.mp4"), params)
        return lv["id"]

    # ---- uploads ----------------------------------------------------------------------------
    def upload_path(self, filename: str) -> tuple[str, Path]:
        sid = self.new_id("upload")
        d = self.root / sid
        d.mkdir(parents=True)
        ext = (Path(_safe_id(filename or "video.mp4")).suffix or ".mp4").lower()
        self._write_job(sid, status="uploading", source=f"upload: {_safe_id(filename or '')}", created=time.time())
        return sid, d / f"input{ext}"

    # ---- processing -------------------------------------------------------------------------
    def process(self, sid: str, video: str, params: Dict[str, Any]) -> None:
        def run() -> None:
            from .roomscan.pipeline import probe_video, run_scan, video_frames
            info = probe_video(video)
            self._write_job(sid, video=info)
            if info.get("error"):
                self._write_job(sid, status="failed", error=info["error"])
                self.publish({"type": "scan_done", "id": sid, "error": info["error"]})
                return
            self.busy = True
            self._write_job(sid, status="processing", params=params)

            def progress(stage: str, frac: float) -> None:
                self.publish({"type": "scan_progress", "id": sid, "stage": stage, "fraction": round(frac, 3)})
            try:
                summary = run_scan(video_frames(video, max_fps=float(params.get("max_fps", 30))), self.root / sid,
                                   camera_height=float(params.get("camera_height", 1.2)),
                                   hfov_deg=float(params["hfov_deg"]) if params.get("hfov_deg") else None,
                                   use_depth_model=bool(params.get("depth_model", True)), progress=progress)
                status = "failed" if summary.get("error") else "done"
                self._write_job(sid, status=status, error=summary.get("error"), finished=time.time())
                self.publish({"type": "scan_done", "id": sid, "error": summary.get("error")})
            except Exception as e:  # report, never crash the service
                self._write_job(sid, status="failed", error=str(e))
                self.publish({"type": "scan_done", "id": sid, "error": str(e)})
            finally:
                self.busy = False
        threading.Thread(target=run, daemon=True, name=f"scan-{sid}").start()
