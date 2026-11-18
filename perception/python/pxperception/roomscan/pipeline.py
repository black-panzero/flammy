"""Room scan: one 360° video (live camera or uploaded file) -> camera trajectory and three 3D
reconstructions of the room, side by side:

  A  multi-view geometry   sparse points triangulated from feature tracks, bundle adjusted
  B  monocular depth       Depth Anything V2 per keyframe, scaled to metres with A's points
  C  temporal fusion       B's depth maps fused over time in a TSDF volume, inconsistent
                           observations rejected; surface + 2D occupancy for the robot

Writes <out>/: scan.json (summary + trajectory), points_{A,B,C}.ply (open in MeshLab /
CloudCompare), points_{A,B,C}.bin (viewer), floorplan.png, occupancy.json, keyframes/*.jpg.
"""
from __future__ import annotations

import json
import math
import struct
import time
from pathlib import Path
from typing import Callable, Dict, Iterable, Optional, Tuple

import cv2
import numpy as np

from .track import RoomScanTracker, gravity_floor_scale

WORK_WIDTH = 640


def write_ply(path: Path, pts: np.ndarray, rgb: np.ndarray) -> None:
    pts = np.asarray(pts, np.float32)
    rgb = np.asarray(rgb, np.uint8)
    hdr = ("ply\nformat binary_little_endian 1.0\n"
           f"element vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\n"
           "property uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n").encode()
    rec = np.empty(len(pts), dtype=[("p", "<f4", 3), ("c", "u1", 3)])
    rec["p"], rec["c"] = pts, rgb
    path.write_bytes(hdr + rec.tobytes())


def write_bin(path: Path, pts: np.ndarray, rgb: np.ndarray) -> None:
    """Viewer format: u32 count, f32 xyz * n, u8 rgb * n."""
    pts = np.asarray(pts, np.float32)
    path.write_bytes(struct.pack("<I", len(pts)) + pts.tobytes() + np.asarray(rgb, np.uint8).tobytes())


def voxel_down(pts: np.ndarray, rgb: np.ndarray, voxel: float) -> Tuple[np.ndarray, np.ndarray]:
    if not len(pts):
        return pts, rgb
    keys = np.floor(pts / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return pts[idx], rgb[idx]


def probe_video(path: str) -> Dict[str, object]:
    """Open a video (mp4, iPhone .mov, m4v, webm...) and decode its first frame. iPhone .mov files
    are usually HEVC (H.265) with a rotation flag; OpenCV's FFmpeg decodes HEVC and applies the
    rotation. Returns size / fps / codec, or an error a person can act on."""
    cap = cv2.VideoCapture(path, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        cap = cv2.VideoCapture(path)
    info: Dict[str, object] = {"file": Path(path).name}
    if not cap.isOpened():
        info["error"] = "could not open the video file (is it complete? try re-exporting it)"
        return info
    cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 1)
    fourcc = int(cap.get(cv2.CAP_PROP_FOURCC) or 0)
    codec = fourcc.to_bytes(4, "little").decode("ascii", "replace").strip("\x00") if fourcc else "?"
    ok, frame = cap.read()
    info.update({"codec": codec, "fps": round(cap.get(cv2.CAP_PROP_FPS) or 0, 2),
                 "frames": int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 0)})
    cap.release()
    if not ok or frame is None:
        info["error"] = (f"could not decode the video (codec {codec}). On iPhone: Settings > Camera > Formats > "
                         "Most Compatible records H.264, or share the video as 'Most Compatible'.")
        return info
    info.update({"width": int(frame.shape[1]), "height": int(frame.shape[0])})
    return info


def video_frames(path: str, max_fps: float = 15.0) -> Iterable[Tuple[np.ndarray, Optional[np.ndarray]]]:
    cap = cv2.VideoCapture(path, cv2.CAP_FFMPEG)
    if not cap.isOpened():
        cap = cv2.VideoCapture(path)
    if not cap.isOpened():
        raise RuntimeError(f"cannot open video {path}")
    cap.set(cv2.CAP_PROP_ORIENTATION_AUTO, 1)   # iPhone portrait videos carry a rotation flag
    # IMU recorded with a live scan (imu.jsonl next to the video): gravity per frame
    imu: Dict[int, np.ndarray] = {}
    side = Path(path).parent / "imu.jsonl"
    if side.exists():
        for line in side.read_text().splitlines():
            try:
                rec = json.loads(line)
            except ValueError:
                continue
            if rec.get("gravity"):
                imu[int(rec["i"])] = np.asarray(rec["gravity"], float)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    step = max(1, int(round(fps / max_fps)))
    i = 0
    while True:
        ok, f = cap.read()
        if not ok:
            break
        if i % step == 0:
            yield f, imu.get(i)
        i += 1
    cap.release()


def intrinsics_for(w: int, h: int, hfov_deg: float) -> np.ndarray:
    """Pinhole intrinsics from the field of view across the LONG side of the picture, so a phone
    video gets the same focal length whether it was filmed portrait or landscape."""
    f = (max(w, h) / 2) / math.tan(math.radians(hfov_deg) / 2)
    return np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], np.float64)


def run_scan(frames: Iterable[Tuple[np.ndarray, Optional[np.ndarray]]], out_dir: str | Path, *,
             camera_height: float = 1.2, hfov_deg: float = 66.0, K: Optional[np.ndarray] = None,
             depth_keyframes: int = 36, use_depth_model: bool = True,
             progress: Optional[Callable[[str, float], None]] = None) -> Dict[str, object]:
    out = Path(out_dir)
    (out / "keyframes").mkdir(parents=True, exist_ok=True)
    say = progress or (lambda s, f: None)
    t0 = time.monotonic()
    tracker = None
    n = 0
    for bgr, grav in frames:
        h, w = bgr.shape[:2]
        if w > WORK_WIDTH:
            bgr = cv2.resize(bgr, (WORK_WIDTH, int(round(h * WORK_WIDTH / w))), interpolation=cv2.INTER_AREA)
        if tracker is None:
            hh, ww = bgr.shape[:2]
            Kw = K if K is not None else intrinsics_for(ww, hh, hfov_deg)
            tracker = RoomScanTracker(Kw, progress=say)
        tracker.add_frame(bgr, grav)
        n += 1
        if n % 30 == 0:
            say("reading frames", 0.0)
    if tracker is None:
        raise RuntimeError("no frames")
    tr = tracker.finish()
    summary: Dict[str, object] = {"type": "room_scan", "schema_version": 1, "frames": n, "tracking": tr.stats,
                                  "intrinsics": {"fx": tr.K[0, 0], "fy": tr.K[1, 1], "cx": tr.K[0, 2], "cy": tr.K[1, 2],
                                                 "hfov_deg_assumed": None if K is not None else hfov_deg}}
    if "error" in tr.stats or len(tr.keyframes) < 5:
        summary["error"] = tr.stats.get("error", "too few keyframes registered")
        (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
        return summary
    summary["frame"] = gravity_floor_scale(tr, camera_height)
    summary["timing_s"] = {"tracking": round(time.monotonic() - t0, 2)}
    kfs = tr.keyframes
    summary["trajectory"] = [{"frame": k.index, "position": k.center().round(4).tolist(),
                              "forward": (k.R.T @ np.array([0, 0, 1.0])).round(4).tolist()} for k in kfs]

    # ---- A: multi-view geometry ----------------------------------------------------------
    ids = list(tr.points.keys())
    PA = np.array([tr.points[i] for i in ids]) if ids else np.zeros((0, 3))
    CA = np.array([tr.colors.get(i, np.array([200, 200, 200], np.uint8)) for i in ids], np.uint8) if ids else np.zeros((0, 3), np.uint8)
    if len(PA):  # drop far outliers (bad triangulations of distant points)
        r = np.linalg.norm(PA[:, :2], axis=1)
        keep = r < np.percentile(r, 99) * 1.2
        PA, CA = PA[keep], CA[keep]
    write_ply(out / "points_A.ply", PA, CA)
    write_bin(out / "points_A.bin", PA, CA)
    summary["A_multiview"] = {"points": int(len(PA)), "method": "KLT tracks, essential-matrix init, PnP, "
                              "triangulation, loop-merged tracks, alternating bundle adjustment"}
    for i, k in enumerate(kfs[:: max(1, len(kfs) // 24)]):
        cv2.imwrite(str(out / "keyframes" / f"{k.index:05d}.jpg"), cv2.resize(k.image, (320, int(320 * k.image.shape[0] / k.image.shape[1]))),
                    [cv2.IMWRITE_JPEG_QUALITY, 70])

    # ---- B: monocular depth ----------------------------------------------------------------
    depths = []
    if use_depth_model:
        try:
            from .depth import DepthModel, backproject, fit_metric, metric_depth
            model = DepthModel()
        except Exception as e:  # model missing or not loadable: A still stands
            summary["B_monocular_depth"] = {"error": str(e)}
            model = None
        if model is not None:
            t1 = time.monotonic()
            sel = kfs if len(kfs) <= depth_keyframes else [kfs[int(i)] for i in np.linspace(0, len(kfs) - 1, depth_keyframes)]
            PB, CB, fits = [], [], []
            for i, k in enumerate(sel):
                say("monocular depth (B)", i / len(sel))
                tids = [t for t in k.obs if t in tr.points]
                if len(tids) < 25:
                    continue
                X = np.array([tr.points[t] for t in tids])
                z = (X @ k.R.T + k.t)[:, 2]
                uv = np.array([k.obs[t] for t in tids])
                good = z > 0.1
                disp = model.predict(k.image)
                fit = fit_metric(disp, uv[good], z[good])
                if fit is None or fit["rel_err"] > 0.35:
                    continue
                d = metric_depth(disp, fit)
                fits.append(fit["rel_err"])
                depths.append((k, d, float(np.clip(1.0 - 2.0 * fit["rel_err"], 0.15, 1.0))))
                p, c = backproject(d, tr.K, k.R, k.t, k.image, step=4)
                PB.append(p)
                CB.append(c)
            if PB:
                PBa, CBa = voxel_down(np.concatenate(PB), np.concatenate(CB), 0.02)
                write_ply(out / "points_B.ply", PBa, CBa)
                write_bin(out / "points_B.bin", PBa, CBa)
                summary["B_monocular_depth"] = {"model": model.name, "keyframes": len(depths), "points": int(len(PBa)),
                                                "scale_fit_median_rel_err": round(float(np.median(fits)), 4),
                                                "seconds": round(time.monotonic() - t1, 1)}
            else:
                summary["B_monocular_depth"] = {"error": "no keyframe gave a trustworthy scale fit"}

    # ---- C: temporal depth fusion ---------------------------------------------------------
    if depths and len(PA) > 30:
        from .fusion import TSDF
        t2 = time.monotonic()
        lo = np.percentile(PA, 1, axis=0) - 0.3
        hi = np.percentile(PA, 99, axis=0) + 0.3
        lo[2], hi[2] = min(lo[2], -0.15), max(hi[2], 0.5)
        span = np.minimum(hi - lo, 14.0)
        hi = lo + span
        vol = TSDF(lo, hi, voxel=0.04)
        for i, (k, d, conf) in enumerate(depths):
            say("temporal fusion (C)", i / len(depths))
            small = cv2.resize(d, (d.shape[1] // 2, d.shape[0] // 2), interpolation=cv2.INTER_NEAREST)
            Ks = tr.K.copy()
            Ks[:2] /= 2
            vol.integrate(small, Ks, k.R, k.t, cv2.resize(k.image, (small.shape[1], small.shape[0])), conf)
        PC, CC = vol.surface(min_weight=1.0)
        write_ply(out / "points_C.ply", PC, CC)
        write_bin(out / "points_C.bin", PC, CC)
        occ = vol.occupancy_2d()
        g = occ["grid_xy"].T[::-1]  # rows = y (top = +y) for the picture
        img = np.full(g.shape + (3,), 200, np.uint8)
        img[g == 1] = (245, 245, 240)
        img[g == 2] = (40, 40, 40)
        cv2.imwrite(str(out / "floorplan.png"), cv2.resize(img, (g.shape[1] * 4, g.shape[0] * 4), interpolation=cv2.INTER_NEAREST))
        (out / "occupancy.json").write_text(json.dumps({"origin": occ["origin"], "resolution": occ["resolution"],
                                                        "shape": list(occ["grid_xy"].shape), "layout": occ["layout"],
                                                        "cells": occ["grid_xy"].ravel().tolist()}))
        summary["C_temporal_fusion"] = {"voxel_m": round(vol.voxel, 3), "surface_points": int(len(PC)),
                                        "observations_fused": vol.fused, "inconsistent_down_weighted": vol.rejected,
                                        "free_cells": int((occ["grid_xy"] == 1).sum()), "occupied_cells": int((occ["grid_xy"] == 2).sum()),
                                        "seconds": round(time.monotonic() - t2, 1)}
    elif "C_temporal_fusion" not in summary:
        summary["C_temporal_fusion"] = {"error": "needs B depth maps and A points"}
    summary["timing_s"]["total"] = round(time.monotonic() - t0, 2)
    summary["notes"] = [
        "Metric scale comes from the camera height you gave (floor found under the scan circle).",
        "B is a learned estimate scaled per keyframe to A's points; C rejects observations that disagree.",
        "Glass, mirrors, blank walls and dark areas are not reconstructed reliably; unknown stays unknown.",
    ]
    (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
    say("done", 1.0)
    return summary
