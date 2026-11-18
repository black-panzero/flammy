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


def estimate_hfov(frames: list, candidates=(48.0, 56.0, 64.0, 72.0, 80.0, 88.0, 96.0, 104.0)) -> Tuple[float, Dict[str, object]]:
    """Field of view (long side) of an unknown camera: run the tracker's front end on the first
    seconds with each candidate and keep the one whose geometry holds together best (most
    keyframes placed, then lowest reprojection error). Phone videos are cropped for stabilisation,
    so their field of view is narrower than the camera's specification."""
    scores = {}
    for hfov in candidates:
        h, w = frames[0][0].shape[:2]
        T = RoomScanTracker(intrinsics_for(w, h, hfov))
        for bgr, g in frames:
            T.add_frame(bgr, g)
        if T._initialise() < 0:
            scores[hfov] = (0.0, 99.0)
            continue
        i0 = T.init_pair[0]
        order = list(range(i0 + 1, len(T.kfs))) + list(range(i0 - 1, -1, -1))
        for i in order:
            if not T.kfs[i].registered and (T._register(T.kfs[i]) or T._bridge(T.kfs[i])):
                T._triangulate_new(T.kfs[i])
        rms = T.bundle_adjust(rounds=1, iterations=10)
        frac = sum(k.registered for k in T.kfs) / max(1, len(T.kfs))
        # placed keyframes count, recovered ones (bridges) count against: a wrong lens makes
        # the tracker lean on recovery
        scores[hfov] = (round(frac - T.bridges / max(1, len(T.kfs)), 3), round(rms, 3))
    best = max(scores, key=lambda k: (round(scores[k][0], 2), -scores[k][1]))
    return best, {str(k): {"registered": v[0], "rms_px": v[1]} for k, v in scores.items()}


def run_scan(frames: Iterable[Tuple[np.ndarray, Optional[np.ndarray]]], out_dir: str | Path, *,
             camera_height: float = 1.2, hfov_deg: Optional[float] = None, K: Optional[np.ndarray] = None,
             depth_keyframes: int = 36, use_depth_model: bool = True, mode: str = "auto",
             progress: Optional[Callable[[str, float], None]] = None) -> Dict[str, object]:
    out = Path(out_dir)
    (out / "keyframes").mkdir(parents=True, exist_ok=True)
    say = progress or (lambda s, f: None)
    t0 = time.monotonic()
    # decode once at working resolution (a 15-60 s phone video fits in memory at 640 px)
    clip = []
    for bgr, grav in frames:
        h, w = bgr.shape[:2]
        long_side = max(w, h)
        if long_side > WORK_WIDTH:
            s = WORK_WIDTH / long_side
            bgr = cv2.resize(bgr, (int(round(w * s)), int(round(h * s))), interpolation=cv2.INTER_AREA)
        clip.append((bgr, grav))
        if len(clip) % 30 == 0:
            say("reading frames", 0.0)
    if not clip:
        raise RuntimeError("no frames")
    hfov_info: Dict[str, object] = {"source": "given" if (K is not None or hfov_deg) else "estimated"}
    if K is None and not hfov_deg:
        say("estimating field of view", 0.0)
        from .rotation import calibrate_fov, loop_homography, step_homographies
        grays = [cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) for b, _ in clip]
        loop = loop_homography(grays)
        if loop is not None:
            # A full turn calibrates the lens: the field of view that makes the circle close.
            Hs, _ = step_homographies(grays, 6)
            hf, dr = calibrate_fov(Hs, loop, grays[0].shape[1], grays[0].shape[0])
            hfov_info.update({"method": "loop_closure", "loop_frame": loop[0], "residual_loop_deg": round(dr, 2)})
            if dr < 8.0:
                hfov_deg = hf
        del grays
        if not hfov_deg:
            hfov_deg, hfov_info["candidates"] = estimate_hfov(clip[: min(len(clip), 150)])
            hfov_info["method"] = "candidate_search"
    hfov_info["hfov_deg"] = hfov_deg
    hh, ww = clip[0][0].shape[:2]
    tracker = RoomScanTracker(K if K is not None else intrinsics_for(ww, hh, hfov_deg), progress=say)
    n = 0
    for bgr, grav in clip:
        tracker.add_frame(bgr, grav)
        n += 1
    if mode == "rotation":
        return run_rotation_scan(clip, out, tracker.K, camera_height, summary_extra={"field_of_view": hfov_info,
                                 "mode_reason": "requested"}, progress=say, depth_keyframes=depth_keyframes)
    tr = tracker.finish()
    summary: Dict[str, object] = {"type": "room_scan", "schema_version": 1, "frames": n, "tracking": tr.stats,
                                  "intrinsics": {"fx": tr.K[0, 0], "fy": tr.K[1, 1], "cx": tr.K[0, 2], "cy": tr.K[1, 2],
                                                 "field_of_view": hfov_info}}
    if "error" in tr.stats or len(tr.keyframes) < 5:
        summary["error"] = tr.stats.get("error", "too few keyframes registered")
        (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
        return summary
    # Is the full 6-DoF result trustworthy? A turn on the spot leaves translation unobservable:
    # many keyframes needed recovery, the reprojection error is high, or most points were bad.
    T = tr.stats
    reg = max(1, int(T.get("registered_keyframes", 0)))
    # (reprojection error alone is not a criterion: uncorrected wide-angle distortion raises it
    # while the geometry is fine)
    weak = (T.get("bridged_keyframes", 0) / reg > 0.2) or (T.get("reprojection_rms_px", 0) > 2.5) or \
        (reg < 0.5 * max(1, int(T.get("keyframes", 1))))
    if mode == "auto" and weak:
        K_used = tracker.K
        del tracker, tr                                   # free the 6-DoF attempt first (memory)
        import gc
        gc.collect()
        return run_rotation_scan(clip, out, K_used, camera_height, progress=say, depth_keyframes=depth_keyframes,
                                 summary_extra={"field_of_view": hfov_info, "sfm_attempt": T,
                                                "mode_reason": "6-DoF tracking unreliable (turning on the spot / low parallax)"})
    summary["mode"] = "multi_view"
    summary["frame"] = gravity_floor_scale(tr, camera_height)
    summary["timing_s"] = {"tracking": round(time.monotonic() - t0, 2)}
    kfs = tr.keyframes
    summary["trajectory"] = [{"frame": k.index, "position": k.center().round(4).tolist(),
                              "forward": (k.R.T @ np.array([0, 0, 1.0])).round(4).tolist()} for k in kfs]

    # ---- A: multi-view geometry ----------------------------------------------------------
    ids = list(tr.points.keys())
    PA = np.array([tr.points[i] for i in ids]) if ids else np.zeros((0, 3))
    CA = np.array([tr.colors.get(i, np.array([200, 200, 200], np.uint8)) for i in ids], np.uint8) if ids else np.zeros((0, 3), np.uint8)
    dropped = 0
    if len(PA):
        # Drop bad triangulations: points too far from every camera (relative to the scene),
        # below the floor or above a plausible ceiling, and points seen with too little parallax.
        cams = np.array([k.center() for k in kfs])
        dist = np.min(np.linalg.norm(PA[:, None, :] - cams[None, :, :], axis=2), axis=1)
        med = float(np.median(dist))
        keep = (dist < min(12.0, 4.0 * med)) & (PA[:, 2] > -0.4) & (PA[:, 2] < 4.0)
        par = np.zeros(len(ids))
        for n_, t in enumerate(ids):
            rays = [PA[n_] - k.center() for k in kfs if t in k.obs]
            if len(rays) >= 2:
                rr = np.array(rays) / np.linalg.norm(rays, axis=1, keepdims=True)
                par[n_] = np.degrees(np.arccos(np.clip(np.min(rr @ rr.T), -1, 1)))
        keep &= par >= 1.0
        dropped = int((~keep).sum())
        PA, CA = PA[keep], CA[keep]
    write_ply(out / "points_A.ply", PA, CA)
    write_bin(out / "points_A.bin", PA, CA)
    summary["A_multiview"] = {"points": int(len(PA)), "outliers_removed": dropped, "method": "KLT tracks, essential-matrix init, PnP, "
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
        # Volume around the cameras and the bulk of the points (never around outliers).
        cams = np.array([k.center() for k in kfs])
        lo = np.minimum(np.percentile(PA, 2, axis=0), cams.min(0)) - 0.4
        hi = np.maximum(np.percentile(PA, 98, axis=0), cams.max(0)) + 0.4
        lo[2], hi[2] = min(lo[2], -0.15), max(hi[2], 0.5)
        c0 = cams.mean(0)
        lo, hi = np.maximum(lo, c0 - 8.0), np.minimum(hi, c0 + 8.0)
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


def run_rotation_scan(clip, out_dir, K: np.ndarray, camera_height: float, *, summary_extra=None, progress=None,
                      depth_keyframes: int = 36, arm: float = 0.3) -> Dict[str, object]:
    """Rotation-first reconstruction (roomscan/rotation.py): rotations from homographies, loop
    closed, depth per keyframe scaled to metres by the floor and the camera height, TSDF fusion."""
    from .rotation import chain_rotations, close_loop, floor_scale_fit
    out = Path(out_dir)
    (out / "keyframes").mkdir(parents=True, exist_ok=True)
    say = progress or (lambda s_, f_: None)
    t0 = time.monotonic()
    from .rotation import calibrate_fov, loop_homography, rotations_from, step_homographies
    grays = [cv2.cvtColor(b, cv2.COLOR_BGR2GRAY) for b, _ in clip]
    say("rotations", 0.1)
    Hs, weak_steps = step_homographies(grays)
    loop = loop_homography(grays)
    hh, ww = grays[0].shape
    rinfo: Dict[str, object] = {"steps": len(Hs), "weak_steps": weak_steps}
    if loop is not None:
        # A full turn calibrates the lens: pick the field of view that closes the loop exactly
        # (phone video is cropped/stabilised, so its field of view is not the camera's spec).
        say("calibrating field of view from the turn", 0.2)
        hfov_cal, drift_cal = calibrate_fov(Hs, loop, ww, hh)
        f = (max(ww, hh) / 2) / math.tan(math.radians(hfov_cal) / 2)
        K = np.array([[f, 0, ww / 2], [0, f, hh / 2], [0, 0, 1.0]])
        rinfo["field_of_view_from_loop_deg"] = round(hfov_cal, 2)
        rinfo["loop_drift_at_calibration_deg"] = round(drift_cal, 2)
    Rs = rotations_from(Hs, K)
    total = sum(float(np.linalg.norm(cv2.Rodrigues(b @ a.T)[0])) for a, b in zip(Rs[:-1], Rs[1:]))
    rinfo["turned_deg"] = round(math.degrees(total), 1)
    rinfo["loop"] = close_loop(Rs, grays, K)
    # up: IMU gravity when recorded, else the average 'up' of an upright-held camera
    gr = [R.T @ (-np.asarray(g)) for (b, g), R in zip(clip, Rs) if g is not None]
    if gr:
        up = np.mean(gr, 0); up_src = "imu_gravity"
    else:
        up = np.mean([R.T @ np.array([0.0, -1.0, 0.0]) for R in Rs], 0); up_src = "average_camera_up"
    up /= np.linalg.norm(up)
    f0 = Rs[0].T @ np.array([0.0, 0.0, 1.0])
    x = f0 - (f0 @ up) * up
    x /= np.linalg.norm(x)
    Rw = np.stack([x, np.cross(up, x), up])             # old world -> new world (z up)
    Rs = [R @ Rw.T for R in Rs]                           # new world -> camera
    centers = []
    for R in Rs:
        f = R.T @ np.array([0.0, 0.0, 1.0])
        fh = np.array([f[0], f[1], 0.0])
        n = np.linalg.norm(fh)
        centers.append(arm * fh / n if n > 1e-6 else np.zeros(3))
    centers = [c + np.array([0, 0, camera_height]) for c in centers]
    summary: Dict[str, object] = {"type": "room_scan", "schema_version": 1, "mode": "rotation_first", "frames": len(clip),
                                  "rotation": rinfo, **(summary_extra or {})}
    summary["intrinsics"] = {"fx": K[0, 0], "fy": K[1, 1], "cx": K[0, 2], "cy": K[1, 2],
                             **({"field_of_view": summary.get("field_of_view")} if summary.get("field_of_view") else {})}
    summary.pop("field_of_view", None)
    summary["frame"] = {"up_source": up_src, "scale": "metric_from_camera_height_and_floor", "camera_height_m": camera_height,
                        "circle_radius_m": arm, "arm_assumed": True}
    # keyframes every ~10 degrees of turn
    sel, acc = [0], 0.0
    for i in range(1, len(Rs)):
        acc += float(np.linalg.norm(cv2.Rodrigues(Rs[i] @ Rs[sel[-1]].T)[0]))
        if acc >= math.radians(360.0 / depth_keyframes):
            sel.append(i); acc = 0.0
    ts = [-R @ c for R, c in zip(Rs, centers)]
    summary["trajectory"] = [{"frame": i, "position": np.asarray(centers[i]).round(4).tolist(),
                              "forward": (Rs[i].T @ np.array([0, 0, 1.0])).round(4).tolist()} for i in sel]
    for i in sel[:: max(1, len(sel) // 24)]:
        b = clip[i][0]
        cv2.imwrite(str(out / "keyframes" / f"{i:05d}.jpg"), cv2.resize(b, (320, int(320 * b.shape[0] / b.shape[1]))), [cv2.IMWRITE_JPEG_QUALITY, 70])
    from .depth import DepthModel, backproject, metric_depth
    try:
        model = DepthModel()
    except Exception as e:
        summary["error"] = f"rotation-first mode needs the depth model: {e}"
        (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
        return summary
    PB, CB, depths, fits = [], [], [], []
    for n_, i in enumerate(sel):
        say("monocular depth (B)", n_ / len(sel))
        bgr = clip[i][0]
        disp = model.predict(bgr)
        fit = floor_scale_fit(disp, Rs[i], K, np.array([0.0, 0.0, 1.0]), camera_height)
        if fit is None or fit["rel_err"] > 0.06:
            continue
        d = metric_depth(disp, fit)
        fits.append(fit)
        depths.append((i, d, float(np.clip(fit["floor_fraction"] * 2, 0.2, 1.0))))
        p, c = backproject(d, K, Rs[i], ts[i], bgr, step=4)
        PB.append(p); CB.append(c)
    summary["A_multiview"] = {"points": 0, "note": "turning on the spot gives no parallax to triangulate; B and C carry the geometry"}
    write_ply(out / "points_A.ply", np.zeros((0, 3)), np.zeros((0, 3), np.uint8))
    write_bin(out / "points_A.bin", np.zeros((0, 3)), np.zeros((0, 3), np.uint8))
    if not PB:
        summary["B_monocular_depth"] = {"error": "no keyframe showed enough floor to fix the scale (tilt the phone down a little)"}
        summary["C_temporal_fusion"] = {"error": "needs B"}
        (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
        return summary
    PBa, CBa = voxel_down(np.concatenate(PB), np.concatenate(CB), 0.02)
    write_ply(out / "points_B.ply", PBa, CBa)
    write_bin(out / "points_B.bin", PBa, CBa)
    summary["B_monocular_depth"] = {"model": model.name, "keyframes": len(depths), "of_keyframes": len(sel), "points": int(len(PBa)),
                                    "scale": "per keyframe from the floor", "floor_fit_median_rel_err": round(float(np.median([f["rel_err"] for f in fits])), 4)}
    from .fusion import TSDF
    lo = np.percentile(PBa, 2, axis=0) - 0.3
    hi = np.percentile(PBa, 98, axis=0) + 0.3
    lo[2], hi[2] = min(lo[2], -0.15), max(hi[2], camera_height + 0.3)
    c0 = np.array([0, 0, camera_height])
    lo, hi = np.maximum(lo, c0 - 8.0), np.minimum(hi, c0 + 8.0)
    vol = TSDF(lo, hi, voxel=0.04)
    for n_, (i, d, conf) in enumerate(depths):
        say("temporal fusion (C)", n_ / len(depths))
        small = cv2.resize(d, (d.shape[1] // 2, d.shape[0] // 2), interpolation=cv2.INTER_NEAREST)
        Ks = K.copy(); Ks[:2] /= 2
        vol.integrate(small, Ks, Rs[i], ts[i], cv2.resize(clip[i][0], (small.shape[1], small.shape[0])), conf)
    PC, CC = vol.surface(min_weight=1.0)
    write_ply(out / "points_C.ply", PC, CC)
    write_bin(out / "points_C.bin", PC, CC)
    occ = vol.occupancy_2d()
    g = occ["grid_xy"].T[::-1]
    img = np.full(g.shape + (3,), 200, np.uint8)
    img[g == 1] = (245, 245, 240)
    img[g == 2] = (40, 40, 40)
    cv2.imwrite(str(out / "floorplan.png"), cv2.resize(img, (g.shape[1] * 4, g.shape[0] * 4), interpolation=cv2.INTER_NEAREST))
    (out / "occupancy.json").write_text(json.dumps({"origin": occ["origin"], "resolution": occ["resolution"],
                                                    "shape": list(occ["grid_xy"].shape), "layout": occ["layout"],
                                                    "cells": occ["grid_xy"].ravel().tolist()}))
    summary["C_temporal_fusion"] = {"voxel_m": round(vol.voxel, 3), "surface_points": int(len(PC)), "observations_fused": vol.fused,
                                    "inconsistent_down_weighted": vol.rejected, "free_cells": int((occ["grid_xy"] == 1).sum()),
                                    "occupied_cells": int((occ["grid_xy"] == 2).sum())}
    summary["tracking"] = {"keyframes": len(sel), "registered_keyframes": len(sel), "reprojection_rms_px": None}
    summary["timing_s"] = {"total": round(time.monotonic() - t0, 2)}
    summary["notes"] = ["Rotation-first mode: the camera turned on the spot, so geometry comes from the depth model, "
                        "scaled per keyframe by the floor and the camera height you gave.",
                        "The phone is assumed to be held ~0.3 m in front of you while turning."]
    (out / "scan.json").write_text(json.dumps(summary, indent=2, default=float))
    say("done", 1.0)
    return summary
