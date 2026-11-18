"""Rotation-first room scan, for the capture people actually do: stand roughly in the middle and
turn around with the phone.

Turning on the spot gives almost no translation, so triangulation (reconstruction A) has too
little parallax and full 6-DoF tracking drifts. What IS well determined is the camera ROTATION.
This mode therefore:

1. chains frame-to-frame rotations from homographies of tracked features (rotation-only model,
   valid when translation is small against the scene depth), and closes the loop where the turn
   meets its start (ORB matches), spreading the closure error along the chain;
2. puts the camera on a small circle in front of the body (default 0.3 m, the phone held out);
3. takes depth per keyframe from the depth model (reconstruction B) and fixes its metric scale
   with the FLOOR: a pixel whose ray hits the floor must be at distance camera_height / (down
   component of its ray). A robust fit over the lower part of each picture gives 1/z = a*d + b;
4. fuses the keyframes in the TSDF (reconstruction C).

The output uses the same files and summary keys as the full pipeline, with
`mode: "rotation_first"` and A replaced by depth-sampled anchor points.
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional, Tuple

import cv2
import numpy as np


def _so3(M: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(M)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        R = U @ np.diag([1, 1, -1]) @ Vt
    return R


def _slerp_identity(Rerr: np.ndarray, f: float) -> np.ndarray:
    """Fraction f of the rotation Rerr (axis-angle scaling)."""
    rv = cv2.Rodrigues(Rerr)[0].ravel() * f
    return cv2.Rodrigues(rv)[0]


def step_homographies(grays: List[np.ndarray], span: int = 4) -> Tuple[List[Optional[np.ndarray]], int]:
    """Homographies between frames `span` apart, with features tracked through the frames in
    between (so the rotation chain has span-times fewer steps and less drift). Returned per frame:
    entries for skipped frames are interpolated later by rotations_from; here every step i ->
    i+span is stored at index i (others None). Independent of the camera model."""
    n = len(grays)
    Hs: List[Optional[np.ndarray]] = [None] * (n - 1)
    bad = 0
    lk = dict(winSize=(25, 25), maxLevel=4, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    i = 0
    while i < n - 1:
        j = min(n - 1, i + span)
        p0 = cv2.goodFeaturesToTrack(grays[i], 800, 0.01, 8, blockSize=5)
        H = None
        if p0 is not None and len(p0) >= 20:
            pts, alive = p0.copy(), np.ones(len(p0), bool)
            for k in range(i, j):
                nxt, st, _ = cv2.calcOpticalFlowPyrLK(grays[k], grays[k + 1], pts, None, **lk)
                alive &= st.ravel() == 1
                pts = nxt
            if alive.sum() >= 20:
                H = (p0[alive].reshape(-1, 2).astype(np.float64), pts[alive].reshape(-1, 2).astype(np.float64))
        if H is None:
            bad += 1
        Hs[i] = H
        for k in range(i + 1, j):
            Hs[k] = "skip"  # type: ignore[assignment]
        i = j
    return Hs, bad


def relative_rotation(pair, K: np.ndarray) -> np.ndarray:
    """Camera-to-camera rotation from matched points. The essential matrix stays valid when the
    camera also moves (people step while turning, and rooms are close); the rotation-only
    homography is the fallback for almost pure rotation, where E degenerates."""
    if pair is None:
        return np.eye(3)
    a, b = pair
    if len(a) >= 15:
        E, inl = cv2.findEssentialMat(a, b, K, cv2.RANSAC, 0.999, 1.0)
        if E is not None and E.shape == (3, 3):
            n, R, t, m = cv2.recoverPose(E, a, b, K, mask=inl)
            if n >= 15:
                # parallax check: if the motion is explained by a rotation alone, trust H instead
                H, hin = cv2.findHomography(a, b, cv2.RANSAC, 1.5)
                if H is None or hin.sum() < 0.9 * n:
                    return R
    H, _ = cv2.findHomography(a, b, cv2.RANSAC, 2.0)
    return _so3(np.linalg.inv(K) @ H @ K) if H is not None else np.eye(3)


def rotations_from(Hs, K: np.ndarray) -> List[np.ndarray]:
    """World->camera rotation per frame from span homographies; frames inside a span get an
    interpolated rotation (fraction of the span's rotation)."""
    Kinv = np.linalg.inv(K)
    n = len(Hs) + 1
    Rs: List[Optional[np.ndarray]] = [None] * n
    Rs[0] = np.eye(3)
    i = 0
    while i < n - 1:
        j = i + 1
        while j < n - 1 and isinstance(Hs[j], str):
            j += 1
        Rrel = relative_rotation(Hs[i] if not isinstance(Hs[i], str) else None, K)
        Rs[j] = Rrel @ Rs[i]
        rv = cv2.Rodrigues(Rrel)[0].ravel()
        for k in range(i + 1, j):
            Rs[k] = cv2.Rodrigues(rv * (k - i) / (j - i))[0] @ Rs[i]
        i = j
    return [R if R is not None else np.eye(3) for R in Rs]


def loop_homography(grays: List[np.ndarray]) -> Optional[Tuple[int, int, np.ndarray]]:
    """Homography from the first frame to the latest frame (in the last quarter) that sees the same view."""
    n = len(grays)
    if n < 30:
        return None
    orb = cv2.ORB_create(2000)
    k0, d0 = orb.detectAndCompute(grays[0], None)
    best = None
    for j in range(n - 1, int(n * 0.6), -2):
        kj, dj = orb.detectAndCompute(grays[j], None)
        if d0 is None or dj is None:
            continue
        m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d0, dj)
        if len(m) < 40:
            continue
        a = np.float32([k0[x.queryIdx].pt for x in m])
        b = np.float32([kj[x.trainIdx].pt for x in m])
        F, inl = cv2.findFundamentalMat(a, b, cv2.FM_RANSAC, 1.5, 0.999)
        if F is None or inl is None or inl.sum() < 40:
            continue
        sel = inl.ravel() > 0
        if best is None or sel.sum() > best[1]:
            best = (j, int(sel.sum()), (a[sel].astype(np.float64), b[sel].astype(np.float64)))
    return best


def calibrate_fov(Hs, loop, w: int, h: int, lo: float = 35.0, hi: float = 95.0) -> Tuple[float, float]:
    """Field of view (long side) that closes the turn: the chained rotation from frame 0 to the
    loop frame must equal the rotation measured directly between them."""
    j, _, pair0j = loop
    def drift(hfov):
        f = (max(w, h) / 2) / math.tan(math.radians(hfov) / 2)
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        Rs = rotations_from(Hs[:j], K)
        R0j = relative_rotation(pair0j, K)
        return float(np.linalg.norm(cv2.Rodrigues(R0j @ Rs[j].T)[0]))
    grid = np.arange(lo, hi + 0.1, 5.0)
    vals = [drift(x) for x in grid]
    k = int(np.argmin(vals))
    a, b = grid[max(0, k - 1)], grid[min(len(grid) - 1, k + 1)]
    for _ in range(12):                               # golden-section refine
        c1, c2 = b - 0.618 * (b - a), a + 0.618 * (b - a)
        if drift(c1) < drift(c2):
            b = c2
        else:
            a = c1
    best = (a + b) / 2
    return best, math.degrees(drift(best))


def chain_rotations(grays: List[np.ndarray], K: np.ndarray) -> Tuple[List[np.ndarray], Dict[str, object]]:
    """World->camera rotations for every frame (frame 0 = identity), loop closed if the turn
    returns to its start. Uses KLT between consecutive frames and a homography per step."""
    Kinv = np.linalg.inv(K)
    Rs = [np.eye(3)]
    bad = 0
    prev = grays[0]
    for g in grays[1:]:
        p0 = cv2.goodFeaturesToTrack(prev, 600, 0.01, 8, blockSize=5)
        Rrel = np.eye(3)
        if p0 is not None and len(p0) >= 20:
            p1, st, _ = cv2.calcOpticalFlowPyrLK(prev, g, p0, None, winSize=(25, 25), maxLevel=4)
            ok = st.ravel() == 1
            if ok.sum() >= 20:
                H, inl = cv2.findHomography(p0[ok].reshape(-1, 2), p1[ok].reshape(-1, 2), cv2.RANSAC, 2.0)
                if H is not None and inl.sum() >= 15:
                    Rrel = _so3(Kinv @ H @ K)          # x_cur = Rrel x_prev (camera-to-camera)
                else:
                    bad += 1
            else:
                bad += 1
        else:
            bad += 1
        Rs.append(Rrel @ Rs[-1])
        prev = g
    info: Dict[str, object] = {"steps": len(grays) - 1, "weak_steps": bad}
    # total turn about the dominant axis
    total = 0.0
    for a, b in zip(Rs[:-1], Rs[1:]):
        total += float(np.linalg.norm(cv2.Rodrigues(b @ a.T)[0]))
    info["turned_deg"] = round(math.degrees(total), 1)
    return Rs, info


def close_loop(Rs: List[np.ndarray], grays: List[np.ndarray], K: np.ndarray) -> Dict[str, object]:
    """If the last frames look at what the first frames saw, measure the drift and spread it."""
    n = len(Rs)
    if n < 30:
        return {"closed": False}
    orb = cv2.ORB_create(2000)
    k0, d0 = orb.detectAndCompute(grays[0], None)
    best = None
    for j in range(n - 1, int(n * 0.75), -1):
        kj, dj = orb.detectAndCompute(grays[j], None)
        if d0 is None or dj is None:
            continue
        m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(d0, dj)
        if len(m) < 40:
            continue
        a = np.float32([k0[x.queryIdx].pt for x in m])
        b = np.float32([kj[x.trainIdx].pt for x in m])
        H, inl = cv2.findHomography(a, b, cv2.RANSAC, 2.5)
        if H is None or inl.sum() < 40:
            continue
        if best is None or inl.sum() > best[1]:
            best = (j, int(inl.sum()), H)
    if best is None:
        return {"closed": False}
    j, ninl, H = best
    R0j = _so3(np.linalg.inv(K) @ H @ K)           # x_j = R0j x_0 measured directly
    Rerr = R0j @ Rs[0] @ Rs[j].T                     # what the chain is missing at frame j
    for i in range(1, n):
        f = min(1.0, i / j)
        Rs[i] = _slerp_identity(Rerr, f) @ Rs[i]
    return {"closed": True, "frame": j, "matches": ninl,
            "drift_deg": round(math.degrees(float(np.linalg.norm(cv2.Rodrigues(Rerr)[0]))), 2)}


def floor_scale_fit(disp: np.ndarray, R: np.ndarray, K: np.ndarray, up: np.ndarray, cam_height: float
                    ) -> Optional[Dict[str, float]]:
    """Metric scale for one depth prediction from the floor: rays that point down by > 15 deg in
    the lower half of the picture; the floor ones satisfy 1/z = a*d + b with z = h / down(ray).
    Robust (RANSAC + reweighting) because furniture covers parts of the floor."""
    h, w = disp.shape
    vs, us = np.mgrid[h // 2:h:6, 0:w:6]
    us, vs = us.ravel(), vs.ravel()
    rays = np.stack([(us - K[0, 2]) / K[0, 0], (vs - K[1, 2]) / K[1, 1], np.ones_like(us, float)], 1)
    world = rays @ R                                 # R^T r (row form)
    down = -(world @ up)                             # how much each ray points down (per unit optical depth)
    norm = np.linalg.norm(world, axis=1)
    ok = down / norm > math.sin(math.radians(15))
    if ok.sum() < 50:
        return None
    z_floor = cam_height / down[ok]                  # optical depth if the pixel is floor
    d = disp[vs[ok], us[ok]].astype(np.float64)
    inv = 1.0 / z_floor
    rng = np.random.default_rng(0)
    best, best_n = None, 0
    for _ in range(200):
        i, j = rng.choice(len(d), 2, replace=False)
        if abs(d[i] - d[j]) < 1e-6:
            continue
        a = (inv[i] - inv[j]) / (d[i] - d[j])
        b = inv[i] - a * d[i]
        if a <= 0:
            continue
        r = np.abs(a * d + b - inv) / inv
        n = int((r < 0.08).sum())
        if n > best_n:
            best, best_n = (a, b), n
    if best is None or best_n < 40:
        return None
    a, b = best
    for _ in range(3):
        r = np.abs(a * d + b - inv) / inv
        sel = r < 0.08
        A = np.stack([d[sel], np.ones(sel.sum())], 1)
        a, b = np.linalg.lstsq(A, inv[sel], rcond=None)[0]
    if a <= 0:
        return None
    r = np.abs(a * d + b - inv) / inv
    sel = r < 0.08
    return {"a": float(a), "b": float(b), "rel_err": float(np.median(r[sel])), "floor_pixels": int(sel.sum()),
            "floor_fraction": round(float(sel.mean()), 3)}
