"""6-DoF monocular tracking for a room scan: stand in the middle of the room, turn a full circle
with the camera held out in front (live camera or a recorded video).

Why this works with one camera: the person turns about their own body, so the camera moves on a
circle of ~0.3-0.6 m radius. That translation is the parallax that lets points be triangulated
(a camera rotating exactly about its own lens would give none; the scan reports low parallax).

Pipeline: KLT feature tracks -> keyframes -> two-view initialisation (essential matrix,
parallax-checked) -> PnP registration + triangulation per keyframe -> loop closure where the
circle meets its start (ORB matches merge tracks) -> alternating bundle adjustment (pose
resection with all observations, point re-triangulation) -> gravity, floor and metric scale.

Output units are metres when the floor is found and a camera height is given; otherwise the
scan is marked `scale: relative`.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Tuple

import cv2
import numpy as np

Progress = Callable[[str, float], None]


@dataclass
class Keyframe:
    index: int                 # frame index in the video
    image: np.ndarray          # BGR, working resolution
    gray: np.ndarray
    obs: Dict[int, Tuple[float, float]] = field(default_factory=dict)   # track id -> pixel
    R: Optional[np.ndarray] = None   # world -> camera rotation
    t: Optional[np.ndarray] = None   # world -> camera translation
    gravity: Optional[np.ndarray] = None  # optional "down" in camera coords (phone IMU)

    @property
    def registered(self) -> bool:
        return self.R is not None

    def center(self) -> np.ndarray:
        return -self.R.T @ self.t


@dataclass
class ScanTrack:
    K: np.ndarray
    keyframes: List[Keyframe]
    points: Dict[int, np.ndarray]           # track id -> 3D point (world)
    colors: Dict[int, np.ndarray]
    stats: Dict[str, object]


def _bearing(K_inv: np.ndarray, uv: np.ndarray) -> np.ndarray:
    h = np.hstack([uv, np.ones((len(uv), 1))]) @ K_inv.T
    return h / np.linalg.norm(h, axis=1, keepdims=True)


def _project(K, R, t, X):
    Xc = X @ R.T + t
    uv = Xc[:, :2] / Xc[:, 2:3]
    return uv @ K[:2, :2].T + K[:2, 2], Xc[:, 2]


def _triangulate_multi(K, kfs: List[Keyframe], tid: int) -> Optional[np.ndarray]:
    """Linear (DLT) triangulation from every registered observation of a track."""
    rows = []
    for kf in kfs:
        if tid in kf.obs and kf.registered:
            P = K @ np.hstack([kf.R, kf.t.reshape(3, 1)])
            u, v = kf.obs[tid]
            rows.append(u * P[2] - P[0])
            rows.append(v * P[2] - P[1])
    if len(rows) < 4:
        return None
    A = np.asarray(rows)
    if not np.isfinite(A).all():
        return None
    try:
        _, _, vt = np.linalg.svd(A)
    except np.linalg.LinAlgError:
        return None
    X = vt[-1]
    if abs(X[3]) < 1e-12:
        return None
    return X[:3] / X[3]


class RoomScanTracker:
    def __init__(self, K: np.ndarray, progress: Optional[Progress] = None, max_tracks: int = 900,
                 kf_pixels: float = 18.0, min_parallax_deg: float = 1.5):
        self.K = K.astype(np.float64)
        self.K_inv = np.linalg.inv(self.K)
        self.progress = progress or (lambda s, f: None)
        self.max_tracks = max_tracks
        self.kf_pixels = kf_pixels
        self.min_parallax = math.radians(min_parallax_deg)
        self.next_id = 0
        self.prev_gray: Optional[np.ndarray] = None
        self.tracks: Dict[int, Tuple[float, float]] = {}     # live tracks in the current frame
        self.kfs: List[Keyframe] = []
        self.points: Dict[int, np.ndarray] = {}
        self.frame_i = 0
        self.fail_reasons: Dict[str, int] = {}
        self.bridges = 0
        self.rotation_bridges = 0

    # ---- front end ------------------------------------------------------------------------
    def _detect(self, gray: np.ndarray) -> None:
        need = self.max_tracks - len(self.tracks)
        if need < self.max_tracks * 0.25:
            return
        mask = np.full(gray.shape, 255, np.uint8)
        for (x, y) in self.tracks.values():
            cv2.circle(mask, (int(x), int(y)), 9, 0, -1)
        pts = cv2.goodFeaturesToTrack(gray, maxCorners=need, qualityLevel=0.01, minDistance=9, mask=mask, blockSize=5)
        if pts is None:
            return
        for p in pts.reshape(-1, 2):
            self.tracks[self.next_id] = (float(p[0]), float(p[1]))
            self.next_id += 1

    def _track(self, gray: np.ndarray) -> None:
        if self.prev_gray is None or not self.tracks:
            return
        ids = list(self.tracks.keys())
        p0 = np.array([self.tracks[i] for i in ids], np.float32).reshape(-1, 1, 2)
        lk = dict(winSize=(21, 21), maxLevel=3, criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        p1, st, _ = cv2.calcOpticalFlowPyrLK(self.prev_gray, gray, p0, None, **lk)
        p0r, st2, _ = cv2.calcOpticalFlowPyrLK(gray, self.prev_gray, p1, None, **lk)
        fb = np.linalg.norm((p0 - p0r).reshape(-1, 2), axis=1)
        h, w = gray.shape
        new = {}
        for i, tid in enumerate(ids):
            x, y = p1[i, 0]
            if st[i, 0] and st2[i, 0] and fb[i] < 1.0 and 2 <= x < w - 2 and 2 <= y < h - 2:
                new[tid] = (float(x), float(y))
        self.tracks = new

    def add_frame(self, bgr: np.ndarray, gravity: Optional[np.ndarray] = None) -> None:
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self._track(gray)
        make_kf = not self.kfs
        if self.kfs:
            last = self.kfs[-1]
            common = [tid for tid in self.tracks if tid in last.obs]
            if len(common) < 0.6 * max(1, len(last.obs)) or len(common) < 80:
                make_kf = True
            elif common:
                d = np.median([math.hypot(self.tracks[t][0] - last.obs[t][0], self.tracks[t][1] - last.obs[t][1]) for t in common])
                make_kf = d > self.kf_pixels
        if make_kf:
            self._detect(gray)
            self.kfs.append(Keyframe(self.frame_i, bgr.copy(), gray, dict(self.tracks), gravity=gravity))
        self.prev_gray = gray
        self.frame_i += 1

    # ---- back end -------------------------------------------------------------------------
    def _common(self, a: Keyframe, b: Keyframe) -> Tuple[List[int], np.ndarray, np.ndarray]:
        ids = [t for t in a.obs if t in b.obs]
        return ids, np.array([a.obs[t] for t in ids]), np.array([b.obs[t] for t in ids])

    def _try_pair(self, a: Keyframe, b: Keyframe):
        ids, pa, pb = self._common(a, b)
        if len(ids) < 40:
            return None
        E, inl = cv2.findEssentialMat(pa, pb, self.K, cv2.RANSAC, 0.999, 1.0)
        if E is None or E.shape != (3, 3):
            return None
        n, R, t, mask = cv2.recoverPose(E, pa, pb, self.K, mask=inl)
        if n < 30:
            return None
        sel = mask.ravel() > 0
        P0 = self.K @ np.hstack([np.eye(3), np.zeros((3, 1))])
        P1 = self.K @ np.hstack([R, t])
        X = cv2.triangulatePoints(P0, P1, pa[sel].T, pb[sel].T)
        X = (X[:3] / X[3]).T
        c1 = -R.T @ t.ravel()
        r0 = X / np.linalg.norm(X, axis=1, keepdims=True)
        r1 = (X - c1) / np.linalg.norm(X - c1, axis=1, keepdims=True)
        par = np.degrees(np.arccos(np.clip((r0 * r1).sum(1), -1, 1)))
        front = (X[:, 2] > 0) & ((X - c1) @ R.T[:, 2] + 0 > -1e9)
        med = float(np.median(par))
        return {"ids": [t_ for t_, ok in zip(ids, sel) if ok], "R": R, "t": t.ravel(), "X": X, "par": par,
                "front": front, "n": int(n), "median_parallax": med}

    def _initialise(self) -> int:
        """Best early keyframe pair: enough shared tracks AND enough parallax (a turning person gives
        a few degrees within ~10-20 degrees of rotation). Returns the second keyframe's index."""
        best, best_score, best_ij = None, 0.0, None
        lim = math.degrees(self.min_parallax) * 0.5
        for i in range(0, min(6, len(self.kfs))):
            for j in range(i + 2, min(i + 30, len(self.kfs))):
                r = self._try_pair(self.kfs[i], self.kfs[j])
                if r is None:
                    if len([t for t in self.kfs[i].obs if t in self.kfs[j].obs]) < 40:
                        break
                    continue
                if r["median_parallax"] < lim:
                    continue
                score = r["n"] * min(r["median_parallax"], 4.0)
                if score > best_score:
                    best, best_score, best_ij = r, score, (i, j)
        if best is None:
            return -1
        i, j = best_ij
        ki, kj = self.kfs[i], self.kfs[j]
        ki.R, ki.t = np.eye(3), np.zeros(3)
        kj.R, kj.t = best["R"], best["t"]
        for tid, x, p, ok in zip(best["ids"], best["X"], best["par"], best["front"]):
            if ok and p >= lim * 0.5:
                self.points[tid] = x
        self.init_pair = (i, j)
        self.init_parallax = best["median_parallax"]
        return j

    def _fail(self, why: str) -> bool:
        self.fail_reasons[why] = self.fail_reasons.get(why, 0) + 1
        return False

    def _register(self, kf: Keyframe) -> bool:
        ids = [t for t in kf.obs if t in self.points]
        if len(ids) < 25:
            return self._fail("too_few_3d_points")
        X = np.array([self.points[t] for t in ids], np.float64)
        uv = np.array([kf.obs[t] for t in ids], np.float64)
        prev = next((k for k in reversed(self.kfs) if k.registered and k is not kf), None)
        rvec0 = cv2.Rodrigues(prev.R)[0] if prev else None
        ok, rvec, tvec, inl = cv2.solvePnPRansac(X, uv, self.K, None, rvec=rvec0, tvec=prev.t.copy() if prev else None,
                                                 useExtrinsicGuess=prev is not None, reprojectionError=3.0,
                                                 iterationsCount=200, confidence=0.999)
        if not ok or inl is None or len(inl) < 20:
            return self._fail("pnp_few_inliers")
        rvec, tvec = cv2.solvePnPRefineLM(X[inl.ravel()], uv[inl.ravel()], self.K, None, rvec, tvec)
        if not (np.isfinite(rvec).all() and np.isfinite(tvec).all()):
            return self._fail("pnp_nonfinite")
        R = cv2.Rodrigues(rvec)[0]
        t = tvec.ravel()
        # Cheirality: the inlier points must be in front of the camera (PnP can return a flipped pose).
        z_all = (X @ R.T + t)[:, 2]
        z = z_all[inl.ravel()]
        if np.mean(z > 0) < 0.5:
            return self._fail("points_behind")
        if np.mean(z > 0) < 1.0:
            # A few map points sit behind this camera yet reproject (bad triangulations): delete
            # them and refine the pose on the rest.
            for j in inl.ravel()[z <= 0]:
                self.points.pop(ids[j], None)
            front = inl.ravel()[z > 0]
            if len(front) < 20:
                return self._fail("pnp_few_inliers")
            rvec, tvec = cv2.solvePnPRefineLM(X[front], uv[front], self.K, None, rvec, tvec)
            R, t = cv2.Rodrigues(rvec)[0], tvec.ravel()
            z = (X[front] @ R.T + t)[:, 2]
        # Motion sanity, scale-aware: between two keyframes a hand-held camera cannot move more than
        # half the distance to what it is looking at.
        if prev is not None:
            step = np.linalg.norm(-R.T @ t - prev.center())
            if step > 0.5 * float(np.median(z[z > 0])) + 1e-9:
                return self._fail("jump")
        kf.R, kf.t = R, t
        return True

    def _bridge(self, kf: Keyframe) -> bool:
        """Recovery when a keyframe cannot be placed from map points: relative pose to the last
        placed keyframe from the essential matrix of their shared tracks, scaled with the tracks
        both see that already have 3D points (else with the previous step length)."""
        prev = next((k for k in reversed(self.kfs[: self.kfs.index(kf)]) if k.registered), None)
        if prev is None:
            return False
        ids, a, b = self._common(prev, kf)
        if len(ids) < 40:
            return self._fail("bridge_few_tracks")
        E, inl = cv2.findEssentialMat(a, b, self.K, cv2.RANSAC, 0.999, 1.0)
        if E is None or E.shape != (3, 3):
            return self._fail("bridge_no_E")
        n, Rr, tr, mask = cv2.recoverPose(E, a, b, self.K, mask=inl)
        if n < 30:
            return self._fail("bridge_few_inliers")
        tr = tr.ravel()
        P0 = self.K @ np.hstack([np.eye(3), np.zeros((3, 1))])
        P1 = self.K @ np.hstack([Rr, tr.reshape(3, 1)])
        sel = mask.ravel() > 0
        Xu = cv2.triangulatePoints(P0, P1, a[sel].T, b[sel].T)
        Xu = (Xu[:3] / Xu[3]).T
        c1 = -Rr.T @ tr
        r0 = Xu / np.linalg.norm(Xu, axis=1, keepdims=True)
        r1 = (Xu - c1) / np.linalg.norm(Xu - c1, axis=1, keepdims=True)
        parallax = float(np.degrees(np.median(np.arccos(np.clip((r0 * r1).sum(1), -1, 1)))))
        # Is this step mostly rotation? (rotation-only homography explains the motion about as well,
        # or the parallax is tiny). Then translation is not observable: keep the position.
        H, hin = cv2.findHomography(a, b, cv2.RANSAC, 1.5)
        h_ratio = float(hin.sum()) / max(1.0, float(sel.sum())) if hin is not None else 0.0
        known = [(i, self.points[t]) for i, t in enumerate(np.array(ids)[sel]) if t in self.points]
        scale = None
        if parallax >= 1.0 and h_ratio < 0.9 and len(known) >= 8:
            ratios = []
            for i, Xw in known:
                zk = (prev.R @ Xw + prev.t)[2]
                if zk > 0 and Xu[i, 2] > 1e-6:
                    ratios.append(zk / Xu[i, 2])
            if len(ratios) >= 8:
                scale = float(np.median(ratios))
        if scale is None:
            # rotation only: R from the homography (K^-1 H K projected onto SO(3)), same centre
            if H is not None:
                M = np.linalg.inv(self.K) @ H @ self.K
                U, _, Vt = np.linalg.svd(M)
                Rh = U @ Vt
                if np.linalg.det(Rh) < 0:
                    Rh = -Rh
                Rr = Rh
            kf.R = Rr @ prev.R
            kf.t = -kf.R @ prev.center()
            self.bridges += 1
            self.rotation_bridges += 1
            return True
        # pose of kf: x_kf = Rr (x_prev) + s*tr, with x_prev = R_prev X + t_prev
        kf.R = Rr @ prev.R
        kf.t = Rr @ prev.t + scale * tr
        self.bridges += 1
        return True

    def _triangulate_new(self, kf: Keyframe) -> None:
        reg = [k for k in self.kfs if k.registered]
        Ck = kf.center()
        for tid, (u, v) in kf.obs.items():
            if tid in self.points:
                continue
            first = next((k for k in reg if tid in k.obs and k is not kf), None)
            if first is None:
                continue
            X = _triangulate_multi(self.K, [first, kf], tid)
            if X is None:
                continue
            r0, r1 = X - first.center(), X - Ck
            cosp = r0 @ r1 / (np.linalg.norm(r0) * np.linalg.norm(r1) + 1e-12)
            if cosp > math.cos(self.min_parallax):
                continue
            ok = True
            for k in (first, kf):
                uvp, z = _project(self.K, k.R, k.t, X[None])
                if z[0] <= 0 or np.linalg.norm(uvp[0] - np.array(k.obs[tid])) > 3.0:
                    ok = False
                    break
            if ok:
                self.points[tid] = X

    def _close_loop(self) -> int:
        """Where the circle meets its start: ORB-match the last keyframes to the first ones and
        merge their tracks, so bundle adjustment sees the same points from both ends."""
        reg = [k for k in self.kfs if k.registered]
        if len(reg) < 12:
            return 0
        orb = cv2.ORB_create(1500)
        head, tail = reg[:4], reg[-4:]
        merged = 0
        for b in tail:
            kb, db = orb.detectAndCompute(b.gray, None)
            if db is None:
                continue
            for a in head:
                ka, da = orb.detectAndCompute(a.gray, None)
                if da is None:
                    continue
                m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
                if len(m) < 40:
                    continue
                pa = np.float32([ka[x.queryIdx].pt for x in m])
                pb = np.float32([kb[x.trainIdx].pt for x in m])
                F, inl = cv2.findFundamentalMat(pa, pb, cv2.FM_RANSAC, 1.5, 0.999)
                if F is None or inl.sum() < 30:
                    continue
                a_ids = np.array(list(a.obs.keys()))
                a_uv = np.array([a.obs[t] for t in a_ids])
                b_ids = np.array(list(b.obs.keys()))
                b_uv = np.array([b.obs[t] for t in b_ids])
                for (xa, ya), (xb, yb), ok in zip(pa, pb, inl.ravel()):
                    if not ok:
                        continue
                    ia = np.argmin(np.hypot(a_uv[:, 0] - xa, a_uv[:, 1] - ya))
                    ib = np.argmin(np.hypot(b_uv[:, 0] - xb, b_uv[:, 1] - yb))
                    if math.hypot(*(a_uv[ia] - (xa, ya))) > 2 or math.hypot(*(b_uv[ib] - (xb, yb))) > 2:
                        continue
                    ta, tb = int(a_ids[ia]), int(b_ids[ib])
                    if ta == tb or ta not in self.points:
                        continue
                    # re-label track tb as ta in every keyframe (merge)
                    for k in self.kfs:
                        if tb in k.obs and ta not in k.obs:
                            k.obs[ta] = k.obs.pop(tb)
                    self.points.pop(tb, None)
                    merged += 1
        return merged

    def bundle_adjust(self, rounds: int = 2, window: int | None = None, iterations: int = 20) -> float:
        """Joint LM bundle adjustment (ba.py). window=None: every camera except the initial pair
        (the gauge, incl. scale). window=n: only the last n registered keyframes and their points."""
        from .ba import bundle_adjust as lm_ba
        reg = [k for k in self.kfs if k.registered]
        if len(reg) < 3 or not self.points:
            return 0.0
        fixed = {id(self.kfs[i]) for i in getattr(self, "init_pair", ())}
        err = 0.0
        for _ in range(rounds):
            tids = list(self.points.keys())
            tindex = {t: i for i, t in enumerate(tids)}
            ci, pi, uvs = [], [], []
            for c, kf in enumerate(reg):
                for t, xy in kf.obs.items():
                    if t in tindex:
                        ci.append(c); pi.append(tindex[t]); uvs.append(xy)
            ci, pi, uvs = np.array(ci), np.array(pi), np.array(uvs, np.float64)
            X = np.array([self.points[t] for t in tids])
            if window:
                free = {c for c in range(max(0, len(reg) - window), len(reg)) if id(reg[c]) not in fixed}
                free_pts = np.zeros(len(tids), bool)
                free_pts[pi[np.isin(ci, list(free))]] = True
            else:
                free = {c for c in range(len(reg)) if id(reg[c]) not in fixed}
                free_pts = None
            if not free:
                return 0.0
            Rs, ts, X, info = lm_ba(self.K, [k.R for k in reg], [k.t for k in reg], X, ci, pi, uvs, free,
                                    free_pts, iterations=iterations)
            for k, R, t in zip(reg, Rs, ts):
                k.R, k.t = R, t
            for t, x in zip(tids, X):
                self.points[t] = x
            # outliers: large reprojection error or behind a camera
            errs = []
            for kf in reg:
                ids = [t for t in kf.obs if t in self.points]
                if not ids:
                    continue
                P = np.array([self.points[t] for t in ids])
                uvp, z = _project(self.K, kf.R, kf.t, P)
                e = np.linalg.norm(uvp - np.array([kf.obs[t] for t in ids]), axis=1)
                for t, ee, zz in zip(ids, e, z):
                    if ee > 4.0 or zz <= 0:
                        kf.obs.pop(t)
                errs.extend(e[(e <= 4.0) & (z > 0)].tolist())
            seen: Dict[int, int] = {}
            for kf in reg:
                for t in kf.obs:
                    seen[t] = seen.get(t, 0) + 1
            for t in list(self.points.keys()):
                if seen.get(t, 0) < 2:
                    self.points.pop(t)
            err = float(np.sqrt(np.mean(np.square(errs)))) if errs else 0.0
        return err

    def finish(self) -> ScanTrack:
        stats: Dict[str, object] = {"frames": self.frame_i, "keyframes": len(self.kfs)}
        self.progress("initialising", 0.0)
        j = self._initialise()
        if j < 0:
            stats["error"] = ("no two views with enough parallax: turn with the camera held out in front of you "
                              "(not about the lens), and keep turning slowly")
            return ScanTrack(self.K, self.kfs, {}, {}, stats)
        n = len(self.kfs)
        failed = 0
        i0 = self.init_pair[0]
        # forward from the initial pair, then backward to the start of the video
        order = list(range(i0 + 1, n)) + list(range(i0 - 1, -1, -1))
        for c, i in enumerate(order):
            kf = self.kfs[i]
            if kf.registered:
                continue
            if self._register(kf) or self._bridge(kf):
                self._triangulate_new(kf)
            else:
                failed += 1
            if c % 5 == 4:
                self.bundle_adjust(rounds=1, window=12, iterations=8)
                self.progress("tracking", c / n)
        merged = self._close_loop()
        self.progress("bundle adjustment", 0.9)
        rms = self.bundle_adjust(rounds=3, iterations=30)
        reg = [k for k in self.kfs if k.registered]
        stats.update({"init_pair": list(self.init_pair), "init_median_parallax_deg": round(self.init_parallax, 2),
                      "registered_keyframes": len(reg), "unregistered_keyframes": failed, "points": len(self.points),
                      "loop_tracks_merged": merged, "registration_failures": dict(self.fail_reasons), "bridged_keyframes": self.bridges, "rotation_only_bridges": self.rotation_bridges, "reprojection_rms_px": round(rms, 3)})
        colors = {}
        for tid, X in self.points.items():
            for kf in reg:
                if tid in kf.obs:
                    u, v = kf.obs[tid]
                    colors[tid] = kf.image[int(v), int(u)][::-1].astype(np.uint8)  # RGB
                    break
        return ScanTrack(self.K, reg, dict(self.points), colors, stats)


def gravity_floor_scale(track: ScanTrack, camera_height: float) -> Dict[str, object]:
    """Choose world axes: z up (phone IMU gravity if recorded, else the axis the camera circled
    and the average 'up' of an upright-held camera), floor at z = 0, metric scale from the
    camera height above the floor. Transforms the track in place."""
    kfs = track.keyframes
    C = np.array([k.center() for k in kfs])
    ups = np.array([k.R.T @ np.array([0.0, -1.0, 0.0]) for k in kfs])   # camera "up" in world
    grav = [k.R.T @ (-k.gravity) for k in kfs if k.gravity is not None]
    info: Dict[str, object] = {}
    if grav:
        up = np.mean(grav, 0)
        info["up_source"] = "imu_gravity"
    else:
        up = ups.mean(0)
        info["up_source"] = "average_camera_up"
        if len(C) >= 6:
            Cc = C - C.mean(0)
            _, s, vt = np.linalg.svd(Cc)
            n = vt[2]
            if s[1] > 1e-6 and s[2] / s[1] < 0.35:   # centres lie on a plane: the circle
                if n @ up < 0:
                    n = -n
                if math.degrees(math.acos(np.clip(n @ (up / np.linalg.norm(up)), -1, 1))) < 25:
                    up = n
                    info["up_source"] = "camera_circle_axis"
    up = up / np.linalg.norm(up)
    # world basis: z = up, x = first camera's forward projected on the floor
    f0 = kfs[0].R.T @ np.array([0.0, 0.0, 1.0])
    x = f0 - (f0 @ up) * up
    x /= np.linalg.norm(x)
    y = np.cross(up, x)
    Rw = np.stack([x, y, up])                     # old world -> new world
    P = np.array(list(track.points.values()))
    heights = (P @ up) if len(P) else np.zeros(0)
    cam_h = C @ up
    floor = None
    if len(P) > 50:
        below = heights[heights < np.median(cam_h)]
        if len(below) > 30:
            hist, edges = np.histogram(below, bins=60)
            # lowest bin with a real peak (>= 25 % of the max) is the floor
            thr = 0.25 * hist.max()
            idx = np.where(hist >= thr)[0]
            k = idx.min()
            sel = below[(below >= edges[k]) & (below < edges[min(k + 2, len(edges) - 1)])]
            floor = float(np.median(sel)) if len(sel) else None
    radius = float(np.median(np.linalg.norm((C - C.mean(0)) - np.outer((C - C.mean(0)) @ up, up), axis=1)))
    if floor is not None and np.mean(cam_h) - floor > 1e-6:
        s = camera_height / (np.mean(cam_h) - floor)
        info.update({"scale": "metric_from_camera_height", "camera_height_m": camera_height})
    else:
        s = 1.0
        floor = float(np.min(heights)) if len(heights) else 0.0
        info.update({"scale": "relative"})
    origin = C.mean(0) - (C.mean(0) @ up - floor) * up        # floor point under the scan centre
    for k in kfs:
        Cw = Rw @ (k.center() - origin) * s
        k.R = k.R @ Rw.T                                    # world_new -> camera
        k.t = -k.R @ Cw
    for tid in list(track.points.keys()):
        track.points[tid] = Rw @ (track.points[tid] - origin) * s
    info.update({"scale_factor": s, "circle_radius_m": round(radius * s, 3)})
    return info
