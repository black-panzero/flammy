"""Sparse bundle adjustment: Levenberg-Marquardt over camera poses and 3D points with the Schur
complement (cameras are few, points many), Huber loss, analytic Jacobians. numpy only.

Camera update: R <- exp([w]x) R, t <- t + tau   (6 parameters).  Fixed cameras define the gauge.
"""
from __future__ import annotations

from typing import Dict, List, Sequence, Set, Tuple

import cv2
import numpy as np


def _skew(v: np.ndarray) -> np.ndarray:
    """v: (n,3) -> (n,3,3)."""
    z = np.zeros(len(v))
    return np.stack([np.stack([z, -v[:, 2], v[:, 1]], 1), np.stack([v[:, 2], z, -v[:, 0]], 1),
                     np.stack([-v[:, 1], v[:, 0], z], 1)], 1)


def bundle_adjust(K: np.ndarray, Rs: List[np.ndarray], ts: List[np.ndarray], X: np.ndarray,
                  cam_idx: np.ndarray, pt_idx: np.ndarray, uv: np.ndarray, free_cams: Set[int],
                  free_pts: np.ndarray | None = None, iterations: int = 15, huber: float = 2.0
                  ) -> Tuple[List[np.ndarray], List[np.ndarray], np.ndarray, Dict[str, float]]:
    """Rs, ts: all cameras (world->camera). X: (P,3). Observations: cam_idx, pt_idx, uv (pixels).
    free_cams: indices optimised; others fixed. free_pts: bool mask (P,) of points optimised."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    Rs = [r.copy() for r in Rs]
    ts = [t.copy() for t in ts]
    X = X.copy()
    P = len(X)
    if free_pts is None:
        free_pts = np.ones(P, bool)
    cam_list = sorted(free_cams)
    cmap = -np.ones(len(Rs), int)
    cmap[cam_list] = np.arange(len(cam_list))
    nc = len(cam_list)
    pmap = -np.ones(P, int)
    pf = np.where(free_pts)[0]
    pmap[pf] = np.arange(len(pf))
    npf = len(pf)
    # only observations that touch something free matter
    keep = (cmap[cam_idx] >= 0) | (pmap[pt_idx] >= 0)
    cam_idx, pt_idx, uv = cam_idx[keep], pt_idx[keep], uv[keep]
    lam = 1e-3

    def residuals(Rs_, ts_, X_):
        R = np.stack(Rs_)[cam_idx]
        t = np.stack(ts_)[cam_idx]
        RX = np.einsum("nij,nj->ni", R, X_[pt_idx])
        Xc = RX + t
        z = Xc[:, 2]
        zs = np.where(np.abs(z) < 1e-6, 1e-6, z)
        proj = np.stack([fx * Xc[:, 0] / zs + cx, fy * Xc[:, 1] / zs + cy], 1)
        return proj - uv, RX, Xc, R

    def cost(r):
        e = np.linalg.norm(r, axis=1)
        return float(np.where(e <= huber, 0.5 * e ** 2, huber * (e - 0.5 * huber)).sum())

    r, RX, Xc, R = residuals(Rs, ts, X)
    c0 = cost(r)
    first = c0
    for it in range(iterations):
        e = np.linalg.norm(r, axis=1)
        w = np.where(e <= huber, 1.0, huber / np.maximum(e, 1e-9))     # IRLS Huber weights
        z = Xc[:, 2]
        zs = np.where(np.abs(z) < 1e-6, 1e-6, z)
        Jp = np.zeros((len(z), 2, 3))
        Jp[:, 0, 0] = fx / zs
        Jp[:, 0, 2] = -fx * Xc[:, 0] / zs ** 2
        Jp[:, 1, 1] = fy / zs
        Jp[:, 1, 2] = -fy * Xc[:, 1] / zs ** 2
        Jc = np.concatenate([np.einsum("nij,njk->nik", Jp, -_skew(RX)), Jp], 2)    # (n,2,6)
        Jx = np.einsum("nij,njk->nik", Jp, R)                                       # (n,2,3)
        ci, pi = cmap[cam_idx], pmap[pt_idx]
        hc, hp = ci >= 0, pi >= 0
        wr = r * w[:, None]
        # blocks
        U = np.zeros((nc, 6, 6))
        bc = np.zeros((nc, 6))
        np.add.at(U, ci[hc], np.einsum("nki,nk,nkj->nij", Jc[hc], np.repeat(w[hc, None], 2, 1), Jc[hc]))
        np.add.at(bc, ci[hc], np.einsum("nki,nk->ni", Jc[hc], wr[hc]))
        V = np.zeros((npf, 3, 3))
        bp = np.zeros((npf, 3))
        np.add.at(V, pi[hp], np.einsum("nki,nk,nkj->nij", Jx[hp], np.repeat(w[hp, None], 2, 1), Jx[hp]))
        np.add.at(bp, pi[hp], np.einsum("nki,nk->ni", Jx[hp], wr[hp]))
        both = hc & hp
        Wb = np.einsum("nki,nk,nkj->nij", Jc[both], np.repeat(w[both, None], 2, 1), Jx[both])  # (m,6,3)
        bci, bpi = ci[both], pi[both]
        while True:
            Ud = U.copy()
            Ud[:, range(6), range(6)] *= (1 + lam)
            Ud[:, range(6), range(6)] += 1e-9
            Vd = V.copy()
            Vd[:, range(3), range(3)] *= (1 + lam)
            Vd[:, range(3), range(3)] += 1e-9
            Vinv = np.linalg.inv(Vd)
            # Schur complement S = U - sum W V^-1 W^T over pairs of observations of the same point
            S = np.zeros((nc * 6, nc * 6))
            for a in range(nc):
                S[a * 6:(a + 1) * 6, a * 6:(a + 1) * 6] = Ud[a]
            rhs = -bc.reshape(-1).copy()
            if len(bpi):
                WVi = np.einsum("nij,njk->nik", Wb, Vinv[bpi])          # (m,6,3)
                order = np.argsort(bpi, kind="stable")
                sp = bpi[order]
                starts = np.searchsorted(sp, sp, side="left")
                ends = np.searchsorted(sp, sp, side="right")
                k = ends - starts
                # Pairs of observations of the same point, in bounded chunks (memory stays small
                # even when a point is seen by dozens of keyframes).
                pos = 0
                chunk = 40000
                while pos < len(sp):
                    stop = pos
                    total = 0
                    while stop < len(sp) and (total == 0 or total + k[stop] <= chunk):
                        total += k[stop]
                        stop += 1
                    kk = k[pos:stop]
                    ii = np.repeat(np.arange(pos, stop), kk)
                    jj = np.repeat(starts[pos:stop], kk) + (np.arange(kk.sum()) - np.repeat(np.cumsum(kk) - kk, kk))
                    oi, oj = order[ii], order[jj]
                    blocks = np.einsum("nij,nkj->nik", WVi[oi], Wb[oj])
                    # sum blocks per (camera i, camera j) pair, then scatter into S
                    key = bci[oi] * nc + bci[oj]
                    uk, inv = np.unique(key, return_inverse=True)
                    acc = np.zeros((len(uk), 6, 6))
                    np.add.at(acc, inv, blocks)
                    for q, kv in enumerate(uk):
                        a_, b_ = divmod(int(kv), nc)
                        S[a_ * 6:(a_ + 1) * 6, b_ * 6:(b_ + 1) * 6] -= acc[q]
                    pos = stop
                # rhs -= W V^-1 (-bp)
                np.add.at(rhs.reshape(nc, 6), bci, np.einsum("nij,nj->ni", WVi, bp[bpi]))
            try:
                dc = np.linalg.solve(S, rhs).reshape(nc, 6) if nc else np.zeros((0, 6))
            except np.linalg.LinAlgError:
                lam *= 10
                if lam > 1e8:
                    break
                continue
            g = -bp.copy()
            if len(bpi):
                np.add.at(g, bpi, -np.einsum("nji,nj->ni", Wb, dc[bci]))
            dp = np.einsum("nij,nj->ni", Vinv, g)
            Rs2 = list(Rs)
            ts2 = list(ts)
            for a, cidx in enumerate(cam_list):
                Rs2[cidx] = cv2.Rodrigues(dc[a, :3])[0] @ Rs[cidx]
                ts2[cidx] = ts[cidx] + dc[a, 3:]
            X2 = X.copy()
            X2[pf] += dp
            r2, RX2, Xc2, R2 = residuals(Rs2, ts2, X2)
            c2 = cost(r2)
            if c2 < c0:
                Rs, ts, X = Rs2, ts2, X2
                r, RX, Xc, R = r2, RX2, Xc2, R2
                improvement = (c0 - c2) / max(c0, 1e-12)
                c0 = c2
                lam = max(lam / 3, 1e-7)
                break
            lam *= 4
            if lam > 1e8:
                improvement = 0
                break
        if lam > 1e8 or improvement < 1e-6:
            break
    e = np.linalg.norm(r, axis=1)
    return Rs, ts, X, {"cost_start": first, "cost_end": c0, "rms_px": float(np.sqrt(np.mean(e ** 2))) if len(e) else 0.0,
                       "iterations": it + 1}
