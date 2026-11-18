"""Reconstruction C: temporal depth fusion into a truncated signed distance (TSDF) volume.

For every keyframe: take its metric depth (B), project every voxel into that camera, and
compare the depth the camera sees with the voxel's distance. Before adding an observation it is
checked against what the volume already believes about the same surface; disagreeing
observations are down-weighted instead of averaged in. Voxels never observed keep weight 0:
unknown, never free. The surface is extracted at the zero crossings, and a 2D occupancy grid
for the robot is derived from the volume (obstacles in the robot's height band, free where the
floor was seen and nothing stands on it).
"""
from __future__ import annotations

from typing import Dict, Tuple

import numpy as np


class TSDF:
    def __init__(self, lo: np.ndarray, hi: np.ndarray, voxel: float = 0.04, max_voxels: int = 6_000_000):
        size = hi - lo
        vox = max(voxel, float((np.prod(size) / max_voxels) ** (1 / 3)))
        self.voxel = vox
        self.lo = lo
        self.dims = np.maximum(1, np.ceil(size / vox).astype(int))
        n = int(np.prod(self.dims))
        self.tsdf = np.ones(n, np.float32)
        self.weight = np.zeros(n, np.float32)
        self.color = np.zeros((n, 3), np.float32)
        self.trunc = max(0.08, 3 * vox)
        ix, iy, iz = np.meshgrid(*[np.arange(d) for d in self.dims], indexing="ij")
        self.centers = (np.stack([ix.ravel(), iy.ravel(), iz.ravel()], 1) + 0.5) * vox + lo
        self.rejected = 0
        self.fused = 0

    def integrate(self, depth: np.ndarray, K: np.ndarray, R: np.ndarray, t: np.ndarray, bgr: np.ndarray,
                  confidence: float) -> None:
        h, w = depth.shape
        Xc = self.centers @ R.T + t
        z = Xc[:, 2]
        front = z > 0.1
        u = np.full(len(z), -1, np.int64)
        v = np.full(len(z), -1, np.int64)
        u[front] = np.round(Xc[front, 0] / z[front] * K[0, 0] + K[0, 2]).astype(np.int64)
        v[front] = np.round(Xc[front, 1] / z[front] * K[1, 1] + K[1, 2]).astype(np.int64)
        vis = front & (u >= 0) & (u < w) & (v >= 0) & (v < h)
        idx = np.where(vis)[0]
        d = depth[v[idx], u[idx]]
        ok = d > 0
        idx, d = idx[ok], d[ok]
        sdf = d - z[idx]
        keep = sdf > -self.trunc
        idx, sdf, d = idx[keep], sdf[keep], d[keep]
        val = np.minimum(1.0, sdf / self.trunc)
        # Temporal consistency: compare with the surface already fused at these voxels.
        wq = confidence * np.ones_like(val) / np.maximum(d, 0.3)
        known = self.weight[idx] > 2.0
        dis = np.abs(val - self.tsdf[idx])
        agree = np.exp(-(dis ** 2) / (2 * 0.5 ** 2))
        wq = np.where(known, wq * agree, wq)
        self.rejected += int((known & (agree < 0.3)).sum())
        self.fused += len(idx)
        W = self.weight[idx]
        self.tsdf[idx] = (self.tsdf[idx] * W + val * wq) / (W + wq)
        col = bgr[v[idx], u[idx]][:, ::-1].astype(np.float32)
        self.color[idx] = (self.color[idx] * W[:, None] + col * wq[:, None]) / (W + wq)[:, None]
        self.weight[idx] = np.minimum(W + wq, 50.0)

    def surface(self, min_weight: float = 1.0) -> Tuple[np.ndarray, np.ndarray]:
        """Points on the zero crossings between neighbouring voxels (with colour)."""
        T = self.tsdf.reshape(self.dims)
        Wt = self.weight.reshape(self.dims)
        C = self.color.reshape(*self.dims, 3)
        pts, cols = [], []
        for ax in range(3):
            a = [slice(None)] * 3
            b = [slice(None)] * 3
            a[ax] = slice(0, -1)
            b[ax] = slice(1, None)
            ta, tb = T[tuple(a)], T[tuple(b)]
            m = (np.sign(ta) != np.sign(tb)) & (Wt[tuple(a)] >= min_weight) & (Wt[tuple(b)] >= min_weight) & \
                (np.abs(ta) < 1) & (np.abs(tb) < 1)
            ii = np.argwhere(m)
            if not len(ii):
                continue
            fa, fb = ta[m], tb[m]
            s = fa / (fa - fb)
            p = (ii + 0.5).astype(np.float64)
            p[:, ax] += s
            pts.append(p * self.voxel + self.lo)
            cols.append(C[tuple(a)][m])
        if not pts:
            return np.zeros((0, 3)), np.zeros((0, 3), np.uint8)
        return np.concatenate(pts), np.clip(np.concatenate(cols), 0, 255).astype(np.uint8)

    def occupancy_2d(self, res: float = 0.05, band: Tuple[float, float] = (0.05, 0.45),
                     min_weight: float = 1.0) -> Dict[str, object]:
        """Robot view of the room: 0 unknown, 1 free, 2 occupied (z up, floor at z = 0)."""
        T = self.tsdf.reshape(self.dims)
        Wt = self.weight.reshape(self.dims)
        zc = (np.arange(self.dims[2]) + 0.5) * self.voxel + self.lo[2]
        in_band = (zc >= band[0]) & (zc <= band[1])
        near_floor = np.abs(zc) <= max(self.voxel, 0.05)
        obs = Wt >= min_weight
        occ_col = ((np.abs(T) < 0.5) & obs)[:, :, in_band].any(2)
        empty_band = ((T >= 0.99) & obs)[:, :, in_band].sum(2) >= max(1, in_band.sum() // 2)
        floor_seen = (obs & (np.abs(T) < 0.6))[:, :, near_floor].any(2)
        grid = np.zeros(occ_col.shape, np.uint8)
        grid[empty_band & floor_seen] = 1
        grid[occ_col] = 2
        # resample voxel columns to the requested resolution
        k = self.voxel / res
        if abs(k - 1) > 1e-3:
            import cv2
            grid = cv2.resize(grid, (int(round(grid.shape[1] * k)), int(round(grid.shape[0] * k))), interpolation=cv2.INTER_NEAREST)
        return {"grid_xy": grid, "origin": [float(self.lo[0]), float(self.lo[1])], "resolution": res,
                "layout": "grid_xy[ix, iy]: first index = x"}
