"""Metrics. The evaluator is the only code that reads truth (simulator pose, surveyed or
overhead reference); it never feeds anything back into the engine."""
from __future__ import annotations

import math
from typing import Dict, List, Sequence, Tuple

import numpy as np


def align_se2(est: np.ndarray, ref: np.ndarray) -> Tuple[np.ndarray, Tuple[float, float, float]]:
    """Rigid 2D alignment (no scale: monocular-on-the-floor odometry is metric, so scale error
    must show up in the metric instead of being aligned away). est, ref: N x 2."""
    me, mr = est.mean(0), ref.mean(0)
    A, B = est - me, ref - mr
    s = (A[:, 0] * B[:, 1] - A[:, 1] * B[:, 0]).sum()
    c = (A * B).sum()
    th = math.atan2(s, c)
    R = np.array([[math.cos(th), -math.sin(th)], [math.sin(th), math.cos(th)]])
    t = mr - R @ me
    return est @ R.T + t, (float(t[0]), float(t[1]), th)


def trajectory_metrics(est: Sequence[Sequence[float]], ref: Sequence[Sequence[float]]) -> Dict[str, float]:
    """est, ref: matched [x, y, yaw] rows. ATE after SE2 alignment, RPE per metre travelled,
    and the scale ratio (estimated path length / true path length)."""
    E, Rf = np.asarray(est, float), np.asarray(ref, float)
    if len(E) < 3:
        return {"samples": len(E)}
    aligned, _ = align_se2(E[:, :2], Rf[:, :2])
    err = np.linalg.norm(aligned - Rf[:, :2], axis=1)
    seg_true = np.linalg.norm(np.diff(Rf[:, :2], axis=0), axis=1)
    seg_est = np.linalg.norm(np.diff(E[:, :2], axis=0), axis=1)
    length = float(seg_true.sum())
    # RPE: relative pose error over ~1 m windows.
    cum = np.concatenate([[0], np.cumsum(seg_true)])
    rpe = []
    j = 0
    for i in range(len(Rf)):
        while j < len(Rf) and cum[j] - cum[i] < 1.0:
            j += 1
        if j >= len(Rf):
            break
        dt = Rf[j, :2] - Rf[i, :2]
        de = E[j, :2] - E[i, :2]
        # compare in each one's own heading frame
        ct, st_ = math.cos(-Rf[i, 2]), math.sin(-Rf[i, 2])
        ce, se = math.cos(-E[i, 2]), math.sin(-E[i, 2])
        lt = np.array([ct * dt[0] - st_ * dt[1], st_ * dt[0] + ct * dt[1]])
        le = np.array([ce * de[0] - se * de[1], se * de[0] + ce * de[1]])
        rpe.append(float(np.linalg.norm(lt - le)))
    end_drift = float(np.linalg.norm(E[-1, :2] - Rf[-1, :2] - (E[0, :2] - Rf[0, :2])))
    return {
        "samples": int(len(E)),
        "path_length_m": round(length, 3),
        "ate_rmse_m": round(float(np.sqrt((err ** 2).mean())), 4),
        "ate_max_m": round(float(err.max()), 4),
        "rpe_per_m_mean": round(float(np.mean(rpe)), 4) if rpe else None,
        "scale_ratio": round(float(seg_est.sum() / length), 4) if length > 0 else None,
        "end_drift_unaligned_m": round(end_drift, 4),
    }


def map_metrics(grid: np.ndarray, info: Dict, truth: np.ndarray, truth_origin: Tuple[float, float],
                res: float, align: Tuple[float, float, float] = (0.0, 0.0, 0.0)) -> Dict[str, float]:
    """Compare the engine occupancy (0 unknown, 1 free, 2 occ, 3 dyn) with the truth raster.
    `align` maps engine-map coordinates into truth/world coordinates (x, y, theta).

    obstacle_false_free_rate: engine FREE cells whose centre lies inside a true obstacle footprint
    (the safety-critical error). Occupied precision allows one cell of slack (boundary quantisation).
    """
    ox, oy = info["origin"]
    h, w = grid.shape
    tx, ty, th = align
    c, s = math.cos(th), math.sin(th)
    ys, xs = np.mgrid[0:h, 0:w]
    ex = ox + (xs + 0.5) * info["resolution"]
    ey = oy + (ys + 0.5) * info["resolution"]
    wx, wy = c * ex - s * ey + tx, s * ex + c * ey + ty
    ix = np.floor((wx - truth_origin[0]) / res).astype(int)
    iy = np.floor((wy - truth_origin[1]) / res).astype(int)
    inside = (ix >= 0) & (iy >= 0) & (ix < truth.shape[1]) & (iy < truth.shape[0])
    tv = np.full(grid.shape, -1, int)
    tv[inside] = truth[iy[inside], ix[inside]]
    # one-cell dilation of the truth obstacles for the occupied check
    dil = truth.copy()
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (-1, -1), (1, -1), (-1, 1)):
        dil = np.maximum(dil, np.roll(np.roll(truth, dy, 0), dx, 1))
    tdil = np.full(grid.shape, -1, int)
    tdil[inside] = dil[iy[inside], ix[inside]]
    free = (grid == 1) & inside
    occ = (grid == 2) & inside
    n_free, n_occ = int(free.sum()), int(occ.sum())
    true_free_total = int((truth == 0).sum())
    return {
        "free_cells": n_free,
        "occupied_cells": n_occ,
        "obstacle_false_free_rate": round(float(((tv == 1) & free).sum() / max(1, n_free)), 4),
        "free_precision": round(float(((tv == 0) & free).sum() / max(1, n_free)), 4),
        "occupied_precision_1cell": round(float(((tdil == 1) & occ).sum() / max(1, n_occ)), 4),
        "explored_area_m2": round(n_free * info["resolution"] ** 2, 3),
        "free_coverage": round(float(((tv == 0) & free).sum() / max(1, true_free_total)), 4),
    }
