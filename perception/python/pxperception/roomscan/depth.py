"""Reconstruction B: monocular depth prediction (Depth Anything V2 Small, ONNX, run with OpenCV DNN).

The model predicts RELATIVE inverse depth. Each keyframe's prediction is converted to metres by
fitting  1/z = a * d + b  to the triangulated points of reconstruction A that the keyframe sees
(robust, iteratively reweighted). Keyframes whose fit is poor get low confidence or are skipped:
a model estimate is never treated as a measured distance.

Model: perception/data/models/depth_anything_v2_small.onnx (Apache-2.0, ~99 MB; fetched by
`python3 -m pxperception fetch-models`). Phones run the same model through Core ML (Apple
publishes a Core ML build) or LiteRT/ONNX Runtime on Android.
"""
from __future__ import annotations

from pathlib import Path
from typing import Dict, Optional, Tuple

import cv2
import numpy as np

MODEL_DIR = Path(__file__).resolve().parents[3] / "data" / "models"
MODEL_PATH = MODEL_DIR / "depth_anything_v2_small.onnx"
MODEL_URL = "https://huggingface.co/onnx-community/depth-anything-v2-small/resolve/main/onnx/model.onnx"
INPUT = 518
MEAN = np.array([0.485, 0.456, 0.406], np.float32)
STD = np.array([0.229, 0.224, 0.225], np.float32)


class DepthModel:
    def __init__(self, path: Path = MODEL_PATH):
        if not path.exists():
            raise FileNotFoundError(f"{path} missing: run `perception/px fetch-models`")
        self.net = cv2.dnn.readNetFromONNX(str(path))
        self.name = "depth_anything_v2_small"

    def predict(self, bgr: np.ndarray) -> np.ndarray:
        """Relative inverse depth (bigger = nearer), same size as the input image."""
        h, w = bgr.shape[:2]
        rgb = cv2.cvtColor(cv2.resize(bgr, (INPUT, INPUT), interpolation=cv2.INTER_CUBIC), cv2.COLOR_BGR2RGB)
        x = ((rgb.astype(np.float32) / 255.0 - MEAN) / STD).transpose(2, 0, 1)[None]
        self.net.setInput(np.ascontiguousarray(x))
        out = self.net.forward().reshape(INPUT, INPUT)
        return cv2.resize(out, (w, h), interpolation=cv2.INTER_LINEAR)


def fit_metric(disp: np.ndarray, uv: np.ndarray, z: np.ndarray) -> Optional[Dict[str, float]]:
    """Robust fit of 1/z = a*d + b on sparse metric depths. Returns a, b, rel_err, n."""
    if len(z) < 25:
        return None
    d = disp[np.clip(uv[:, 1].astype(int), 0, disp.shape[0] - 1), np.clip(uv[:, 0].astype(int), 0, disp.shape[1] - 1)]
    inv = 1.0 / np.maximum(z, 1e-3)
    w = np.ones_like(inv)
    a = b = 0.0
    for _ in range(8):
        A = np.stack([d, np.ones_like(d)], 1) * w[:, None]
        sol, *_ = np.linalg.lstsq(A, inv * w, rcond=None)
        a, b = sol
        r = (a * d + b) - inv
        s = 1.4826 * np.median(np.abs(r)) + 1e-6
        w = 1.0 / np.maximum(1.0, np.abs(r) / (2.0 * s))  # Huber-like
    if a <= 0:
        return None
    pred = 1.0 / np.maximum(a * d + b, 1e-3)
    rel = np.abs(pred - z) / z
    return {"a": float(a), "b": float(b), "rel_err": float(np.median(rel)), "n": int(len(z))}


def metric_depth(disp: np.ndarray, fit: Dict[str, float], max_depth: float = 10.0) -> np.ndarray:
    inv = fit["a"] * disp + fit["b"]
    z = np.where(inv > 1.0 / max_depth, 1.0 / np.maximum(inv, 1e-6), 0.0).astype(np.float32)
    # flying pixels at depth edges: drop where neighbours disagree strongly
    gx = np.abs(cv2.Sobel(z, cv2.CV_32F, 1, 0, ksize=3))
    gy = np.abs(cv2.Sobel(z, cv2.CV_32F, 0, 1, ksize=3))
    z[(gx + gy) > 0.6 * np.maximum(z, 0.1)] = 0.0
    return z


def backproject(z: np.ndarray, K: np.ndarray, R: np.ndarray, t: np.ndarray, bgr: np.ndarray,
                step: int = 4) -> Tuple[np.ndarray, np.ndarray]:
    h, w = z.shape
    vs, us = np.mgrid[0:h:step, 0:w:step]
    zz = z[vs, us]
    ok = zz > 0
    us, vs, zz = us[ok], vs[ok], zz[ok]
    Xc = np.stack([(us - K[0, 2]) / K[0, 0] * zz, (vs - K[1, 2]) / K[1, 1] * zz, zz], 1)
    Xw = (Xc - t) @ R          # R^T (Xc - t)
    rgb = bgr[vs, us][:, ::-1]
    return Xw, rgb
