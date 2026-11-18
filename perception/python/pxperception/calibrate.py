"""Chessboard calibration for a PC / USB / Pi camera: move a printed chessboard around in view.

Writes camera.yaml: {width, height, fx, fy, cx, cy, dist, rms}. Pass it to `serve --calibration`.
"""
from __future__ import annotations

import time

import numpy as np


def calibrate_camera(device: str, board: str, square: float, out: str, views: int = 15) -> int:
    import cv2
    import yaml

    cols, rows = (int(v) for v in board.lower().split("x"))
    objp = np.zeros((rows * cols, 3), np.float32)
    objp[:, :2] = np.mgrid[0:cols, 0:rows].T.reshape(-1, 2) * square
    cap = cv2.VideoCapture(int(device) if device.isdigit() else device)
    if not cap.isOpened():
        print(f"cannot open camera {device}")
        return 1
    obj, img, last, last_c = [], [], 0.0, None
    size = None
    print(f"show a {cols}x{rows} (inner corners) chessboard; tilt and move it between captures")
    while len(img) < views:
        ok, frame = cap.read()
        if not ok:
            time.sleep(0.02)
            continue
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        size = gray.shape[::-1]
        found, corners = cv2.findChessboardCorners(gray, (cols, rows), cv2.CALIB_CB_FAST_CHECK)
        if not found or time.monotonic() - last < 1.0:
            continue
        if last_c is not None and np.linalg.norm(corners.mean(0) - last_c.mean(0)) < 25:
            continue  # same view: move the board
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
                                   (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 1e-3))
        obj.append(objp)
        img.append(corners)
        last, last_c = time.monotonic(), corners
        print(f"  view {len(img)}/{views}")
    cap.release()
    rms, K, dist, _, _ = cv2.calibrateCamera(obj, img, size, None, None)
    data = {"width": int(size[0]), "height": int(size[1]), "fx": float(K[0, 0]), "fy": float(K[1, 1]),
            "cx": float(K[0, 2]), "cy": float(K[1, 2]), "dist": [float(v) for v in dist.ravel()], "rms": float(rms)}
    with open(out, "w") as f:
        yaml.safe_dump(data, f)
    print(f"wrote {out}: rms {rms:.3f} px, fx {K[0, 0]:.1f}")
    return 0
