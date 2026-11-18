"""PerceptX Perception tests (Python side). Run: python3 -m pytest perception/tests -q
The C++ core has its own tests: perception/core/tests/test_core.cpp."""
import math
import os
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "python"))
os.environ.setdefault("MUJOCO_GL", "egl")

from pxperception.core import Engine  # noqa: E402
from pxperception.evaluate import align_se2, map_metrics, trajectory_metrics  # noqa: E402
from pxperception.experiment import check_leakage  # noqa: E402


def test_engine_contract_views():
    e = Engine({"camera": {"height_m": 0.3}})
    for view in ("pose", "status", "delta", "snapshot", "path", "frontiers", "places", "keyframes", "world", "frame"):
        assert isinstance(e.json(view), dict)
    assert e.json("status")["tracking_state"] == "initializing"
    assert e.set_goal({"goal_type": "navigate_to_place", "place": "kitchen"}) < 0   # never invent a destination
    cmd = e.nav_command(1)
    assert cmd["v"] == 0 and cmd["w"] == 0


def test_bad_config_rejected():
    with pytest.raises(ValueError):
        Engine("{not json")  # type: ignore[arg-type]


def test_leakage_guard():
    m = {"experiment": {"id": "x", "input_profile": "onboard_rgb_imu", "prevent_reference_leakage": True},
         "sensors": {"overhead": {"provider": "ceiling_camera", "role": "active_sensor"}}}
    with pytest.raises(RuntimeError):
        check_leakage(m)
    m["sensors"]["overhead"]["role"] = "evaluator_only"
    check_leakage(m)


def test_trajectory_metrics_alignment():
    t = np.linspace(0, 2 * math.pi, 200)
    ref = np.stack([np.cos(t), np.sin(t), t], 1)
    th = 0.3
    est = ref.copy()
    est[:, 0] = math.cos(th) * ref[:, 0] - math.sin(th) * ref[:, 1] + 0.5
    est[:, 1] = math.sin(th) * ref[:, 0] + math.cos(th) * ref[:, 1] - 0.2
    aligned, _ = align_se2(est[:, :2], ref[:, :2])
    assert np.abs(aligned - ref[:, :2]).max() < 1e-9
    m = trajectory_metrics(est, ref)
    assert m["ate_rmse_m"] < 1e-6 and abs(m["scale_ratio"] - 1) < 1e-6


def test_map_metrics_false_free():
    truth = np.zeros((20, 20), np.uint8)
    truth[:, 10] = 1
    grid = np.ones((20, 20), np.uint8)            # claims everything free
    m = map_metrics(grid, {"origin": [0, 0], "resolution": 0.05}, truth, (0, 0), 0.05)
    assert abs(m["obstacle_false_free_rate"] - 0.05) < 1e-9


def test_bundle_adjustment_converges():
    import cv2
    from pxperception.roomscan.ba import bundle_adjust
    rng = np.random.default_rng(0)
    K = np.array([[500, 0, 320], [0, 500, 240], [0, 0, 1.0]])
    X = rng.uniform([-2, -1, 3], [2, 1, 6], (300, 3))
    Rs, ts = [], []
    for i in range(8):
        R = cv2.Rodrigues(np.array([0, 0.05 * i, 0.0]))[0]
        Rs.append(R)
        ts.append(np.array([-0.15 * i, 0, 0.0]))
    ci, pi, uv = [], [], []
    for c in range(8):
        Xc = X @ Rs[c].T + ts[c]
        p = Xc[:, :2] / Xc[:, 2:] * 500 + [320, 240]
        for j in range(len(X)):
            ci.append(c); pi.append(j); uv.append(p[j] + rng.normal(0, 0.3, 2))
    ci, pi, uv = np.array(ci), np.array(pi), np.array(uv)
    Rn = [cv2.Rodrigues(cv2.Rodrigues(R)[0] + rng.normal(0, 0.01, (3, 1)))[0] if i > 1 else R for i, R in enumerate(Rs)]
    tn = [t + (rng.normal(0, 0.03, 3) if i > 1 else 0) for i, t in enumerate(ts)]
    Xn = X + rng.normal(0, 0.05, X.shape)
    _, _, _, info = bundle_adjust(K, Rn, tn, Xn, ci, pi, uv, free_cams=set(range(2, 8)), iterations=30)
    assert info["cost_end"] < 0.05 * info["cost_start"]
    assert info["rms_px"] < 0.6


@pytest.mark.slow
def test_sim_floor_odometry_metric():
    from pxperception.sim import SimRoom
    sim = SimRoom(scene="floor", realtime=False, max_frames=180)
    e = Engine({"camera": {"height_m": sim.camera_height, "pitch_down_rad": sim.camera_pitch}})
    est, ref, first = [], [], None
    for f in sim.frames():
        tr = f.meta.pop("truth")
        st = e.process(f.gray, f.t_ns, f.fx, f.fy, f.cx, f.cy, gravity=f.gravity, gyro=f.gyro,
                       camera_height=f.camera_height, chroma_uv=f.uv)
        if st == 1:
            first = first or (tr["x"], tr["y"], tr["yaw"])
            p = e.json("pose")
            est.append([p["x"], p["y"], p["yaw"]])
            ref.append([tr["x"] - first[0], tr["y"] - first[1], tr["yaw"]])
    assert len(est) > 0.7 * 180   # in-place turns can drop to "limited" briefly (see docs)
    m = trajectory_metrics(est, ref)
    assert m["ate_rmse_m"] < 0.05, m
