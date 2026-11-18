"""Reproducible experiments from a manifest (schema: PerceptX_Experiment_Manifest_Example.yaml).

    python3 -m pxperception experiment perception/experiments/manifests/sim_room01_tour.yaml

Runs mode `mujoco` (the SimRoom) or `replay` (a recorded session) through the engine, writes
<out>/manifest.yaml, metrics.json, report.md, trajectory.csv and the saved world.

Reference isolation: the engine is fed ONLY SensorFrame fields (image, IMU, intrinsics, optional
depth when the input profile declares it). Truth reaches the evaluator through SensorFrame.meta,
which this runner strips before anything touches the engine; `prevent_reference_leakage` makes the
run fail if the manifest declares a reference source as an engine input.
"""
from __future__ import annotations

import json
import math
import resource
import subprocess
import time
from pathlib import Path
from typing import Any, Dict, List

import numpy as np
import yaml

from .core import Engine, TRACK_STATES
from .evaluate import map_metrics, trajectory_metrics

DATA_DIR = Path(__file__).resolve().parents[2] / "data" / "experiments"

# What each input profile lets the engine see. Anything else is evaluator-only.
INPUT_PROFILES = {
    "onboard_rgb_imu": {"gravity", "gyro"},
    "onboard_rgb_gravity": {"gravity"},          # accelerometer only, no gyro
    "onboard_rgb_only": set(),                    # fixed mount pitch from config, no IMU at all
    "onboard_rgbd_imu": {"gravity", "gyro", "depth"},
}
REFERENCE_SOURCES = {"overhead_apriltag", "sim_truth", "survey", "ceiling_camera"}


def git_commit() -> str:
    try:
        return subprocess.run(["git", "rev-parse", "--short", "HEAD"], capture_output=True, text=True,
                              cwd=Path(__file__).parent).stdout.strip() or "unknown"
    except Exception:
        return "unknown"


def check_leakage(m: Dict[str, Any]) -> None:
    exp = m.get("experiment", {})
    profile = exp.get("input_profile", "onboard_rgb_imu")
    if profile not in INPUT_PROFILES:
        raise ValueError(f"unknown input_profile {profile!r}; known: {sorted(INPUT_PROFILES)}")
    if not exp.get("prevent_reference_leakage", True):
        return
    sensors = m.get("sensors") or {}
    for name, s in sensors.items():
        if not isinstance(s, dict):
            continue
        if s.get("role") == "active_sensor" and (s.get("provider") in REFERENCE_SOURCES or name in ("overhead", "truth")):
            if (m.get("release_gate") or {}).get("stop_on_reference_data_used_as_input", True):
                raise RuntimeError(f"reference source {name!r} declared as an engine input while "
                                   f"prevent_reference_leakage is on: this would not be an onboard result")


def engine_config(m: Dict[str, Any], sim) -> Dict[str, Any]:
    mapping = m.get("mapping") or {}
    nav = m.get("navigation") or {}
    robot = m.get("robot") or {}
    return {
        "world_id": m["experiment"]["id"],
        "seed": int(m["experiment"].get("seed", 1)),
        "camera": {"height_m": sim.camera_height if sim else robot.get("camera_height_m", 0.3),
                   "pitch_down_rad": sim.camera_pitch if sim else robot.get("camera_pitch_rad", 0.5)},
        "map": {"resolution_m": mapping.get("resolution_m", 0.05)},
        "robot": {"id": robot.get("robot_package", "flamy_shell"), "radius_m": robot.get("radius_m", 0.12),
                  "max_v": robot.get("max_v", 0.15)},
        "loop": {"enabled": bool((m.get("localization") or {}).get("loop_closure", True))},
        "odometry": {"source": "visual" if (m.get("localization") or {}).get("engine") != "external_vio" else "external"},
        "calibration_id": robot.get("calibration_id", "sim"),
    }


def run_manifest(path: str, out: str | None = None) -> int:
    m = yaml.safe_load(Path(path).read_text())
    exp = m["experiment"]
    check_leakage(m)
    allowed = INPUT_PROFILES[exp.get("input_profile", "onboard_rgb_imu")]
    out_dir = Path(out) if out else DATA_DIR / exp["id"]
    out_dir.mkdir(parents=True, exist_ok=True)
    mode = exp.get("mode", "mujoco")
    nav = m.get("navigation") or {}
    run = m.get("run") or {}
    sim = None
    if mode == "mujoco":
        from .sim import SimRoom, truth_grid
        sim = SimRoom(scene=exp.get("scenario_id", "room01"), seed=int(exp.get("seed", 1)), realtime=False,
                      depth="depth" in allowed, max_frames=int(run.get("max_frames", 2400)),
                      gyro_bias=float(run.get("gyro_bias", 0.004)))
        drive = nav.get("exploration") == "frontier" or nav.get("goal") is not None
        sim.robot_adapter(drive=drive)
        source = sim
    elif mode == "replay":
        from .sources import ReplaySource
        source = ReplaySource(exp["session"])
        drive = False
    else:
        raise ValueError(f"mode {mode!r} not runnable here (physical runs use `serve --record`)")

    eng = Engine(engine_config(m, sim))
    if sim and drive:
        if nav.get("exploration") == "frontier":
            eng.set_goal({"goal_type": "explore_frontier"})
        elif nav.get("goal"):
            eng.set_goal({"goal_type": "navigate_to_pose", **nav["goal"]})

    est: List[List[float]] = []
    ref: List[List[float]] = []
    states: Dict[str, int] = {}
    first_ref = None
    nav_states: Dict[str, int] = {}
    t0 = time.monotonic()
    frames = 0
    frame_ms = []
    final_nav = "idle"
    for f in source.frames():
        truth = f.meta.pop("truth", None)          # evaluator only
        f.meta.clear()
        if f.depth is not None and "depth" in allowed:
            eng.set_depth(f.depth, f.fx, f.fy, f.cx, f.cy, "sim_depth")
        st = eng.process(f.gray, f.t_ns, f.fx, f.fy, f.cx, f.cy,
                         gravity=f.gravity if "gravity" in allowed else None,
                         gyro=f.gyro if "gyro" in allowed else None,
                         camera_height=f.camera_height if "gravity" in allowed else 0.0, chroma_uv=f.uv)
        frames += 1
        name = TRACK_STATES[st] if 0 <= st < len(TRACK_STATES) else str(st)
        states[name] = states.get(name, 0) + 1
        cmd = eng.nav_command(f.t_ns)
        nav_states[cmd["status"]] = nav_states.get(cmd["status"], 0) + 1
        final_nav = cmd["status"]
        if sim:
            sim_adapter_cmd(sim, cmd)
        if truth is not None and name == "tracking":
            if first_ref is None:
                first_ref = (truth["x"], truth["y"], truth["yaw"])
            p = eng.json("pose")
            est.append([p["x"], p["y"], p["yaw"]])
            ref.append([truth["x"], truth["y"], truth["yaw"]])
        if drive and final_nav == "explored":
            break
    wall = time.monotonic() - t0
    status = eng.json("status")
    metrics: Dict[str, Any] = {
        "experiment_id": exp["id"], "git_commit": git_commit(), "mode": mode,
        "input_profile": exp.get("input_profile"), "frames": frames,
        "tracking_availability": round(states.get("tracking", 0) / max(1, frames), 4),
        "tracking_states": states, "navigation_states": nav_states, "final_navigation": final_nav,
        "keyframes": status["keyframes"], "loop_closures": status["loop_closures"],
        "frame_ms_avg": status["frame_ms_avg"], "wall_s": round(wall, 2),
        "memory_peak_mb": round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1),
    }
    if ref:
        # Engine map frame == the robot pose at the first keyframe; express truth in that frame.
        x0, y0, th0 = first_ref
        c, s = math.cos(-th0), math.sin(-th0)
        ref_local = [[c * (x - x0) - s * (y - y0), s * (x - x0) + c * (y - y0), math.atan2(math.sin(t - th0), math.cos(t - th0))]
                     for x, y, t in ref]
        metrics["trajectory"] = trajectory_metrics(est, ref_local)
        np.savetxt(out_dir / "trajectory.csv", np.hstack([np.asarray(est), np.asarray(ref_local)]), delimiter=",",
                   header="est_x,est_y,est_yaw,ref_x,ref_y,ref_yaw", comments="")
    if sim:
        from .sim import truth_grid
        grid, info = eng.grid()
        res = info["resolution"]
        tg, torigin = truth_grid(sim.scene, res)
        metrics["map"] = map_metrics(grid, info, tg, torigin, res, align=first_ref or (0, 0, 0))
        metrics["collisions"] = sim.collisions
        metrics["route_success"] = final_nav in ("explored", "reached") if drive else None
    eng.save(out_dir / "world")
    (out_dir / "manifest.yaml").write_text(yaml.safe_dump(m, sort_keys=False))
    (out_dir / "metrics.json").write_text(json.dumps(metrics, indent=2))
    (out_dir / "report.md").write_text(report(m, metrics))
    print(json.dumps(metrics, indent=2))
    print(f"results: {out_dir}")
    gates = m.get("release_gate") or {}
    if gates.get("zero_collision_regression") and metrics.get("collisions"):
        print("GATE FAILED: collisions in a zero-collision regression run")
        return 2
    return 0


def sim_adapter_cmd(sim, cmd: Dict[str, Any]) -> None:
    if sim.mode == "drive":
        sim.cmd = (cmd["v"], cmd["w"], sim.t, cmd["ttl_ms"] / 1000.0)


def report(m: Dict[str, Any], r: Dict[str, Any]) -> str:
    lines = [f"# Experiment {r['experiment_id']}", "", m["experiment"].get("description", ""), "",
             f"- commit `{r['git_commit']}`, mode `{r['mode']}`, input profile `{r['input_profile']}`",
             f"- frames {r['frames']}, tracking availability {r['tracking_availability']:.1%}, "
             f"keyframes {r['keyframes']}, loop closures {r['loop_closures']}",
             f"- engine time {r['frame_ms_avg']:.1f} ms/frame (this host), peak memory {r['memory_peak_mb']} MB", ""]
    if "trajectory" in r:
        t = r["trajectory"]
        lines += ["## Localisation (vs simulator truth, evaluator only)", "",
                  f"| path | ATE RMSE | ATE max | RPE / m | scale | end drift |", "|---|---|---|---|---|---|",
                  f"| {t.get('path_length_m')} m | {t.get('ate_rmse_m')} m | {t.get('ate_max_m')} m | {t.get('rpe_per_m_mean')} m "
                  f"| {t.get('scale_ratio')} | {t.get('end_drift_unaligned_m')} m |", ""]
    if "map" in r:
        mm = r["map"]
        lines += ["## Map (vs scene geometry)", "",
                  "| free cells | obstacle false-free rate | free precision | occupied precision (±1 cell) | free coverage |",
                  "|---|---|---|---|---|",
                  f"| {mm['free_cells']} | {mm['obstacle_false_free_rate']:.2%} | {mm['free_precision']:.2%} | "
                  f"{mm['occupied_precision_1cell']:.2%} | {mm['free_coverage']:.2%} |", ""]
    if r.get("collisions") is not None:
        lines += [f"Collisions: {r['collisions']} · navigation end state: `{r['final_navigation']}`", ""]
    lines += ["These are simulator measurements on one scene and seed, not claims about physical performance."]
    return "\n".join(lines) + "\n"
