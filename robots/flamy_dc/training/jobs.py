"""Flamy 1 (TT DC) training jobs for Perceptx Studio (protocol/WORKSPACE_CONTRACT.md "training/jobs.py").

Studio imports this file only to list the jobs; they run in a subprocess (perceptx_studio.train_worker).
Heavy imports stay inside the run functions.

  lqr    balance gains for this robot's plant: Flamy 2's LQR synthesis (robots/flamy/training/lqr.py) run on
         this package's mjcf/flat.xml with the 33 mm wheel radius.  result["params"] can be applied on Tune.
  eval   stand / push / drive episodes in FlamyDcSim with the current defaults (or the given gains).
         The plant is a duty-driven DC motor with 4 deg of gear play and no encoders: like the real robot, the
         sim balances on the MPU-6050 pitch and pitch rate and takes wheel speed from the command.
"""
from __future__ import annotations

import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                                   # robots/flamy_dc
ROBOTS = os.path.dirname(PKG)
STUDIO = os.path.join(os.path.dirname(ROBOTS), "studio")
FLAT = os.path.join(PKG, "mjcf", "flat.xml")
WHEEL_R = 0.033
GAINS = ("kp_pitch", "kd_pitch", "kp_speed", "ki_speed")


def _lqr_module():
    """A private copy of Flamy 2's lqr.py pointed at this robot's model (Flamy 2's own module is untouched)."""
    path = os.path.join(ROBOTS, "flamy", "training", "lqr.py")
    spec = importlib.util.spec_from_file_location("perceptx_flamy_dc_lqr", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    mod.WHEEL_R = WHEEL_R
    mod.linearize.__defaults__ = (0.0, FLAT)
    return mod


def _sim_module():
    if STUDIO not in sys.path:
        sys.path.insert(0, STUDIO)
    from perceptx_studio.sims import import_package_file
    return import_package_file("flamy_dc", "sim/flamy_dc_sim.py")


def run_lqr(config, progress_cb):
    import numpy as np
    lq = _lqr_module()
    a_max = float(config.get("accel_weight_m_s2", 2.0))       # Bryson limit on the wheel acceleration command
    Q, _ = lq.default_weights()
    lq.default_weights = lambda: (Q, np.array([[1.0 / a_max ** 2]]))
    out = lq.synthesize(progress_cb=progress_cb)
    out["closed_loop_poles_s"] = [[p.real, p.imag] for p in out.get("closed_loop_poles_s", [])]
    out["model"] = "robots/flamy_dc/mjcf/flat.xml"
    return out


def episode(params=None, seconds=10.0, push_n=0.0, v=0.0, seed=0, **plant):
    """One balancing episode; returns ok, time survived, pitch rms / max (deg) after 1.5 s, final x (m)."""
    import numpy as np
    dc = _sim_module()
    from perceptx_studio import protocol as P
    fl = dc._flamy
    s = dc.FlamyDcSim(mjcf_path=FLAT, params=dict(params or {}, **plant), seed=seed)
    s.start_balancing(P.SRC_STUDIO)
    t0, pushed, pitch, x = s.time, False, [], 0.0
    for i in range(int(seconds / 0.01)):
        if i % 10 == 0:
            s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), P.SRC_STUDIO)
            if v and s.time - t0 > 3.0:
                s.handle(P.DRIVE, P.drive(v * 1000, 0, 300), P.SRC_STUDIO)
        if push_n and not pushed and s.time - t0 > 4.0:
            s.push(push_n, 0.2); pushed = True
        s.step(0.01)
        g = s.ground_truth(); pitch.append(g["pitch_deg"]); x = g["x"]
        if s.fsm != fl.S_BALANCING:
            return dict(ok=False, survived_s=round(s.time - t0, 2), pitch_rms_deg=None, pitch_max_deg=None, x_m=round(x, 3))
    p = np.array(pitch[150:])
    return dict(ok=True, survived_s=seconds, pitch_rms_deg=round(float(np.sqrt(np.mean(p ** 2))), 3),
                pitch_max_deg=round(float(np.abs(p).max()), 2), x_m=round(x, 3))


PLAN = [("stand 10 s", {}), ("push 0.5 N", dict(push_n=0.5)), ("push 1 N", dict(push_n=1.0)), ("push 1.5 N", dict(push_n=1.5)),
        ("push -1.5 N", dict(push_n=-1.5)), ("push 2 N (margin)", dict(push_n=2.0)), ("drive 0.15 m/s", dict(v=0.15)),
        ("drive 0.25 m/s", dict(v=0.25)), ("drive -0.25 m/s", dict(v=-0.25)), ("drive 0.35 m/s", dict(v=0.35)),
        ("weak motors (0.6 kgf.cm), 8 deg play", dict(stall_torque_nm=0.6 * 0.0980665, backlash_deg=8.0, push_n=1.0))]


def run_eval(config, progress_cb):
    params = {k: float(config[k]) for k in GAINS if config.get(k) not in (None, "")}
    rows = []
    for i, (name, kw) in enumerate(PLAN):
        r = episode(params, **kw); r["scenario"] = name; rows.append(r)
        progress_cb((i + 1) / len(PLAN), {"scenario": name, "ok": r["ok"]})
    return dict(passed=sum(r["ok"] for r in rows), total=len(rows), scenarios=rows, params=params or None,
                note="DC motor model with 4 deg gear play, no encoders: pitch from the MPU-6050, wheel speed from the command")


JOBS = {
    "lqr": {"title": "LQR balance gains", "description": "Balance gains for the TT DC plant from its MuJoCo model.",
            "config": {"accel_weight_m_s2": 2.0}, "run": run_lqr},
    "eval": {"title": "Evaluation", "description": "Stand, push and drive episodes in the simulator (no encoders, like the robot).",
             "config": {}, "run": run_eval},
}
