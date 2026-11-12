"""Flamy 3 · MagSafe training jobs: Flamy 1's jobs (robots/flamy_dc/training/jobs.py: lqr, eval) pointed at this robot's
model, wheel radius and simulator."""
from __future__ import annotations

import importlib.util
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
ROBOTS = os.path.dirname(PKG)
STUDIO = os.path.join(os.path.dirname(ROBOTS), "studio")

_spec = importlib.util.spec_from_file_location("perceptx_flamy_shell_mag_jobs_base", os.path.join(ROBOTS, "flamy_dc", "training", "jobs.py"))
_base = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_base)
_base.PKG = PKG
_base.FLAT = os.path.join(PKG, "mjcf", "flat.xml")
_base.WHEEL_R = 0.050


def _sim_module():
    if STUDIO not in sys.path:
        sys.path.insert(0, STUDIO)
    from perceptx_studio.sims import import_package_file
    mod = import_package_file("flamy_shell_mag", "sim/flamy_shell_mag_sim.py")
    mod.FlamyDcSim = mod.FlamyShellMagSim          # the base jobs build `FlamyDcSim`
    return mod


_base._sim_module = _sim_module
episode, run_eval, PLAN = _base.episode, _base.run_eval, _base.PLAN


def run_lqr(config, progress_cb):
    out = _base.run_lqr(config, progress_cb)
    out["model"] = "robots/flamy_shell_mag/mjcf/flat.xml"
    return out


JOBS = {
    "lqr": {"title": "LQR balance gains", "description": "Balance gains for this body from its MuJoCo model.",
            "config": {"accel_weight_m_s2": 2.0}, "run": run_lqr},
    "eval": {"title": "Evaluation", "description": "Stand, push and drive episodes in the simulator (no encoders, like the robot).",
             "config": {}, "run": run_eval},
}
