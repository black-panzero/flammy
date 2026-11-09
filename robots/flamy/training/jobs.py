"""Flamy training jobs for Perceptx Studio (protocol/WORKSPACE_CONTRACT.md "training/jobs.py").

Studio imports this file only to list the jobs; they run in a subprocess (perceptx_studio.train_worker)
with this folder on sys.path. Heavy imports stay inside run functions. Thin wrappers over api.run_job,
which is also usable on its own: `python3 robots/flamy/training/api.py lqr`.
"""
from __future__ import annotations

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))


def _api():
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import api  # noqa: E402  (robots/flamy/training/api.py)
    return api


def _runner(kind):
    def run(config, progress_cb):
        return _api().run_job(kind, dict(config or {}), progress_cb)
    return run


JOBS = {
    "lqr": {
        "title": "LQR synthesis",
        "description": "Linearise the MuJoCo model about upright and solve a discrete LQR for the balance "
                       "and speed gains (seed for the gain search). ~5 s.",
        "config": {"phone_g": 174.0},
        "run": _runner("lqr"),
    },
    "cem_gains": {
        "title": "Gain search (CEM)",
        "description": "Cross-entropy search over the balance/speed/yaw gains on randomised 16 s episodes "
                       "(pushes, phone mass, friction). Writes tuned_params.json. ~2 min on 4 cores.",
        "config": {"iters": 6, "pop": 16, "episodes": 3, "time_budget_s": 150.0, "seed": 0, "save": True},
        "run": _runner("cem_gains"),
    },
    "eval": {
        "title": "Acceptance eval",
        "description": "Stand, push, speed tracking and turning, with nominal / light / heavy phone. "
                       "Uses tuned_params.json unless protocol_defaults is set. ~15 s.",
        "config": {"plots": False, "protocol_defaults": False},
        "run": _runner("eval"),
    },
}
