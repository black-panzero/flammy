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


def _skillpack():
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import skillpack  # noqa: E402  (robots/flamy/training/skillpack.py)
    return skillpack


def _job_id(config, kind):
    """Studio's job id when it passes one (config job_id or env PERCEPTX_JOB_ID), else a timestamp id."""
    return str(config.get("job_id") or os.environ.get("PERCEPTX_JOB_ID") or "") or None


def _train_runner(skill):
    def run(config, progress_cb):
        config = dict(config or {})
        return _skillpack().train_skill(skill, config, progress_cb, job_id=_job_id(config, f"train_{skill}"))
    return run


def _eval_skills(config, progress_cb):
    sp = _skillpack()
    config = dict(config or {})
    skills = config.get("skills") or None
    out = sp.eval_installed(int(config.get("episodes", 20)), int(config.get("workers", 2)), progress_cb, skills)
    return {"skills": out, "summary": {k: {"source": v["source"], "success_pct": sp.pooled(v["eval"])[0]}
                                       for k, v in out.items()}}


def _promote(config, progress_cb):
    config = dict(config or {})
    return _skillpack().promote(str(config["job"]), str(config["name"]), bool(config.get("force", False)))


_SKILL_JOBS = {
    "balance": ("Train balance gains (CMA-ES)", "CMA-ES over kp/kd pitch and kp/ki speed on push recovery and "
                "speed tracking across flat, rough, ramp and step terrain; eval vs the current gains. ~10 min.",
                {"iters": 8, "pop": 8, "episodes": 5}),
    "get_up": ("Train get up (CMA-ES)", "CMA-ES over the get-up controller's handover / swing-up constants on "
               "rest angles 2.5-60 deg, the nose bumper and the unrecoverable nose+guard pose. ~8 min.",
               {"iters": 8, "pop": 8, "episodes": 8}),
    "rest_down": ("Train rest down (CMA-ES)", "CMA-ES over the rest-down touch / lean constants, flat + rough. ~6 min.",
                  {"iters": 8, "pop": 6, "episodes": 6}),
    "catch": ("Train catch (CMA-ES)", "CMA-ES over the fall-catch stand schedule (fast cap, slow rate, wheel hold). ~5 min.",
              {"iters": 8, "pop": 6, "episodes": 6}),
    "turn_left": ("Train turn left (CMA-ES -> MLP)", "CMA-ES over a structured turn controller compiled to a "
                  "2-hidden-layer MLP (policy.h); 30-180 deg turns, flat + rough. ~4 min.", {"iters": 10, "pop": 8}),
    "turn_right": ("Train turn right (CMA-ES -> MLP)", "Like turn left, mirrored. ~4 min.", {"iters": 10, "pop": 8}),
    "drive_straight": ("Train drive straight (CMA-ES)", "CMA-ES over the drive-straight speed / gain, flat + rocks. ~4 min.",
                       {"iters": 8, "pop": 6, "episodes": 4}),
}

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

for _name, (_title, _desc, _cfg) in _SKILL_JOBS.items():
    JOBS[f"train_{_name}"] = {"title": _title, "description": _desc + " Candidate -> training/runs/<job_id>/.",
                              "config": dict(_cfg, eval_episodes=50, seed=0, workers=2, promote=False),
                              "run": _train_runner(_name)}
JOBS["eval_skills"] = {
    "title": "Evaluate skills",
    "description": "Every skill as installed on the robot (package, else built-in) over randomized episodes per "
                   "scenario and terrain. ~6 min at 20 episodes.",
    "config": {"episodes": 20, "workers": 2},
    "run": _eval_skills,
}
JOBS["promote_skill"] = {
    "title": "Promote a skill candidate",
    "description": "Copy training/runs/<job>/<name>/ into skills/<name>/, bump the version, regenerate policy.h "
                   "and the firmware's skills_generated.h. Refuses candidates worse than the baseline.",
    "config": {"job": "", "name": "", "force": False},
    "run": _promote,
}
