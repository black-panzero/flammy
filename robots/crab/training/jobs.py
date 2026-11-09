"""Crab training jobs for Perceptx Studio (protocol/WORKSPACE_CONTRACT.md "training/jobs.py").

Studio imports this file only to list the jobs; they run in a subprocess (perceptx_studio.train_worker).
Heavy imports (MuJoCo, the sim) stay inside run functions.

  eval         crab_eval scenarios (forward, crab-walk, turn, rough, push) for one gait or all three
  gait_search  CEM over step_height_mm, stride_mm and cycle_s for one gait, scored with the crab_eval
               metrics (speed tracking, attitude, foot slip, height ripple, falls) on short forward +
               crab-walk runs. Default budget (6 generations x 8 candidates) runs in ~1.5 min.
"""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
GAIT_NAMES = ["tripod", "ripple", "wave"]
GAIT_KEYS = ("step_height_mm", "stride_mm", "cycle_s", "body_height_mm")
# search space (inside the robot.yaml param limits; extremes there are not useful gaits)
SPACE = {"step_height_mm": (15.0, 60.0), "stride_mm": (25.0, 100.0), "cycle_s": (0.5, 2.0)}


def _ev():
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import crab_eval  # noqa: E402  (robots/crab/training/crab_eval.py)
    return crab_eval


def _gait_ids(E, name):
    ids = {v[0]: k for k, v in E.GAITS.items()}
    if name == "all":
        return list(ids.values())
    if name not in ids:
        raise ValueError(f"unknown gait {name!r} (use {', '.join(ids)} or all)")
    return [ids[name]]


def _params(config):
    return {k: float(config[k]) for k in GAIT_KEYS if config.get(k) is not None}


def _clean(m):
    out = {}
    for k, v in m.items():
        if isinstance(v, float):
            v = None if not math.isfinite(v) else round(v, 4)
        elif hasattr(v, "item"):
            v = v.item()
        out[k] = v
    return out


def run_eval(config, progress_cb):
    E = _ev()
    params = _params(config)
    gaits = _gait_ids(E, str(config.get("gait", "tripod")))
    scen = E.SCENARIOS if config.get("scenario", "all") == "all" else \
        [s for s in E.SCENARIOS if s[0] == config["scenario"]]
    if not scen:
        raise ValueError(f"unknown scenario {config.get('scenario')!r}")
    rows, total = [], len(gaits) * len(scen)
    for g in gaits:
        for name, kw in scen:
            m, _ = E.run_scenario(name, g, params, **kw)
            rows.append(_clean(m))
            progress_cb(len(rows) / total, {"gait": m["gait"], "scenario": name, "fell": bool(m["fell"]),
                                            "done": len(rows)})
    ok = [not r["fell"] and r["stood_up"] for r in rows]
    return {"params": params, "rows": rows, "all_pass": all(ok), "passed": sum(ok), "total": len(rows)}


def score(rows):
    """Lower is better. Speed tracking error dominates; falls are fatal; slip/attitude/ripple break ties."""
    c = 0.0
    for r in rows:
        if r["fell"] or not r["stood_up"]:
            c += 100.0
            continue
        trk = r.get("track_pct")
        trk = 0.0 if trk is None or trk != trk else trk
        c += abs(100.0 - trk) / 10.0                 # 10 % tracking error = 1
        c += (r.get("att_rms_deg") or 0.0) / 1.0     # 1 deg rms = 1
        c += (r.get("slip_mm_s") or 0.0) / 20.0      # 20 mm/s foot slip = 1
        c += (r.get("height_std_mm") or 0.0) / 5.0   # 5 mm height ripple = 1
    return c / max(len(rows), 1)


def _evaluate(E, gait, params, speed, T):
    rows = []
    for name, cmd in (("forward", (speed, 0.0, 0.0)), ("crab-walk", (0.0, speed, 0.0))):
        m, _ = E.run_scenario(name, gait, params, cmd=cmd, T=T)
        rows.append(_clean(m))
    return score(rows), rows


def run_gait_search(config, progress_cb):
    import numpy as np
    E = _ev()
    gait = _gait_ids(E, str(config.get("gait", "tripod")))[0]
    gens, pop = max(1, int(config.get("generations", 6))), max(2, int(config.get("population", 8)))
    speed = float(config.get("speed_m_s", 0.10))
    T = float(config.get("episode_s", 5.0))
    rng = np.random.default_rng(int(config.get("seed", 0)))
    keys = list(SPACE)
    lo = np.array([SPACE[k][0] for k in keys])
    hi = np.array([SPACE[k][1] for k in keys])
    base = {name: float(d) for name, d, _lo, _hi in E._sim.PARAMS.values()}   # robot.yaml defaults
    start = np.array([float(config.get(k, base.get(k, (SPACE[k][0] + SPACE[k][1]) / 2))) for k in keys])
    mu, sigma = np.clip(start, lo, hi), (hi - lo) / 4.0
    n_elite = max(1, pop // 4)
    total, k = gens * pop + 1, 0

    def to_params(x):
        return {key: round(float(v), 3) for key, v in zip(keys, np.clip(x, lo, hi))}

    best_p = to_params(mu)
    best_c, best_rows = _evaluate(E, gait, best_p, speed, T)
    baseline = {"params": best_p, "cost": round(best_c, 4)}
    k += 1
    progress_cb(k / total, {"generation": 0, "best_cost": round(best_c, 4), **best_p})
    history = []
    for gen in range(1, gens + 1):
        xs = np.clip(mu + sigma * rng.standard_normal((pop, len(keys))), lo, hi)
        costs = []
        for x in xs:
            c, rows = _evaluate(E, gait, to_params(x), speed, T)
            costs.append(c)
            if c < best_c:
                best_c, best_p, best_rows = c, to_params(x), rows
            k += 1
            progress_cb(k / total, {"generation": gen, "best_cost": round(best_c, 4), **best_p})
        elite = xs[np.argsort(costs)[:n_elite]]
        mu = 0.3 * mu + 0.7 * elite.mean(axis=0)
        sigma = np.maximum(0.6 * sigma + 0.4 * elite.std(axis=0), (hi - lo) * 0.02)
        history.append({"generation": gen, "best_cost": round(best_c, 4), "mean_cost": round(float(np.mean(costs)), 4),
                        "mu": to_params(mu)})
    return {"gait": E.GAITS[gait][0], "params": best_p, "cost": round(best_c, 4), "baseline": baseline,
            "improvement": round(baseline["cost"] - best_c, 4), "rows": best_rows, "history": history,
            "speed_m_s": speed, "episode_s": T}


JOBS = {
    "eval": {
        "title": "Gait eval",
        "description": "crab_eval scenarios (forward, crab-walk, turn, rough forward, 3 N pushes) with the "
                       "current gait params. One gait ~8 s, all three ~25 s.",
        "config": {"gait": "tripod", "scenario": "all", "step_height_mm": 35, "stride_mm": 60, "cycle_s": 0.9,
                   "body_height_mm": 110},
        "options": {"gait": GAIT_NAMES + ["all"],
                    "scenario": ["all", "forward 0.1 m/s", "crab-walk 0.1 m/s", "turn 0.5 rad/s",
                                 "rough forward 0.1", "push 3 N standing"]},
        "run": run_eval,
    },
    "gait_search": {
        "title": "Gait search",
        "description": "CEM over step height, stride and cycle time for one gait, scored on forward and "
                       "crab-walk runs (tracking, attitude, foot slip, height ripple, falls). ~1.5 min.",
        "config": {"gait": "tripod", "generations": 6, "population": 8, "speed_m_s": 0.1, "episode_s": 5.0,
                   "seed": 0},
        "options": {"gait": GAIT_NAMES},
        "run": run_gait_search,
    },
}
