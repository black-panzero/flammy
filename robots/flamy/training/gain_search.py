"""Cross-entropy search over the FWP1 balance params in MuJoCo with domain randomisation.

    python3 robots/flamy/training/gain_search.py [--iters 6] [--pop 16] [--episodes 3] [--workers N]

Randomised per episode (FlamySim.reset(randomize=True)): phone mass +-40 g, CoM height +-15 mm,
CoM x +-3 mm, rotor lag 1-6 ms, extra latency 0-6 ms, pull-out torque 0.30-0.45 N m, IMU noise x0.5-2, gyro bias
+-0.3 deg/s, tire friction 0.5-1.2, initial tilt +-2 deg.
Score (lower is better) per episode: falls, standing pitch std, 3 N push excursion + settle time,
0.3 m/s tracking error, a_cmd jitter (stepper-friendliness).  See scenarios.search_episode.
Writes robots/flamy/training/results/cem_result.json and tuned_params.json ({name: value}).
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from typing import Callable, Dict, Optional

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenarios as S  # noqa: E402

RESULTS = os.path.join(HERE, "results")
# name: (lo, hi) in param units; searched in log space
SPACE = {
    "kp_pitch": (0.2, 4.0),
    "kd_pitch": (0.01, 0.4),
    "kp_speed": (0.001, 0.05),
    "ki_speed": (0.0001, 0.02),
    "one_minus_alpha": (0.002, 0.05),     # comp_alpha = 1 - x
    "kp_yaw": (0.05, 1.0),                # per-tick yaw loop gain: > ~1 limit-cycles with any delay
}
NAMES = list(SPACE)


def to_params(x: np.ndarray) -> Dict[str, float]:
    out = {}
    for n, v in zip(NAMES, x):
        lo, hi = SPACE[n]
        v = float(np.exp(np.clip(v, math.log(lo), math.log(hi))))
        if n == "one_minus_alpha":
            out["comp_alpha"] = round(1.0 - v, 5)
        else:
            out[n] = round(v, 5)
    return out


def from_params(p: Dict[str, float]) -> np.ndarray:
    x = []
    for n in NAMES:
        v = 1.0 - p.get("comp_alpha", 0.98) if n == "one_minus_alpha" else p.get(n, 0.4)
        lo, hi = SPACE[n]
        x.append(math.log(min(max(v, lo), hi)))
    return np.array(x)


def _eval(args):
    params, seeds = args
    rs = [S.search_episode(params, sd) for sd in seeds]
    return float(np.mean([r["cost"] for r in rs])), rs


def seed_params() -> Dict[str, float]:
    f = os.path.join(RESULTS, "lqr.json")
    if os.path.exists(f):
        p = dict(json.load(open(f))["params"])
    else:
        import lqr
        p = lqr.synthesize()["params"]
    p.setdefault("comp_alpha", 0.98)
    p.setdefault("kp_yaw", 0.4)
    return p


def cem(iters=6, pop=16, episodes=3, elite_frac=0.25, workers=None, init: Optional[dict] = None,
        progress_cb: Optional[Callable] = None, seed: int = 0, time_budget_s: float = 150.0) -> dict:
    rng = np.random.default_rng(seed)
    init = init or seed_params()
    mu = from_params(init)
    sigma = np.full(len(NAMES), 0.45)
    n_elite = max(2, int(round(pop * elite_frac)))
    workers = workers or max(1, min(os.cpu_count() or 1, 8))
    best = (float("inf"), init, None)
    history = []
    t0 = time.time()
    ex = ProcessPoolExecutor(max_workers=workers) if workers > 1 else None
    try:
        for it in range(iters):
            xs = [mu] + [mu + sigma * rng.standard_normal(len(NAMES)) for _ in range(pop - 1)]
            seeds = [int(rng.integers(1 << 30)) for _ in range(episodes)]
            jobs = [(to_params(x), seeds) for x in xs]
            res = list(ex.map(_eval, jobs)) if ex else [_eval(j) for j in jobs]
            costs = np.array([r[0] for r in res])
            order = np.argsort(costs)
            elite = np.array([xs[i] for i in order[:n_elite]])
            mu = elite.mean(0)
            sigma = np.maximum(0.6 * sigma + 0.4 * elite.std(0), 0.05)
            if costs[order[0]] < best[0]:
                best = (float(costs[order[0]]), jobs[order[0]][0], res[order[0]][1])
            history.append(dict(iter=it, best=float(costs[order[0]]), median=float(np.median(costs)),
                                mean_params=to_params(mu)))
            if progress_cb:
                progress_cb((it + 1) / iters, {"iter": it + 1, "best_cost": round(best[0], 3),
                                               "median_cost": round(float(np.median(costs)), 3), **best[1]})
            print(f"iter {it + 1}/{iters}  best {costs[order[0]]:.2f}  median {np.median(costs):.2f}  "
                  f"{jobs[order[0]][0]}  ({time.time() - t0:.0f}s)", flush=True)
            if time.time() - t0 > time_budget_s:
                print("time budget reached", flush=True)
                break
        # final: re-score mean and best on fresh seeds, keep the better one
        fresh = [int(rng.integers(1 << 30)) for _ in range(max(6, episodes * 2))]
        cands = [best[1], to_params(mu)]
        final = list(ex.map(_eval, [(c, fresh) for c in cands])) if ex else [_eval((c, fresh)) for c in cands]
    finally:
        if ex:
            ex.shutdown()
    k = int(np.argmin([f[0] for f in final]))
    chosen = cands[k]
    out = dict(params=chosen, cost=final[k][0], falls=float(np.mean([r["fell"] for r in final[k][1]])),
               init=init, history=history, seconds=round(time.time() - t0, 1),
               config=dict(iters=iters, pop=pop, episodes=episodes, workers=workers))
    return out


def save(out: dict):
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, "cem_result.json"), "w") as f:
        json.dump(out, f, indent=2)
    tuned = dict(out["params"])
    with open(os.path.join(RESULTS, "tuned_params.json"), "w") as f:
        json.dump(tuned, f, indent=2)
    return tuned


def main():
    a = sys.argv
    g = lambda k, d: type(d)(a[a.index(k) + 1]) if k in a else d
    out = cem(iters=g("--iters", 6), pop=g("--pop", 16), episodes=g("--episodes", 3), workers=g("--workers", 0) or None)
    tuned = save(out)
    print("tuned:", tuned, " cost %.2f falls %.2f in %.0fs" % (out["cost"], out["falls"], out["seconds"]))


if __name__ == "__main__":
    main()
