"""Rover 6 training jobs for Perceptx Studio (protocol/WORKSPACE_CONTRACT.md "training/jobs.py").

Studio imports this file only to list the jobs; they run in a subprocess (perceptx_studio.train_worker).
Heavy imports (MuJoCo, the sim) stay inside run functions.

  eval           rover6_eval acceptance scenarios (flat, turn, arc, rough, rocks, 80 mm step, 20 deg ramp, moves)
  terrain_sweep  every terrain at a range of speeds: success, wheel contact, pitch/roll, time to goal
"""
from __future__ import annotations

import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SIM_KEYS = ("level_gain", "steer_speed_dps", "max_accel_mm_s2", "friction", "motor_rpm")


def _ev():
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    import rover6_eval  # noqa: E402  (robots/rover6/training/rover6_eval.py)
    return rover6_eval


def _params(config):
    return {k: float(config[k]) for k in SIM_KEYS if config.get(k) is not None}


def _clean(m):
    out = {}
    for k, v in m.items():
        if isinstance(v, tuple):
            v = [round(float(x), 3) for x in v]
        elif isinstance(v, float):
            v = None if not math.isfinite(v) else round(v, 4)
        out[k] = v
    return out


def run_eval(config, progress_cb):
    E = _ev()
    params = _params(config)
    items = E.plan(params, quick=bool(config.get("quick", True)))
    rows = []
    for i, (name, fn) in enumerate(items):
        m, _ = fn(params)
        rows.append((name, m))
        progress_cb((i + 1) / len(items), {"scenario": name, "ok": bool(m["ok"]),
                                           "passed": sum(r[1]["ok"] for r in rows), "done": len(rows)})
    if config.get("save_results"):  # rewrite robots/rover6/sim_results.md like the CLI does
        E.main(["rover6_eval"] + (["--quick"] if config.get("quick", True) else []) +
               (["--params", __import__("json").dumps(params)] if params else []))
    return {"params": params, "rows": [dict(scenario=n, **_clean(m)) for n, m in rows],
            "all_pass": all(m["ok"] for _, m in rows), "passed": sum(m["ok"] for _, m in rows),
            "total": len(rows), "table": E.fmt_rows(rows)}


def _goal(E, terrain):
    T, R = E.TERR, 0.040
    if terrain in ("rough", "rocks"):
        key = f"{terrain}_x"
        return E.x_beyond(T[key][1] + 0.35), T[key], 30.0
    if terrain == "step":
        return E.wheels_above(T["step_h_m"] + R - 0.004), None, 15.0
    if terrain == "ramp":
        return E.wheels_above(T["ramp_top_m"] + R - 0.004), None, 20.0
    return None, None, 6.0


def run_terrain_sweep(config, progress_cb):
    E = _ev()
    params = _params(config)
    terrains = ["rough", "rocks", "step", "ramp"] if config.get("terrain", "all") == "all" else [str(config["terrain"])]
    n = max(1, int(config.get("speeds", 3)))
    lo, hi = float(config.get("speed_min_mm_s", 150)), float(config.get("speed_max_mm_s", 350))
    speeds = [round(lo + (hi - lo) * i / (n - 1)) if n > 1 else round(lo) for i in range(n)]
    rows, k, total = [], 0, len(terrains) * len(speeds)
    for terr in terrains:
        goal, region, T = _goal(E, terr)
        for v in speeds:
            m, _ = E.episode(params, terr, v, 0, T, goal, region=region)
            k += 1
            rows.append({"terrain": terr, "speed_mm_s": v, **_clean(m)})
            progress_cb(k / total, {"terrain": terr, "speed_mm_s": v, "ok": bool(m["ok"]),
                                    "passed": sum(r["ok"] for r in rows), "done": k})
    best = {}
    for terr in terrains:
        ok = [r["speed_mm_s"] for r in rows if r["terrain"] == terr and r["ok"]]
        best[terr] = max(ok) if ok else None
    lines = ["| terrain | speed mm/s | ok | contact mean / p10 | pitch deg | time s |", "|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['terrain']} | {r['speed_mm_s']} | {'yes' if r['ok'] else 'NO'} | "
                     f"{r['contact']:.2f} / {r['contact_p10']:.2f} | {r['pitch'][0]:+.1f} .. {r['pitch'][1]:+.1f} | "
                     f"{(r['t_goal'] if r['t_goal'] is not None else r['time']):.1f} |")
    return {"params": params, "speeds_mm_s": speeds, "rows": rows, "max_ok_speed_mm_s": best,
            "all_pass": all(r["ok"] for r in rows), "passed": sum(r["ok"] for r in rows), "total": len(rows),
            "table": "\n".join(lines)}


JOBS = {
    "eval": {
        "title": "Acceptance eval",
        "description": "rover6_eval scenarios: flat drive, turn in place, arc, rough and rocks traverses, 80 mm step "
                       "and 20 deg ramp climbs, the 10 moves (quick = nominal tyres only). ~20 s quick, ~45 s full.",
        "config": {"quick": True, "level_gain": 1.0, "friction": 1.0, "save_results": False},
        "run": run_eval,
    },
    "terrain_sweep": {
        "title": "Terrain sweep",
        "description": "Drive each terrain (rough, rocks, step, ramp) at several speeds; reports success, "
                       "wheel contact, pitch and the fastest speed that still reaches the goal. ~30 s.",
        "config": {"terrain": "all", "speeds": 3, "speed_min_mm_s": 150, "speed_max_mm_s": 350, "friction": 1.0},
        "options": {"terrain": ["all", "rough", "rocks", "step", "ramp"]},
        "run": run_terrain_sweep,
    },
}
