"""Job API for Perceptx Studio (studio/perceptx_studio/train_worker.py calls run_job).

    run_job(kind, config, progress_cb) -> dict
      kind = "lqr"       config: {phone_g?: 174}                       -> {params, poles, ...}
             "cem_gains" config: {iters?: 6, pop?: 16, episodes?: 3, workers?: auto,
                                  time_budget_s?: 150, init?: {..}, save?: true}  -> {params, cost, falls, history}
             "eval"      config: {params?: {..} (default tuned_params.json), plots?: true,
                                  protocol_defaults?: false}               -> {rows, table, plots, all_pass}
    progress_cb(fraction: float, metrics: dict) is called as work proceeds.
Default CEM budget (6 x 16 x 3 randomised 16 s episodes) runs in ~2 min on a 4-core laptop CPU.
"""
from __future__ import annotations

import json
import math
import os
import sys
from typing import Callable, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
RESULTS = os.path.join(HERE, "results")


def _cb(progress_cb: Optional[Callable]):
    def f(frac, metrics=None):
        if progress_cb:
            try:
                progress_cb(float(frac), dict(metrics or {}))
            except TypeError:
                progress_cb({"progress": float(frac), "metrics": dict(metrics or {})})
    return f


def _jsonable(x):
    if isinstance(x, dict):
        return {k: _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, complex):
        return [x.real, x.imag]
    if isinstance(x, float) and not math.isfinite(x):
        return None
    if hasattr(x, "item"):
        return _jsonable(x.item())
    return x


def run_job(kind: str, config: dict, progress_cb: Optional[Callable] = None) -> dict:
    config = dict(config or {})
    cb = _cb(progress_cb)
    os.makedirs(RESULTS, exist_ok=True)
    if kind == "lqr":
        import lqr
        cb(0.05, {"stage": "linearize"})
        out = lqr.synthesize(float(config.get("phone_g", 174.0)) - 174.0, progress_cb=cb)
        out = _jsonable(out)
        with open(os.path.join(RESULTS, "lqr.json"), "w") as f:
            json.dump(out, f, indent=2)
        return out
    if kind == "cem_gains":
        import gain_search as gs
        out = gs.cem(iters=int(config.get("iters", 6)), pop=int(config.get("pop", 16)),
                     episodes=int(config.get("episodes", 3)), workers=config.get("workers"),
                     init=config.get("init"), progress_cb=cb, seed=int(config.get("seed", 0)),
                     time_budget_s=float(config.get("time_budget_s", 150.0)))
        if config.get("save", True):
            gs.save(out)
        return _jsonable(out)
    if kind == "eval":
        import eval as ev
        if config.get("protocol_defaults"):
            params = {"_protocol_defaults": True}
        elif config.get("params") is not None:
            params = dict(config["params"])
        else:
            f = os.path.join(RESULTS, "tuned_params.json")
            params = json.load(open(f)) if os.path.exists(f) else {}
        rows = ev.run_all(params, progress_cb=cb, plots=bool(config.get("plots", True)), tag="eval_job")
        return _jsonable(dict(params=params, rows=[dict(scenario=n, **ev.clean(m)) for n, m in rows],
                              all_pass=all(m["ok"] for _, m in rows), table=ev.table(rows),
                              plots=[os.path.join(RESULTS, "eval_job_timeseries.png")] if config.get("plots", True) else []))
    raise ValueError(f"unknown job kind {kind!r} (expected lqr | cem_gains | eval)")


if __name__ == "__main__":
    k = sys.argv[1] if len(sys.argv) > 1 else "lqr"
    cfg = json.loads(sys.argv[2]) if len(sys.argv) > 2 else {}
    r = run_job(k, cfg, lambda p, m: print(f"[{p:4.0%}] {m}", file=sys.stderr))
    print(json.dumps(r, indent=2)[:4000])
