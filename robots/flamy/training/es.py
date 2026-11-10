"""Evolution strategies for Flamy skills: numpy CMA-ES (and OpenAI-ES) over small parameter vectors.

    from es import CMAES, run_search
    best = run_search(space, make_policy, episodes, iters=12, pop=10, workers=2, seed=0, ckpt=".../es.json")

`space` is a list of (name, lo, hi[, "log"]) - the search runs in a unit box [0, 1]^n mapped onto the ranges
(log-spaced where asked), so step sizes mean the same for every parameter.  Each candidate is scored on
the same episode list (common random numbers; the list is re-drawn every generation) through
envs.evaluate in a process pool (<= 2 workers by default: the PC is shared).  Fitness = mean episode reward
(higher is better).  Checkpoints (JSON: mean, sigma, C, best, history) are written every generation and a
search resumes from one.  progress_cb(fraction, metrics) is called per generation.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from typing import Any, Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

MAX_WORKERS = 2


# ============================================================================================ CMA-ES
class CMAES:
    """Plain (mu/mu_w, lambda)-CMA-ES (Hansen's tutorial), minimising. Small n only (full covariance)."""

    def __init__(self, x0: Sequence[float], sigma: float, pop: Optional[int] = None, seed: int = 0,
                 bounds: Tuple[float, float] = (0.0, 1.0)):
        self.n = n = len(x0)
        self.mean = np.array(x0, float)
        self.sigma = float(sigma)
        self.lam = int(pop or 4 + int(3 * math.log(n)))
        self.mu = self.lam // 2
        w = math.log(self.mu + 0.5) - np.log(np.arange(1, self.mu + 1))
        self.w = w / w.sum()
        self.mueff = 1.0 / float(np.sum(self.w ** 2))
        self.cc = (4 + self.mueff / n) / (n + 4 + 2 * self.mueff / n)
        self.cs = (self.mueff + 2) / (n + self.mueff + 5)
        self.c1 = 2 / ((n + 1.3) ** 2 + self.mueff)
        self.cmu = min(1 - self.c1, 2 * (self.mueff - 2 + 1 / self.mueff) / ((n + 2) ** 2 + self.mueff))
        self.damps = 1 + 2 * max(0.0, math.sqrt((self.mueff - 1) / (n + 1)) - 1) + self.cs
        self.chin = math.sqrt(n) * (1 - 1 / (4 * n) + 1 / (21 * n * n))
        self.pc = np.zeros(n)
        self.ps = np.zeros(n)
        self.C = np.eye(n)
        self.gen = 0
        self.rng = np.random.default_rng(seed)
        self.bounds = bounds
        self._B = np.eye(n)
        self._D = np.ones(n)

    def ask(self) -> np.ndarray:
        self.C = (self.C + self.C.T) / 2
        Dsq, self._B = np.linalg.eigh(self.C)
        self._D = np.sqrt(np.maximum(Dsq, 1e-20))
        z = self.rng.standard_normal((self.lam, self.n))
        X = self.mean + self.sigma * (z * self._D) @ self._B.T
        lo, hi = self.bounds
        return np.clip(X, lo, hi)          # box: clipped samples are what gets evaluated (and told)

    def tell(self, X: np.ndarray, f: Sequence[float]) -> None:
        idx = np.argsort(np.asarray(f, float))
        Xs = X[idx[: self.mu]]
        old = self.mean
        self.mean = self.w @ Xs
        y = (self.mean - old) / self.sigma
        Cinvsqrt = self._B @ np.diag(1 / self._D) @ self._B.T
        self.ps = (1 - self.cs) * self.ps + math.sqrt(self.cs * (2 - self.cs) * self.mueff) * (Cinvsqrt @ y)
        self.gen += 1
        hsig = np.linalg.norm(self.ps) / math.sqrt(1 - (1 - self.cs) ** (2 * self.gen)) / self.chin < 1.4 + 2 / (self.n + 1)
        self.pc = (1 - self.cc) * self.pc + hsig * math.sqrt(self.cc * (2 - self.cc) * self.mueff) * y
        Y = (Xs - old) / self.sigma
        self.C = ((1 - self.c1 - self.cmu) * self.C + self.c1 * (np.outer(self.pc, self.pc)
                  + (1 - hsig) * self.cc * (2 - self.cc) * self.C) + self.cmu * (Y.T * self.w) @ Y)
        self.sigma *= math.exp((self.cs / self.damps) * (np.linalg.norm(self.ps) / self.chin - 1))
        self.sigma = float(min(self.sigma, 1.0))

    def state(self) -> dict:
        return dict(mean=self.mean.tolist(), sigma=self.sigma, C=self.C.tolist(), pc=self.pc.tolist(),
                    ps=self.ps.tolist(), gen=self.gen, lam=self.lam)

    def load(self, st: dict) -> None:
        self.mean = np.array(st["mean"], float)
        self.sigma = float(st["sigma"])
        self.C = np.array(st["C"], float)
        self.pc = np.array(st["pc"], float)
        self.ps = np.array(st["ps"], float)
        self.gen = int(st["gen"])


class OpenAIES:
    """Salimans et al. 2017: antithetic Gaussian perturbations, centred ranks, Adam-free SGD. Minimising."""

    def __init__(self, x0, sigma=0.1, pop=10, lr=0.05, seed=0, bounds=(0.0, 1.0)):
        self.mean = np.array(x0, float)
        self.sigma, self.lam, self.lr = float(sigma), int(pop) // 2 * 2, float(lr)
        self.rng = np.random.default_rng(seed)
        self.bounds = bounds
        self.gen = 0
        self._eps = None

    def ask(self):
        e = self.rng.standard_normal((self.lam // 2, len(self.mean)))
        self._eps = np.concatenate([e, -e])
        return np.clip(self.mean + self.sigma * self._eps, *self.bounds)

    def tell(self, X, f):
        r = np.empty(len(f))
        r[np.argsort(f)] = np.arange(len(f))
        r = r / (len(f) - 1) - 0.5
        g = (r[:, None] * self._eps).mean(0) / self.sigma
        self.mean = np.clip(self.mean - self.lr * g, *self.bounds)
        self.gen += 1

    def state(self):
        return dict(mean=self.mean.tolist(), sigma=self.sigma, gen=self.gen)

    def load(self, st):
        self.mean = np.array(st["mean"], float)
        self.gen = int(st["gen"])


# ============================================================================================ space
def decode(space: List[tuple], u: Sequence[float]) -> Dict[str, float]:
    out = {}
    for spec, v in zip(space, u):
        name, lo, hi = spec[:3]
        v = min(max(float(v), 0.0), 1.0)
        if len(spec) > 3 and spec[3] == "log":
            out[name] = float(math.exp(math.log(lo) + v * (math.log(hi) - math.log(lo))))
        else:
            out[name] = float(lo + v * (hi - lo))
    return out


def encode(space: List[tuple], vals: Dict[str, float]) -> np.ndarray:
    u = []
    for spec in space:
        name, lo, hi = spec[:3]
        v = min(max(float(vals[name]), lo), hi)
        if len(spec) > 3 and spec[3] == "log":
            u.append((math.log(v) - math.log(lo)) / (math.log(hi) - math.log(lo)))
        else:
            u.append((v - lo) / (hi - lo))
    return np.array(u)


# ============================================================================================ search
def evaluate_many(jobs: List[dict], workers: int = MAX_WORKERS, pool=None) -> List[dict]:
    import envs
    if pool is not None:
        return list(pool.map(envs.evaluate, jobs, chunksize=max(1, len(jobs) // (4 * workers))))
    if workers <= 1:
        return [envs.evaluate(j) for j in jobs]
    with ProcessPoolExecutor(max_workers=min(workers, MAX_WORKERS)) as ex:
        return list(ex.map(envs.evaluate, jobs, chunksize=max(1, len(jobs) // (4 * workers))))


def run_search(space: List[tuple], make_policy: Callable[[Dict[str, float]], dict], episodes: Callable[[int], List[dict]],
               x0: Optional[Dict[str, float]] = None, iters: int = 12, pop: int = 10, sigma: float = 0.25,
               workers: int = MAX_WORKERS, seed: int = 0, ckpt: Optional[str] = None, algo: str = "cma-es",
               progress_cb: Optional[Callable[[float, dict], None]] = None, time_budget_s: float = 1e9,
               should_stop: Optional[Callable[[], bool]] = None) -> dict:
    """Maximise mean episode reward of make_policy(params) over episodes(gen) (list of {task, terrain, seed}).

    Returns {best: params, best_fitness, best_success, history, evals, wall_s, algo}. The best candidate is
    the best *generation mean* re-scored alongside the population (so it is not just a lucky sample)."""
    workers = max(1, min(int(workers), MAX_WORKERS))
    u0 = encode(space, x0) if x0 else np.full(len(space), 0.5)
    es = CMAES(u0, sigma, pop, seed) if algo == "cma-es" else OpenAIES(u0, sigma, pop, seed=seed)
    hist: List[dict] = []
    best = dict(u=u0.tolist(), fitness=-1e18, success=0.0, gen=-1)
    if ckpt and os.path.exists(ckpt):
        with open(ckpt) as f:
            st = json.load(f)
        if st.get("algo") == algo and len(st["es"]["mean"]) == len(space):
            es.load(st["es"])
            hist = st.get("history", [])
            best = st.get("best", best)
    t0 = time.time()
    evals = sum(h.get("evals", 0) for h in hist)
    pool = ProcessPoolExecutor(max_workers=workers) if workers > 1 else None
    try:
        while es.gen < iters:
            if should_stop and should_stop():
                break
            g = es.gen
            X = es.ask()
            cand = np.vstack([X, es.mean[None, :]])          # last row = current mean (reported/ kept as best)
            eps = episodes(g)
            jobs = [dict(ep, policy=make_policy(decode(space, u))) for u in cand for ep in eps]
            res = evaluate_many(jobs, workers, pool)
            evals += len(res)
            k = len(eps)
            fit = np.array([np.mean([r["reward"] for r in res[i * k:(i + 1) * k]]) for i in range(len(cand))])
            succ = np.array([np.mean([r["success"] for r in res[i * k:(i + 1) * k]]) for i in range(len(cand))])
            es.tell(X, -fit[:-1])
            i_best = int(np.argmax(fit))
            if fit[-1] >= best["fitness"] - 1e-9 or best["gen"] < 0:   # prefer the mean: it generalises
                best = dict(u=cand[-1].tolist(), fitness=float(fit[-1]), success=float(succ[-1]), gen=g)
            h = dict(gen=g, mean_fitness=float(fit[-1]), mean_success=float(succ[-1]), pop_best=float(fit[i_best]),
                     pop_median=float(np.median(fit[:-1])), sigma=float(getattr(es, "sigma", 0.0)), evals=len(res),
                     wall_s=round(time.time() - t0, 1), params=decode(space, cand[-1]))
            hist.append(h)
            if ckpt:
                os.makedirs(os.path.dirname(ckpt), exist_ok=True)
                tmp = ckpt + ".tmp"
                with open(tmp, "w") as f:
                    json.dump(dict(algo=algo, space=[list(s) for s in space], es=es.state(), best=best, history=hist,
                                   best_params=decode(space, best["u"])), f, indent=1)
                os.replace(tmp, ckpt)
            if progress_cb:
                progress_cb((g + 1) / iters, dict(gen=g + 1, iters=iters, fitness=round(h["mean_fitness"], 2),
                                                  success=round(h["mean_success"], 3), pop_best=round(h["pop_best"], 2),
                                                  best_fitness=round(best["fitness"], 2)))
            if time.time() - t0 > time_budget_s:
                break
    finally:
        if pool is not None:
            pool.shutdown(cancel_futures=True)
    return dict(best=decode(space, best["u"]), best_fitness=best["fitness"], best_success=best["success"],
                best_gen=best["gen"], history=hist, evals=evals, wall_s=round(time.time() - t0, 1), algo=algo)
