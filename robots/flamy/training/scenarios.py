"""Closed-loop scenarios on FlamySim (the virtual firmware), shared by eval, gain search and api."""
from __future__ import annotations

import math
import os
import sys
from typing import Callable, Dict, List, Optional

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                               # robots/flamy
ROOT = os.path.dirname(os.path.dirname(PKG))              # repo root
if os.path.join(ROOT, "studio") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "studio"))
from perceptx_studio import protocol as P  # noqa: E402
from perceptx_studio.sims import import_package_file  # noqa: E402

_sim = import_package_file("flamy", "sim/flamy_sim.py")   # robots/flamy/sim/flamy_sim.py, by path
FlamySim, S_BALANCING = _sim.FlamySim, _sim.S_BALANCING

SRC = P.SRC_STUDIO
FLAT_MJCF = os.path.join(PKG, "mjcf", "flat.xml")   # empty floor, no obstacles
DT = 0.01  # outer loop (client side) period


class Episode:
    """Drives one FlamySim like a client: HELLO/ARM/MODE, heartbeats, DRIVE refresh, pushes."""

    def __init__(self, params: Optional[dict] = None, randomize: bool = False, seed: int = 0,
                 phone_g: Optional[float] = None, sim_overrides: Optional[dict] = None):
        self.sim = FlamySim(mjcf_path=FLAT_MJCF, params=dict(params or {}, **(sim_overrides or {})), seed=seed)
        if randomize:
            self.sim.reset(randomize=True)
            for k, v in (sim_overrides or {}).items():   # explicit overrides win over randomisation
                self.sim.set_param(k, v)
        if phone_g is not None:
            self.sim.set_phone_mass(phone_g)
        self.sim.start_balancing(SRC)
        self.t0 = self.sim.time          # log time is relative to the start of BALANCING
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.log: Dict[str, List[float]] = {k: [] for k in
                                            ("t", "pitch", "pitch_est", "v", "v_cmd", "yaw_rate", "w_cmd", "x", "a_cmd", "state")}
        self.fell = False
        self.fall_t = None

    def run(self, seconds: float, v: Optional[float] = None, w: Optional[float] = None):
        if v is not None:
            self.v_cmd = v
        if w is not None:
            self.w_cmd = w
        s = self.sim
        for _ in range(int(round(seconds / DT))):
            if int(round(s.time / DT)) % 10 == 0:
                s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), SRC)
                if self.v_cmd or self.w_cmd:
                    s.handle(P.DRIVE, P.drive(self.v_cmd * 1000, self.w_cmd * 1000, 300), SRC)
            s.step(DT)
            g = s.ground_truth()
            L = self.log
            L["t"].append(s.time - self.t0); L["pitch"].append(g["pitch_deg"]); L["pitch_est"].append(s.pitch)
            L["v"].append(g["v_fwd"]); L["v_cmd"].append(self.v_cmd); L["yaw_rate"].append(g["yaw_rate"])
            L["w_cmd"].append(self.w_cmd); L["x"].append(g["x"]); L["a_cmd"].append(s.a_cmd); L["state"].append(s.fsm)
            if s.fsm != S_BALANCING and not self.fell:
                self.fell, self.fall_t = True, s.time
                break
        return self

    def push(self, force_n: float, duration: float = 0.2):
        self.sim.push(force_n, duration)
        return self

    def arr(self, k, t0=0.0, t1=1e9):
        t = np.array(self.log["t"]); a = np.array(self.log[k])
        m = (t >= t0) & (t < t1)
        return a[m]


def settle_time(ep: Episode, t0: float, pitch_tol=1.0, v_tol=0.05, hold=0.5) -> float:
    t = np.array(ep.log["t"]); p = np.array(ep.log["pitch"]); v = np.array(ep.log["v"])
    if len(t) == 0:
        return float("inf")
    base = np.median(ep.arr("pitch", t0 - 1.0, t0)) if (t < t0).any() else 0.0
    ok = (np.abs(p - base) < pitch_tol) & (np.abs(v) < v_tol) & (t >= t0)
    n_hold = int(hold / DT)
    run = 0
    for i in range(len(t)):
        run = run + 1 if ok[i] else 0
        if run >= n_hold:
            return float(t[i - n_hold + 1] - t0)
    return float("inf")


# --------------------------------------------------------------------------- eval scenarios
def sc_stand(params, phone_g=None, T=30.0, **kw):
    ep = Episode(params, phone_g=phone_g, **kw).run(T)
    p = ep.arr("pitch", 2.0)
    return dict(ok=not ep.fell, survived_s=ep.sim.time, pitch_std_deg=float(np.std(p)) if len(p) else None,
                pitch_mean_deg=float(np.mean(p)) if len(p) else None,
                drift_m=float(abs(ep.log["x"][-1])), est_err_deg=float(np.sqrt(np.mean((ep.arr("pitch_est", 2) - p) ** 2)))), ep


def sc_push(params, force=2.0, duration=0.2, phone_g=None, **kw):
    ep = Episode(params, phone_g=phone_g, **kw).run(3.0)
    if not ep.fell:
        ep.push(force, duration).run(7.0)
    p = ep.arr("pitch", 3.0)
    st = settle_time(ep, 3.0) if not ep.fell else float("inf")
    return dict(ok=not ep.fell and math.isfinite(st), max_pitch_dev_deg=float(np.max(np.abs(p - np.median(ep.arr("pitch", 2, 3)))))
                if len(p) else None, settle_s=st, displacement_m=float(ep.log["x"][-1] - ep.arr("x", 2.9, 3.0)[0])
                if len(ep.arr("x", 2.9, 3.0)) else None), ep


def sc_track(params, v=0.3, phone_g=None, **kw):
    ep = Episode(params, phone_g=phone_g, **kw).run(2.0).run(8.0, v=v).run(4.0, v=0.0)
    vv = ep.arr("v", 6.0, 10.0)
    t = np.array(ep.log["t"]); vel = np.array(ep.log["v"])
    rise = t[(t > 2.0) & (vel >= 0.9 * v)]
    return dict(ok=not ep.fell and len(vv) > 0 and abs(np.mean(vv) - v) < 0.1 * v,
                v_mean=float(np.mean(vv)) if len(vv) else None,
                v_err=float(abs(np.mean(vv) - v)) if len(vv) else None,
                v_ripple=float(np.std(vv)) if len(vv) else None,
                rise_s=float(rise[0] - 2.0) if len(rise) else float("inf"),
                stop_settle_s=settle_time(ep, 10.0, pitch_tol=1.5, v_tol=0.05) if not ep.fell else float("inf")), ep


def sc_turn(params, w=1.0, phone_g=None, **kw):
    ep = Episode(params, phone_g=phone_g, **kw).run(2.0).run(6.0, w=w).run(2.0, w=0.0)
    yr = ep.arr("yaw_rate", 4.0, 8.0)
    return dict(ok=not ep.fell and len(yr) > 0 and abs(np.mean(yr) - w) < 0.15 * w,
                yaw_rate_mean=float(np.mean(yr)) if len(yr) else None,
                yaw_err=float(abs(np.mean(yr) - w)) if len(yr) else None,
                pitch_std_deg=float(np.std(ep.arr("pitch", 4.0, 8.0)))), ep


# --------------------------------------------------------------------------- search episode
def search_episode(params: dict, seed: int, randomize: bool = True) -> Dict[str, float]:
    """One randomised 16 s run: stand 3 s, push 3 N/0.2 s, recover, track 0.3 m/s, stop. Lower cost = better."""
    ep = Episode(params, randomize=randomize, seed=seed)
    ep.run(3.0)
    if not ep.fell:
        ep.push(3.0, 0.2).run(4.0)
    if not ep.fell:
        ep.run(6.0, v=0.3).run(3.0, v=0.0)
    T = 16.0
    alive = min(ep.sim.time, T) / T
    p0 = np.median(ep.arr("pitch", 1.0, 3.0)) if len(ep.arr("pitch", 1.0, 3.0)) else 0.0
    stand = float(np.std(ep.arr("pitch", 1.0, 3.0))) if len(ep.arr("pitch", 1.0, 3.0)) else 5.0
    push_dev = float(np.max(np.abs(ep.arr("pitch", 3.0, 7.0) - p0))) if len(ep.arr("pitch", 3.0, 7.0)) else 30.0
    st = settle_time(ep, 3.0) if not ep.fell else 4.0
    st = min(st, 4.0)
    vv = ep.arr("v", 10.0, 13.0)
    v_err = float(np.sqrt(np.mean((vv - 0.3) ** 2))) if len(vv) else 0.3
    a = ep.arr("a_cmd")
    jitter = float(np.sqrt(np.mean(np.diff(a) ** 2))) if len(a) > 2 else 10.0   # m/s^2 per tick
    cost = (100.0 * (1.0 - alive) + 4.0 * stand + 0.5 * push_dev + 2.0 * st + 20.0 * v_err + 0.5 * jitter
            + (50.0 if ep.fell else 0.0))
    return dict(cost=cost, alive=alive, stand_std=stand, push_dev=push_dev, settle=st, v_err=v_err, jitter=jitter,
                fell=float(ep.fell))
