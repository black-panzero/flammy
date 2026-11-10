#!/usr/bin/env python3
"""Drive the sim's own GaitEngine / CrabKinematics (robots/crab/sim/crab_sim.py) through scripted
scenarios and dump reference vectors for the C++ port (test/test_gait, test/test_ik).

    python3 robots/crab/firmware/test/gen_gait_reference.py      # rewrites test/data/gait_reference.json

Every scenario lists its inputs (segments of constant command / config / attitude) so the C++ test
replays exactly the same sequence; `records` holds the foot targets (base frame, m) and the IK
joint angles (rad) every RECORD_EVERY control ticks. Only numpy is needed (no MuJoCo).
"""
import json
import math
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "robots", "crab", "sim"))
sys.path.insert(0, os.path.join(REPO, "studio"))

import numpy as np  # noqa: E402
import crab_sim as cs  # noqa: E402

DT = 1.0 / cs.CONTROL_HZ
RECORD_EVERY = 5
DEF = dict(step_height_mm=35.0, stride_mm=60.0, body_height_mm=110.0, cycle_s=0.9)


def seg(t, vx=0.0, vy=0.0, w=0.0, gait=None, pitch=0.0, roll=0.0, level_gain=0.0, **cfg):
    c = dict(DEF)
    c.update(cfg)
    return dict(t=t, vx=vx, vy=vy, w=w, gait=gait, pitch=pitch, roll=roll, level_gain=level_gain, cfg=c)


SCENARIOS = [
    dict(name="tripod_forward_stop", gait=0, h0=0.11,
         segments=[seg(3.0, vx=0.10), seg(2.0)]),
    dict(name="ripple_strafe", gait=1, h0=0.11,
         segments=[seg(3.0, vy=0.08), seg(1.5)]),
    dict(name="wave_turn", gait=2, h0=0.11,
         segments=[seg(3.0, w=0.6), seg(1.5)]),
    dict(name="tripod_combined_stride_limited_height", gait=0, h0=0.11,
         segments=[seg(2.0, vx=0.12, vy=-0.05, w=0.4, body_height_mm=140.0, stride_mm=40.0),
                   seg(1.0, vx=0.30, w=2.0, cycle_s=0.9, stride_mm=60.0),
                   seg(1.5, body_height_mm=90.0)]),
    dict(name="gait_switch_while_walking", gait=0, h0=0.11,
         segments=[seg(1.0, vx=0.08), seg(1.5, vx=0.08, gait=1), seg(1.5, gait=1),
                   seg(2.0, vx=-0.06, vy=0.04, gait=2, step_height_mm=50.0, cycle_s=1.4)]),
    dict(name="levelling", gait=0, h0=0.11,
         segments=[seg(2.0, vx=0.05, pitch=0.05, roll=-0.03, level_gain=1.5),
                   seg(1.0, vx=0.05, pitch=-0.25, roll=0.30, level_gain=1.5),
                   seg(1.5)]),
    dict(name="from_sit_height", gait=0, h0=0.062,
         segments=[seg(2.0), seg(1.5, vx=0.05, w=-0.3, cycle_s=0.5, step_height_mm=20.0)]),
]


def f(x):
    return float("%.12g" % x)


def run(sc, kin):
    g = cs.GaitEngine(kin)
    g.gait = sc["gait"]
    g.reset(sc["h0"])
    recs = []
    tick = 0
    for s in sc["segments"]:
        n = int(round(s["t"] / DT))
        for _ in range(n):
            if s["gait"] is not None:
                g.set_gait(s["gait"])
            feet = g.update(DT, s["vx"], s["vy"], s["w"], s["cfg"], attitude=(s["pitch"], s["roll"]),
                            level_gain=s["level_gain"])
            tick += 1
            if tick % RECORD_EVERY == 0:
                q, ok = kin.ik_all(feet)
                recs.append(dict(tick=tick, phase=f(g.phase), frozen=bool(g.frozen), gait=int(g.gait),
                                 height=f(g.height), cycle=f(g.cycle_eff), ok=bool(ok),
                                 twist=[f(v) for v in g.twist],
                                 feet=[f(v) for v in np.asarray(feet).ravel()],
                                 q=[f(v) for v in q]))
    return dict(name=sc["name"], gait=sc["gait"], h0=sc["h0"], segments=sc["segments"], records=recs)


def ik_samples(kin, n=200):
    """FK of random in-limit joint vectors (sim's fk) for the C++ IK round-trip check."""
    rng = np.random.default_rng(7)
    lo, hi = np.array([-0.8, -1.4, 0.05]), np.array([0.8, 1.75, 2.4])
    out = []
    for k in range(n):
        q = rng.uniform(lo, hi)
        i = k % 6
        p = kin.fk(i, q)
        qi, ok = kin.ik(i, p)
        out.append(dict(leg=i, q=[f(v) for v in q], p=[f(v) for v in p], q_ik=[f(v) for v in qi], ok=bool(ok)))
    return out


def main():
    kin = cs.CrabKinematics.from_file(cs.MASS_PROPS)
    data = dict(
        generator="robots/crab/firmware/test/gen_gait_reference.py",
        source="robots/crab/sim/crab_sim.py GaitEngine + CrabKinematics",
        dt=DT, record_every=RECORD_EVERY, foot_radius_m=cs.STAND_FOOT_RADIUS_MM / 1000.0,
        kinematics=kin.K,
        scenarios=[run(sc, kin) for sc in SCENARIOS],
        ik=ik_samples(kin),
    )
    out = os.path.join(HERE, "data", "gait_reference.json")
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, "w") as fh:
        json.dump(data, fh, separators=(",", ":"))
    n = sum(len(s["records"]) for s in data["scenarios"])
    print(f"wrote {out}: {len(data['scenarios'])} scenarios, {n} records, {len(data['ik'])} ik samples")


if __name__ == "__main__":
    main()
