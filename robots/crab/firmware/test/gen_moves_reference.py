#!/usr/bin/env python3
"""Play the sim's crab moves (robots/crab/sim/crab_moves.py MoveRunner on crab_sim.GaitEngine) through
scripted scenarios and dump reference vectors for the C++ port (test/test_moves).

    python3 robots/crab/firmware/test/gen_moves_reference.py     # rewrites test/data/moves_reference.json

Each scenario: the gait standing at 110 mm, then commands at given ticks (start id/arg, stop). Every tick
the runner's foot targets are used while it is busy, else the gait's (zero twist).  `records` hold the
runner state, the running id and the foot targets every RECORD_EVERY ticks; `events` the LOG lines with
their tick.  Only numpy is needed (no MuJoCo).
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
sys.path.insert(0, os.path.join(REPO, "robots", "crab", "sim"))
sys.path.insert(0, os.path.join(REPO, "studio"))

import numpy as np  # noqa: E402
import crab_sim as cs  # noqa: E402
import crab_moves as mv  # noqa: E402

DT = 1.0 / cs.CONTROL_HZ
RECORD_EVERY = 10
CFG = dict(step_height_mm=35.0, stride_mm=60.0, body_height_mm=110.0, cycle_s=0.9, max_turn_mrad_s=800.0)


def f(x):
    return float("%.12g" % x)


def scenarios():
    out = []
    for mid, (name, kind, T) in mv.MOVES.items():
        out.append(dict(name=f"move_{name}", ticks=int((T + 1.5) / DT), cmds=[dict(tick=1, op="start", id=mid, arg=0)]))
    out += [
        dict(name="preempt_clap_by_nod", ticks=500,
             cmds=[dict(tick=1, op="start", id=44, arg=0), dict(tick=120, op="start", id=33, arg=0)]),
        dict(name="stop_sway", ticks=250, cmds=[dict(tick=1, op="start", id=36, arg=0), dict(tick=90, op="stop", why="stopped")]),
        dict(name="spin_right_90", ticks=500, cmds=[dict(tick=1, op="start", id=46, arg=-90)]),
        dict(name="shuffle_stopped_then_bow", ticks=600,
             cmds=[dict(tick=1, op="start", id=47, arg=0), dict(tick=150, op="stop", why="drive command"),
                   dict(tick=200, op="start", id=35, arg=0)]),
        dict(name="queue_during_return", ticks=500,
             cmds=[dict(tick=1, op="start", id=45, arg=0), dict(tick=100, op="stop", why="stopped"),
                   dict(tick=110, op="start", id=37, arg=0)]),
    ]
    return out


def run(sc, kin):
    g = cs.GaitEngine(kin)
    g.reset(CFG["body_height_mm"] / 1000.0)
    r = mv.MoveRunner(g)
    cmds = {}
    for c in sc["cmds"]:
        cmds.setdefault(c["tick"], []).append(c)
    recs, events = [], []
    for tick in range(1, sc["ticks"] + 1):
        for c in cmds.get(tick, []):
            if c["op"] == "start":
                r.start(c["id"], c["arg"])
            else:
                r.stop(c["why"])
        feet = r.update(DT, CFG) if r.busy else None
        if feet is None:
            feet = g.update(DT, 0.0, 0.0, 0.0, CFG)
        for e in r.events:
            events.append(dict(tick=tick, text=e))
        r.events.clear()
        if tick % RECORD_EVERY == 0:
            recs.append(dict(tick=tick, state=int(r.state), id=int(r.running_id()),
                             feet=[f(v) for v in np.asarray(feet, float).ravel()]))
    return dict(name=sc["name"], ticks=sc["ticks"], cmds=sc["cmds"], records=recs, events=events)


def main():
    kin = cs.CrabKinematics.from_file(cs.MASS_PROPS)
    data = dict(generator="robots/crab/firmware/test/gen_moves_reference.py",
                source="robots/crab/sim/crab_moves.py MoveRunner + crab_sim.GaitEngine",
                dt=DT, record_every=RECORD_EVERY, foot_radius_m=cs.STAND_FOOT_RADIUS_MM / 1000.0, cfg=CFG,
                moves=[dict(id=k, name=v[0], kind=v[1], duration_s=v[2]) for k, v in mv.MOVES.items()],
                scenarios=[run(sc, kin) for sc in scenarios()])
    out = os.path.join(HERE, "data", "moves_reference.json")
    with open(out, "w") as fh:
        json.dump(data, fh, separators=(",", ":"))
    n = sum(len(s["records"]) for s in data["scenarios"])
    print(f"wrote {out}: {len(data['scenarios'])} scenarios, {n} records")


if __name__ == "__main__":
    main()
