"""Rover acceptance scenarios in MuJoCo (RoverSim, the virtual firmware, driven over FWP1 frames).

    python3 robots/rover/training/rover_eval.py                  # all scenarios -> table, robots/rover/sim_results.{md,png}
    python3 robots/rover/training/rover_eval.py --quick          # nominal scenarios only (no low-friction repeats)
    python3 robots/rover/training/rover_eval.py --params '{"turn_slip_gain": 2.0, "friction": 0.8}'

Scenarios: flat drive 0.3 m/s, turn in place 1 rad/s, rough heightfield traverse, scattered rocks
traverse, 60 mm rock step climb, 18 deg ramp climb (+ rough / rocks / step at tyre friction 0.7).
Metrics:
  contact     mean fraction of the 16 wheels touching the terrain (the terrain-adaptation metric)
  contact_p10 10th percentile of that fraction (how bad the worst moments are)
  pitch/roll  true body pitch / roll range, deg (pitch + = nose down, the FWP1 sign)
  track_err   drive: mean |v - v_cmd| / v_cmd over the steady part; turn: mean |w - w_cmd| / w_cmd
  falls       FALLEN state or |pitch|/|roll| beyond fall_angle_deg
  ok          reached the goal in time without falling
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                               # robots/rover
REPO = os.path.dirname(os.path.dirname(PKG))
if os.path.join(REPO, "studio") not in sys.path:
    sys.path.insert(0, os.path.join(REPO, "studio"))
from perceptx_studio import protocol as P  # noqa: E402
from perceptx_studio.sims import import_package_file  # noqa: E402

_sim = import_package_file("rover", "sim/rover_sim.py")   # robots/rover/sim/rover_sim.py, by path
RoverSim, S_FALLEN = _sim.RoverSim, _sim.S_FALLEN

OUT_MD = os.path.join(PKG, "sim_results.md")
OUT_PNG = os.path.join(PKG, "sim_results.png")
TERR = json.load(open(os.path.join(PKG, "mjcf", "terrains.json")))
DT = 0.005


def episode(params, terrain, v_mm_s, w_mrad_s, T, goal=None, settle=0.5, region=None):
    """Drive with DRIVE frames every 100 ms; goal(sim) -> True ends the episode successfully."""
    s = RoverSim(params=params)
    s.set_terrain(terrain)
    s.start_driving()
    fa = s.p("fall_angle_deg")
    log = dict(t=[], contact=[], pitch=[], roll=[], x=[], v=[], w=[], z=[], xa=[])
    yaw_prev, fell, reached, t_goal = None, False, False, None
    for i in range(int(T / DT)):
        if i % 20 == 0:
            s.handle(P.DRIVE, P.drive(v_mm_s, w_mrad_s, 300), P.SRC_STUDIO, i & 0xFF)
        s.step(DT)
        if i % 4:
            continue
        g = s.ground_truth()
        log["t"].append(s.time); log["contact"].append(float(s.wheel_contacts().mean()))
        log["pitch"].append(g["pitch_deg"]); log["roll"].append(g["roll_deg"]); log["x"].append(g["x"])
        log["v"].append(g["v_fwd"]); log["w"].append(g["yaw_rate"]); log["z"].append(g["z"])
        log["xa"].append(float(s.d.xpos[s._bid][0]))
        if s.fsm == S_FALLEN or abs(g["pitch_deg"]) > fa or abs(g["roll_deg"]) > fa:
            fell = True
            break
        if goal is not None and goal(s):
            reached, t_goal = True, s.time
            break
    L = {k: np.array(v) for k, v in log.items()}
    steady = L["t"] > settle + 1.5
    # contact statistics only while the whole wheel train is over the terrain patch (if one is given)
    on = np.ones(len(L["t"]), bool) if region is None else (L["xa"] > region[0] + 0.27) & (L["xa"] < region[1] - 0.27)
    c = L["contact"][on] if on.any() else L["contact"]
    m = dict(contact=float(c.mean()), contact_p10=float(np.percentile(c, 10)),
             pitch=(float(L["pitch"].min()), float(L["pitch"].max())), roll=(float(L["roll"].min()), float(L["roll"].max())),
             falls=int(fell), distance=float(L["x"][-1]), time=float(L["t"][-1]), t_goal=t_goal)
    if w_mrad_s and not v_mm_s:
        wc = w_mrad_s / 1000.0
        m["track_err"] = float(np.mean(np.abs(L["w"][steady] - wc)) / abs(wc)) if steady.any() else float("nan")
        m["achieved"] = f"{np.mean(L['w'][steady]):.2f} rad/s"
    else:
        vc = v_mm_s / 1000.0
        m["track_err"] = float(np.mean(np.abs(L["v"][steady] - vc)) / vc) if steady.any() else float("nan")
        m["achieved"] = f"{np.mean(L['v'][steady]):.3f} m/s"
    m["ok"] = (not fell) and (reached if goal is not None else True)
    if goal is None and w_mrad_s and not v_mm_s:
        m["ok"] = (not fell) and m["track_err"] < 0.5
    return m, L


def wheels_above(z_min):
    def g(s):
        zs = [s.d.xpos[s.m.body(w).id][2] for w in s._wheels]
        return min(zs) > z_min
    return g


def x_beyond(x_abs):
    return lambda s: s.d.xpos[s._bid][0] > x_abs


def plan(params, quick=False):
    R = 0.028
    top = TERR["ramp_top_m"]
    items = [
        ("flat drive 0.3 m/s", lambda p: episode(p, "flat", 300, 0, 10.0)),
        ("turn in place 1 rad/s", lambda p: episode(p, "flat", 0, 1000, 8.0)),
        ("rough traverse 0.25 m/s", lambda p: episode(p, "rough", 250, 0, 30.0, x_beyond(TERR["rough_x"][1] + 0.35), region=TERR["rough_x"])),
        ("rocks traverse 0.25 m/s", lambda p: episode(p, "rocks", 250, 0, 30.0, x_beyond(TERR["rocks_x"][1] + 0.35), region=TERR["rocks_x"])),
        ("60 mm rock step climb", lambda p: episode(p, "step", 250, 0, 15.0, wheels_above(TERR["step_h_m"] + R - 0.004))),
        ("18 deg ramp climb", lambda p: episode(p, "ramp", 250, 0, 20.0, wheels_above(top + R - 0.004))),
    ]
    if not quick:
        lo = dict(params, friction=0.7)
        items += [
            ("rough traverse, tyre mu 0.7", lambda p: episode(lo, "rough", 250, 0, 30.0, x_beyond(TERR["rough_x"][1] + 0.35), region=TERR["rough_x"])),
            ("rocks traverse, tyre mu 0.7", lambda p: episode(lo, "rocks", 250, 0, 30.0, x_beyond(TERR["rocks_x"][1] + 0.35), region=TERR["rocks_x"])),
            ("60 mm step, tyre mu 0.7", lambda p: episode(lo, "step", 250, 0, 15.0, wheels_above(TERR["step_h_m"] + R - 0.004))),
            ("18 deg ramp, tyre mu 0.7", lambda p: episode(lo, "ramp", 250, 0, 20.0, wheels_above(top + R - 0.004))),
        ]
    return items


def fmt_rows(rows):
    hdr = "| scenario | ok | contact (mean / p10) | pitch range deg | roll range deg | tracking err | achieved | falls | time s |"
    out = [hdr, "|" + "---|" * 9]
    for name, m in rows:
        out.append(f"| {name} | {'yes' if m['ok'] else 'NO'} | {m['contact']:.2f} / {m['contact_p10']:.2f} | "
                   f"{m['pitch'][0]:+.1f} .. {m['pitch'][1]:+.1f} | {m['roll'][0]:+.1f} .. {m['roll'][1]:+.1f} | "
                   f"{100 * m['track_err']:.0f} % | {m['achieved']} | {m['falls']} | "
                   f"{m['t_goal'] if m['t_goal'] is not None else m['time']:.1f} |")
    return "\n".join(out)


def save_plot(eps):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    keys = [k for k in eps if "mu 0.7" not in k]
    fig, ax = plt.subplots(2, 2, figsize=(12, 7.5), sharex=False)
    cols = ["#FF5B1F", "#2E4A6B", "#6A8F3C", "#8C6D5A", "#7A4FA0", "#3C8C8C"]
    for k, c in zip(keys, cols):
        L = eps[k]
        win = 25
        cp = np.pad(L["contact"], (win // 2, win - 1 - win // 2), mode="edge")
        cf = np.convolve(cp, np.ones(win) / win, mode="valid")
        ax[0, 0].plot(L["t"], 16 * cf, color=c, lw=1.4, label=k)
        ax[0, 1].plot(L["t"], L["pitch"], color=c, lw=1.2)
        ax[1, 0].plot(L["t"], L["roll"], color=c, lw=1.2)
        ax[1, 1].plot(L["t"], L["x"], color=c, lw=1.4)
    ax[0, 0].set_ylabel("wheels on the ground (0.5 s mean)"); ax[0, 0].set_ylim(0, 16.5)
    ax[0, 1].set_ylabel("body pitch, deg (+ nose down)")
    ax[1, 0].set_ylabel("body roll, deg"); ax[1, 1].set_ylabel("forward progress, m")
    for a in ax.flat:
        a.grid(alpha=0.3); a.set_xlabel("time, s")
        for sp in ("top", "right"):
            a.spines[sp].set_visible(False)
    ax[0, 0].legend(fontsize=8, frameon=False, loc="lower left")
    fig.suptitle("Rover (16 wheels, double inverted-V bogies): MuJoCo acceptance scenarios", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=90)
    plt.close(fig)


def main(argv):
    params = json.loads(argv[argv.index("--params") + 1]) if "--params" in argv else {}
    rows, eps = [], {}
    for name, fn in plan(params, quick="--quick" in argv):
        m, L = fn(params)
        rows.append((name, m)); eps[name] = L
        print(f"{name:32s} ok={m['ok']!s:5s} contact={m['contact']:.2f}/{m['contact_p10']:.2f} "
              f"pitch[{m['pitch'][0]:+.1f},{m['pitch'][1]:+.1f}] roll[{m['roll'][0]:+.1f},{m['roll'][1]:+.1f}] "
              f"err={100 * m['track_err']:.0f}% {m['achieved']} falls={m['falls']} t={m['time']:.1f}", flush=True)
    table = fmt_rows(rows)
    print("\n" + table)
    save_plot(eps)
    s = RoverSim(params=params)
    md = f"""# Rover simulation results

Generated by `python3 robots/rover/training/rover_eval.py` (MuJoCo {__import__('mujoco').__version__}, model
`robots/rover/mjcf/scene.xml`, sim `robots/rover/sim/rover_sim.py`).  The rover is driven exactly as a
client would drive it: HELLO, CLAIM, ARM, then a DRIVE frame every 100 ms (ttl 300 ms).

Robot: {s.m.body_subtreemass[s._bid]:.3f} kg, 8 x dual-shaft TT gear motor 1:120 (6 V, {s.sim_cfg['motor_rpm']:.0f} rpm), one per dual wheel set, tyre friction {s.sim_cfg['friction']:g}
(rows marked mu 0.7 repeat with slippery tyres), params {json.dumps({k: round(v, 3) for k, v in s._cfg().items()})}.

{table}

![scenario traces](sim_results.png)

Notes
- contact = fraction of the 16 wheels touching the terrain, averaged over the run (rough / rocks: only while
  the whole wheel train is over the patch); p10 = 10th percentile.
- Turning in place is the hardest case for this suspension: every wheel skids at full friction, and the
  longitudinal tyre forces acting below the bogie pivots pitch the bogies until each bogie stands on 1-2
  wheels. Driving straight over terrain keeps most wheels down. See robots/rover/README.md ("Design notes").
- Pitch sign follows FWP1 (+ = nose down), so climbing shows negative pitch.
- The rover carries the bogie tie (robot.yaml `suspension.bogie_tie`, README design note 7): a pre-tensioned cable per
  side that biases both bogies nose-up. Without it the 60 mm step stalls at tyre mu 0.7.
"""
    open(OUT_MD, "w").write(md)
    print("wrote", OUT_MD, OUT_PNG)
    return rows


if __name__ == "__main__":
    main(sys.argv)
