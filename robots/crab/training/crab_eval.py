"""Crab locomotion evaluation (CrabSim, MuJoCo).

    python3 robots/crab/training/crab_eval.py                 # all gaits x all scenarios -> robots/crab/sim_results.{md,png}
    python3 robots/crab/training/crab_eval.py --gait tripod   # one gait
    python3 robots/crab/training/crab_eval.py --params '{"stride_mm": 70}'
    python3 robots/crab/training/crab_eval.py --selftest      # virtual-firmware protocol / state-machine checks

Scenarios (each starts sitting, ARMs over the FWP1 dispatch, waits for the stand-up, then commands):
  forward 0.1 m/s    DRIVE3 vx = 100 mm/s, 10 s
  crab-walk 0.1 m/s  DRIVE3 vy = 100 mm/s (sideways, to the left), 10 s
  turn 0.5 rad/s     DRIVE3 w = 500 mrad/s, 10 s
  rough forward      forward 0.1 m/s for 12 s on set_terrain("rough") (0-25 mm bumps)
  push 3 N standing  standing still, push(3 N, 0.2 s) forward, then 3 N sideways; 4 s

Metrics (steady window = after the first 2 s of commanding):
  track %     measured / commanded speed (body-frame vx, vy or yaw rate, sim truth)
  height mm   mean body-centre height above the start ground and its std (rough: relative to start)
  att max     max |roll|, |pitch| in deg;  att rms
  slip mm/s   mean horizontal speed of feet that are in contact (0 = perfect footholds)
  odom err    |odometry - truth| at the end, mm (odometry = commanded twist + gyro, fused with the pose)
  falls       FALLEN state or tilt > 45 deg
"""
from __future__ import annotations

import argparse
import json
import math
import os
import sys
import time

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                               # robots/crab
ROOT = os.path.dirname(os.path.dirname(PKG))
if os.path.join(ROOT, "studio") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "studio"))
from perceptx_studio import protocol as P  # noqa: E402
from perceptx_studio.sims import import_package_file  # noqa: E402

_sim = import_package_file("crab", "sim/crab_sim.py")     # robots/crab/sim/crab_sim.py, by path
CrabSim, S_ACTIVE, S_FALLEN, GAITS = _sim.CrabSim, _sim.S_ACTIVE, _sim.S_FALLEN, _sim.GAITS

OUT_MD = os.path.join(PKG, "sim_results.md")
OUT_PNG = os.path.join(PKG, "sim_results.png")
SRC = P.SRC_STUDIO
DT = 0.02


def run_scenario(name, gait, params, cmd=(0.0, 0.0, 0.0), T=10.0, terrain="flat", pushes=()):
    s = CrabSim(params=dict(params, gait=gait))
    if terrain != "flat":
        s.set_terrain(terrain)
    s.start_walking(SRC)
    ok_stand = s.sup.state == S_ACTIVE
    z_ground0 = 0.0
    t0 = s.time
    log = dict(t=[], x=[], y=[], z=[], roll=[], pitch=[], vx=[], vy=[], wz=[], odx=[], ody=[], state=[])
    slip, nslip = 0.0, 0
    fell = False
    sids = [s.m.site(f"leg{i}_foot").id for i in range(6)]
    fr = s.kin.foot_r
    pushes = list(pushes)
    while s.time - t0 < T:
        tt = s.time - t0
        if pushes and tt >= pushes[0][0]:
            _, f, ddeg = pushes.pop(0)
            s.push_dir_deg = ddeg
            s.push(f, 0.2)
        s.handle(P.DRIVE3, P.drive3(cmd[0] * 1000, cmd[1] * 1000, cmd[2] * 1000, 300), SRC)
        s.step(DT)
        g = s.ground_truth()
        st = s.state()
        log["t"].append(tt); log["x"].append(g["x"]); log["y"].append(g["y"]); log["z"].append(g["z"])
        log["roll"].append(g["roll_deg"]); log["pitch"].append(g["pitch_deg"])
        log["vx"].append(g["vx_body"]); log["vy"].append(g["vy_body"]); log["wz"].append(g["yaw_rate"])
        log["odx"].append(st.x_mm / 1000); log["ody"].append(st.y_mm / 1000); log["state"].append(st.state)
        c = s.foot_contacts()
        if tt > 2.0 and c.any():
            # velocity of the foot sphere's lowest point (= contact point; removes rolling of the cap)
            for i in np.nonzero(c)[0]:
                v6 = np.zeros(6)
                mujoco.mj_objectVelocity(s.m, s.d, mujoco.mjtObj.mjOBJ_SITE, sids[i], v6, 0)
                vc = v6[3:] + np.cross(v6[:3], np.array([0.0, 0.0, -fr]))
                slip += float(np.hypot(vc[0], vc[1])); nslip += 1
        if st.state == S_FALLEN or max(abs(g["roll_deg"]), abs(g["pitch_deg"])) > 45:
            fell = True
    L = {k: np.asarray(v) for k, v in log.items()}
    w = L["t"] > 2.0
    if cmd[0] or cmd[1]:
        vdir = np.array(cmd[:2]) / math.hypot(*cmd[:2])
        meas = float(np.mean(L["vx"][w] * vdir[0] + L["vy"][w] * vdir[1]))
        track = meas / math.hypot(*cmd[:2]) * 100
    elif cmd[2]:
        meas = float(np.mean(L["wz"][w]))
        track = meas / cmd[2] * 100
    else:
        meas, track = float("nan"), float("nan")
    z = L["z"][w] - z_ground0
    att = np.maximum(np.abs(L["roll"][w]), np.abs(L["pitch"][w]))
    odom_err = math.hypot(L["odx"][-1] - L["x"][-1], L["ody"][-1] - L["y"][-1]) * 1000
    drift = math.hypot(L["x"][-1], L["y"][-1]) * 1000 if not any(cmd) else float("nan")
    m = dict(scenario=name, gait=GAITS[gait][0], stood_up=ok_stand, track_pct=track, meas=meas,
             height_mm=float(np.mean(z) * 1000), height_std_mm=float(np.std(z) * 1000),
             att_max_deg=float(att.max()), att_rms_deg=float(np.sqrt(np.mean(L["roll"][w] ** 2 + L["pitch"][w] ** 2))),
             slip_mm_s=slip / max(nslip, 1) * 1000, odom_err_mm=odom_err, drift_mm=drift, fell=fell,
             cycle_s=s.gait.cycle_eff)
    return m, L


SCENARIOS = [
    ("forward 0.1 m/s", dict(cmd=(0.10, 0.0, 0.0), T=10.0)),
    ("crab-walk 0.1 m/s", dict(cmd=(0.0, 0.10, 0.0), T=10.0)),
    ("turn 0.5 rad/s", dict(cmd=(0.0, 0.0, 0.5), T=10.0)),
    ("rough forward 0.1", dict(cmd=(0.10, 0.0, 0.0), T=12.0, terrain="rough")),
    ("push 3 N standing", dict(cmd=(0.0, 0.0, 0.0), T=4.0, pushes=[(0.5, 3.0, 0.0), (2.0, 3.0, 90.0)])),
]


def selftest():
    """Virtual-firmware checks: INFO, params, ownership, TTL, cmd timeout, ESTOP latch, disarm sit-down, FALLEN."""
    import struct
    S_IDLE, S_ESTOP, S_ARMED_WAIT, F_CMD_TIMEOUT, JOINT_NAMES = (
        _sim.S_IDLE, _sim.S_ESTOP, _sim.S_ARMED_WAIT, _sim.F_CMD_TIMEOUT, _sim.JOINT_NAMES)
    res = []

    def check(name, cond):
        res.append((name, bool(cond)))
        print(f"  {'PASS' if cond else 'FAIL'}  {name}")

    s = CrabSim()
    out = s.handle(P.HELLO, P.hello(2, "test"), P.SRC_STUDIO)
    info = [p for t, p in out if t == P.INFO][0]
    params = [struct.unpack("<Bf", p) for t, p in out if t == P.PARAM]
    check("HELLO -> INFO board 255 / motor 2 (servo_bus)", info[1] == 255 and info[2] == 2)
    check("HELLO -> all crab params (ids 32-39)", sorted(i for i, _ in params) == list(range(32, 40)))
    out = s.handle(P.PARAM_SET, P.param_set(1, 0.5), P.SRC_STUDIO, seq=7)
    check("unknown param id 1 -> ACK status 2", any(t == P.ACK and p[2] == 2 for t, p in out))
    out = s.handle(P.PARAM_SET, P.param_set(34, 500.0), P.SRC_STUDIO)
    check("PARAM_SET stride 500 clamped to 110", abs(struct.unpack("<Bf", [p for t, p in out if t == P.PARAM][0])[1] - 110) < 1e-3)
    s.set_param("stride_mm", 60)
    check("joints() returns 18 angles in manifest order", len(s.joints()) == 18 == len(JOINT_NAMES))
    out = s.handle(P.DRIVE3, P.drive3(100, 0, 0), P.SRC_STUDIO)
    check("DRIVE3 before owner -> NOT_OWNER", any(t == P.ACK and p[2] == 3 for t, p in out))
    s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
    check("ARM -> ARMED_WAIT (standing up)", s.sup.state == S_ARMED_WAIT)
    for _ in range(150):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
    check("stands up to ACTIVE, body > 100 mm", s.sup.state == S_ACTIVE and s.ground_truth()["z"] > 0.100)
    out = s.handle(P.DRIVE3, P.drive3(0, 100, 0), P.SRC_PHONE)
    check("DRIVE3 from non-owner phone -> NOT_OWNER", any(t == P.ACK and p[2] == 3 for t, p in out))
    s.handle(P.DRIVE3, P.drive3(0, 100, 0, 200), P.SRC_STUDIO)
    s.step(0.1)
    check("DRIVE3 vy ramps cmd", s.sup.cmd[1] > 10)
    for _ in range(25):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
    check("TTL 200 ms expiry ramps setpoint to 0", abs(s.sup.cmd[1]) < 1e-6)
    s.handle(P.DRIVE3, P.drive3(100, 0, 0, 1000), P.SRC_STUDIO)
    s.step(0.7)
    check("owner silent > cmd_timeout -> CMD_TIMEOUT fault, setpoint 0",
          (s.sup.faults & F_CMD_TIMEOUT) and s.sup.cmd[0] < 100)
    s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO)
    check("frame from owner clears CMD_TIMEOUT", not (s.sup.faults & F_CMD_TIMEOUT))
    s.handle(P.ESTOP, b"", P.SRC_PHONE)
    s.step(1.5)
    check("ESTOP from any source -> ESTOP, servos limp, body drops", s.sup.state == S_ESTOP and not s._torque
          and s.ground_truth()["z"] < 0.09)
    out = s.handle(P.DRIVE3, P.drive3(100, 0, 0), P.SRC_STUDIO)
    s.step(0.5)
    check("ESTOP latches (DRIVE ignored)", s.sup.state == S_ESTOP)
    s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
    for _ in range(170):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
    check("ARM after ESTOP re-stands to ACTIVE", s.sup.state == S_ACTIVE and s.ground_truth()["z"] > 0.100)
    s.handle(P.ARM, P.arm(False), P.SRC_STUDIO)
    for _ in range(110):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
    check("DISARM sits down (IDLE, limp, belly on the floor)", s.sup.state == S_IDLE and not s._torque
          and s.ground_truth()["z"] < 0.07)
    s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
    for _ in range(170):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
    # flip it onto its side (a 3-60 N push only slides the 440 mm-wide stance; it never tips)
    s.d.qpos[3:7] = [math.cos(math.radians(35)), math.sin(math.radians(35)), 0, 0]   # 70 deg roll
    s.d.qpos[2] += 0.08
    fell = False
    for _ in range(50):
        s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO); s.step(0.02)
        fell |= s.sup.state == S_FALLEN and not s._torque
    check("tipped over (70 deg roll) -> FALLEN, servos off", fell)
    out = s.handle(P.MODE, P.mode(2), P.SRC_STUDIO)
    check("MODE wheels_test refused", any(t == P.ACK and p[2] == 1 for t, p in out))
    ok = all(c for _, c in res)
    print(f"selftest: {sum(c for _, c in res)}/{len(res)} passed")
    return ok


def fmt(x, n=1):
    return "-" if x != x else f"{x:.{n}f}"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--gait", choices=["tripod", "ripple", "wave", "all"], default="all")
    ap.add_argument("--params", default="{}")
    ap.add_argument("--no-save", action="store_true")
    ap.add_argument("--selftest", action="store_true", help="protocol / state-machine checks only")
    a = ap.parse_args()
    if a.selftest:
        sys.exit(0 if selftest() else 1)
    params = json.loads(a.params)
    gaits = [g for g in GAITS if a.gait in ("all", GAITS[g][0])]
    rows, logs = [], {}
    t0 = time.time()
    for g in gaits:
        for name, kw in SCENARIOS:
            m, L = run_scenario(name, g, params, **kw)
            rows.append(m)
            logs[(GAITS[g][0], name)] = L
            print(f"{m['gait']:7s} {name:20s} track {fmt(m['track_pct'])}%  h {m['height_mm']:.1f}+-{m['height_std_mm']:.1f} mm  "
                  f"att max {m['att_max_deg']:.1f} rms {m['att_rms_deg']:.2f} deg  slip {m['slip_mm_s']:.1f} mm/s  "
                  f"odom {m['odom_err_mm']:.0f} mm  {'FELL' if m['fell'] else 'ok'}", flush=True)
    hdr = ("| gait | scenario | speed tracking | body height (mm) | attitude max / rms (deg) | foot slip (mm/s) | "
           "odom err (mm) | push drift (mm) | cycle (s) | result |")
    lines = [hdr, "|" + "---|" * 10]
    for m in rows:
        trk = f"{fmt(m['track_pct'])} % ({fmt(m['meas'], 3)})" if m["track_pct"] == m["track_pct"] else "-"
        lines.append(f"| {m['gait']} | {m['scenario']} | {trk} | {m['height_mm']:.1f} +- {m['height_std_mm']:.1f} | "
                     f"{m['att_max_deg']:.1f} / {m['att_rms_deg']:.2f} | {m['slip_mm_s']:.1f} | {m['odom_err_mm']:.0f} | "
                     f"{fmt(m['drift_mm'], 0)} | {m['cycle_s']:.2f} | {'FELL' if m['fell'] else ('ok' if m['stood_up'] else 'no stand-up')} |")
    table = "\n".join(lines)
    print()
    print(table)
    print(f"\n{len(rows)} runs in {time.time() - t0:.0f} s wall")
    if a.no_save:
        return
    save_plot(logs)
    tripod_ok = all(not m["fell"] and m["stood_up"] for m in rows if m["gait"] == "tripod")
    with open(OUT_MD, "w") as f:
        f.write("# Crab simulation results\n\n")
        f.write("Generated by `python3 robots/crab/training/crab_eval.py` (CrabSim, MuJoCo 3.17, model `robots/crab/mjcf/scene.xml`, "
                "control 100 Hz, physics 2 ms). Every run starts sitting, is ARMed over the FWP1 dispatch, stands up "
                "and is then driven with DRIVE3 frames (ttl 300 ms) at 50 Hz.\n\n")
        f.write(f"Params: defaults from `robots/crab/robot.yaml`{(' + ' + json.dumps(params)) if params else ''}. "
                "Speed tracking = mean measured body-frame speed (or yaw rate) / commanded, after the first 2 s. "
                "Body height = body centre above the start floor (nominal 110 mm). Foot slip = mean horizontal speed of "
                "feet in contact. Odometry = commanded gait twist + gyro heading, fused at 0.5 /s with the phone pose "
                "(sim truth). Push drift = body displacement after the two 3 N / 0.2 s pushes (forward, then left).\n\n")
        f.write(table + "\n\n")
        f.write(f"**Tripod walks every scenario without falling: {'yes' if tripod_ok else 'NO'}.**\n\n")
        f.write("![trajectories](sim_results.png)\n")
    print("wrote", OUT_MD, OUT_PNG)


def save_plot(logs):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    cols = {"tripod": "#FF5B1F", "ripple": "#3F6C9E", "wave": "#6B8F4E"}
    names = [n for n, _ in SCENARIOS]
    fig, axs = plt.subplots(2, len(names), figsize=(4.0 * len(names), 7.2))
    for j, n in enumerate(names):
        a0, a1 = axs[0, j], axs[1, j]
        for (g, sn), L in logs.items():
            if sn != n:
                continue
            a0.plot(L["x"], L["y"], color=cols[g], lw=1.6, label=g)
            a1.plot(L["t"], L["z"] * 1000, color=cols[g], lw=1.2)
        a0.set_title(n, fontsize=11)
        a0.set_aspect("equal", adjustable="datalim")
        a0.set_xlabel("x (m)"); a0.set_ylabel("y (m)")
        a0.grid(alpha=0.3)
        a1.set_xlabel("t (s)"); a1.set_ylabel("body height (mm)")
        a1.grid(alpha=0.3)
        if j == 0:
            a0.legend(frameon=False)
    fig.suptitle("Crab gaits in CrabSim: ground-truth body path (top) and body height (bottom)", fontsize=12)
    fig.tight_layout()
    fig.savefig(OUT_PNG, dpi=90)
    plt.close(fig)


if __name__ == "__main__":
    main()
