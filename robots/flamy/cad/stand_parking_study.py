"""What the MG90S parking leg of Flamy 1 / Flamy 2 can and cannot do, measured in the firmware-in-the-loop simulator.

    python3 robots/flamy/cad/stand_parking_study.py                    # Flamy 2 (robots/flamy), 10 randomized trials each
    python3 robots/flamy/cad/stand_parking_study.py --robot flamy_dc   # Flamy 1
    python3 robots/flamy/cad/stand_parking_study.py --n 4 --only rest,up

The plant is the CAD-generated MJCF on an empty floor (mjcf/flat.xml) and the control is the robot's own virtual firmware
(sim/flamy_sim.py, sim/flamy_dc_sim.py: supervisor, balance loop, skill runtime), so this runs what the robot runs.
The stand servo is the MJCF `stand_servo`: an MG90S position servo with its stall torque and speed.  The hard stop of
the bracket is the top of the stand_joint range, so the torque the SERVO supplies (actuator force) and the torque
the STOP takes (joint-limit force) are read separately.

Each trial is randomized: floor friction 0.5-1.2, phone mass +-40 g, CoM height +-10 mm and fore-aft +-2 mm, servo
torque 80-100 % (0.8 = a 5 V rail), sensor latency 0-6 ms, wheel motors (Flamy 2: stepper pull-out 0.30-0.45 N m;
Flamy 1: TT stall 0.65-0.85 kgf.cm, battery 6.8-8.2 V, gear play 2-8 deg).

Scenarios
  rest     balancing -> DISARM -> rest_down (leg down while balancing, lean back, wheels free, body tips onto the
           foot) -> RESTING at the park lean.  Peak servo torque from touchdown on, peak torque on the stop.
  park     parked and disarmed for 5 s: servo and stop torque; then the servo switched off (no pulses): does it stay;
           then shoves at the body CoM of 0.5 / 1 / 2 N for 0.2 s, forward and backward.
  up       parked -> ARM -> get_up (the balance loop takes over from the park lean, the leg stows near upright)
           -> BALANCING for 3 s.
  flat     lying flat on its back -> ARM: the leg cannot push, the skill must fail and the supervisor must end in
           FALLEN ("help me up") without driving the leg into the floor.
  nose     face down on the front bumper -> ARM -> wheel throw.  Nothing to do with the stand servo; listed
           because it is the other "get up from the floor" case (it mostly fails, before and after the servo swap).
  fall     balancing, shoved backward hard enough to fall (6 N / 3.5 N for 0.3 s): where it ends, what touches the
           floor, how close the phone comes to it (ok = the phone box stays 5 mm off the floor; the back of its
           holder may touch).
  topple   standing with the power off, tips over backward on its own from 3 deg: the same measurements
           (ok = the phone stays 20 mm off the floor).
  estop    ESTOP while balancing: motors off, leg down; where the body ends.
Writes cad/build/stand_parking_study_<robot>.json (scratch) and prints a table.
"""
from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
sys.path.insert(0, os.path.join(REPO, "studio"))
from perceptx_studio import protocol as P  # noqa: E402
from perceptx_studio.sims import import_package_file  # noqa: E402

S_IDLE, S_BALANCING, S_FALLEN, S_ESTOP, S_GETTING_UP, S_RESTING, S_LOWERING = 1, 3, 4, 5, 9, 10, 11
SRC = P.SRC_STUDIO
ROBOTS = {"flamy": ("sim/flamy_sim.py", "FlamySim"), "flamy_dc": ("sim/flamy_dc_sim.py", "FlamyDcSim")}


class Rig:
    """One randomized robot in the simulator, with the torque book-keeping."""

    def __init__(self, robot: str, seed: int, randomize: bool = True):
        f, cls = ROBOTS[robot]
        mod = import_package_file(robot, f, Path(REPO))
        r = np.random.default_rng(seed)
        self.cfg = {}
        params = {}
        if randomize:
            params = dict(friction=float(r.uniform(0.5, 1.2)), com_dz_m=float(r.uniform(-0.010, 0.010)),
                          com_dx_m=float(r.uniform(-0.002, 0.002)), latency_s=float(r.uniform(0.0, 0.006)))
            if robot == "flamy":
                params["stall_torque_nm"] = float(r.uniform(0.30, 0.45))
            else:
                params.update(stall_torque_nm=float(r.uniform(0.65, 0.85)) * 0.0980665, motor_v=float(r.uniform(6.8, 8.2)),
                              backlash_deg=float(r.uniform(2.0, 8.0)))
            self.cfg = dict(params)
        s = self.s = getattr(mod, cls)(mjcf_path=os.environ.get("FLAMY_STUDY_MJCF") or os.path.join(REPO, "robots", robot, "mjcf", "flat.xml"), seed=seed,
                                      params=params or None)
        if randomize:
            s.phone_mass_g += float(r.uniform(-40, 40))
            s._apply_inertial()
            f_ = s.sim_cfg["friction"]
            for g in s._tire_geoms:
                s.m.geom_friction[g, 0] = f_
            s.m.geom_friction[s._world_geoms, 0] = s._world_fric0 * f_
            k = float(r.uniform(0.8, 1.0))
            s.m.actuator_forcerange[s._sa_id] *= k
            self.cfg.update(servo_torque=round(k, 3), phone_g=round(s.phone_mass_g, 1))
        self.stall = float(s.m.actuator_forcerange[s._sa_id][1])
        self.park = s.geom.park_pitch_deg()
        self.q_down = math.degrees(s.geom.q_down)
        names = [s.m.geom(i).name for i in range(s.m.ngeom)]
        self.phone = names.index("col_phone")
        self.robot_geoms = {i for i in range(s.m.ngeom) if s.m.body_rootid[s.m.geom_bodyid[i]] == s._bid}
        self.foot = names.index("stand_foot")
        self.names = names
        self.zero()
        s.handle(P.HELLO, P.hello(SRC, "study"), SRC)

    def zero(self):
        self.servo_peak = 0.0          # N m, |actuator force|
        self.servo_peak_loaded = 0.0   # ... while the foot is on the floor
        self.stop_peak = 0.0           # N m on the hard stop (joint limit)
        self.min_phone = 1.0
        self.touched = set()

    # --- measurements
    def stop_torque(self) -> float:
        d, jid, tot = self.s.d, self.s._sj.id, 0.0
        for i in range(d.nefc):
            if d.efc_type[i] == mujoco.mjtConstraint.mjCNSTR_LIMIT_JOINT and d.efc_id[i] == jid:
                tot += abs(float(d.efc_force[i]))
        return tot

    def contacts(self) -> set:
        d, out = self.s.d, set()
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in self.robot_geoms) != (g2 in self.robot_geoms) and c.dist < 0.0005:
                out.add(self.names[g1 if g1 in self.robot_geoms else g2])
        return out

    def phone_clear(self) -> float:
        d, m = self.s.d, self.s.m
        R = d.geom_xmat[self.phone].reshape(3, 3); p = d.geom_xpos[self.phone]; sz = m.geom_size[self.phone]
        return float(min((p + R @ (sz * np.array([a, b, c])))[2] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)))

    def run(self, secs: float, until=None, heartbeat: bool = True) -> bool:
        """Advance in 1 ms steps so torque peaks are not missed; stop early when until() is true."""
        s = self.s
        for i in range(int(round(secs * 1000))):
            if heartbeat and i % 100 == 0:
                s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), SRC)
            s.step(0.001)
            tq = abs(float(s.d.actuator_force[s._sa_id]))
            self.servo_peak = max(self.servo_peak, tq)
            if i % 2 == 0:
                c = self.contacts()
                self.touched |= c
                if "stand_foot" in c:
                    self.servo_peak_loaded = max(self.servo_peak_loaded, tq)
                self.stop_peak = max(self.stop_peak, self.stop_torque())
                self.min_phone = min(self.min_phone, self.phone_clear())
            if until is not None and i % 10 == 0 and until():
                return True
        return False

    # --- poses
    def balance(self) -> bool:
        s = self.s
        s.start_balancing(SRC)
        self.run(2.0)
        return s.fsm == S_BALANCING

    def parked(self):
        s = self.s
        s.place_resting()
        self.run(1.0, heartbeat=False)

    def lying(self, pitch_deg: float):
        s, d = self.s, self.s.d
        th = math.radians(pitch_deg)
        d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        d.qpos[2] = 0.30
        d.qvel[:] = 0
        s._held = False
        mujoco.mj_forward(s.m, d)
        z = min(float(d.geom_xpos[i][2]) - float(s.m.geom_rbound[i]) for i in self.robot_geoms if s.m.geom_contype[i])
        d.qpos[2] -= max(0.0, z - 0.002)
        mujoco.mj_forward(s.m, d)
        self.run(1.5, heartbeat=False)
        p = s.true_pitch_deg()
        s.filt.pitch, s.filt.initialised = p, True
        s.pitch = s.sup.pitch = p
        self.run(0.5, heartbeat=False)

    def arm(self):
        s = self.s
        s.handle(P.HELLO, P.hello(SRC, "study"), SRC)
        s.handle(P.MODE, P.mode(1), SRC)
        s.handle(P.ARM, P.arm(True), SRC)


def r3(v):
    return round(float(v), 3)


# ------------------------------------------------------------------------------------- scenarios
def sc_rest(robot, seed):
    g = Rig(robot, seed); s = g.s
    if not g.balance():
        return dict(ok=False, note="never balanced")
    x0 = s.ground_truth()["x"]; g.zero()
    s.handle(P.ARM, P.arm(False), SRC)
    t0 = s.time
    g.run(10.0, until=lambda: s.fsm in (S_RESTING, S_FALLEN))
    t = s.time - t0
    g.run(1.0, heartbeat=False)
    ok = s.fsm == S_RESTING and abs(s.true_pitch_deg() - g.park) < 2.5 and g.min_phone > 0.02
    return dict(ok=ok, state=P.STATES[s.fsm], t_s=r3(t), lean_deg=r3(-s.true_pitch_deg()), servo_peak_nm=r3(g.servo_peak),
                servo_peak_loaded_nm=r3(g.servo_peak_loaded), stop_peak_nm=r3(g.stop_peak), drift_m=r3(s.ground_truth()["x"] - x0),
                servo_stall_nm=r3(g.stall))


def sc_park(robot, seed):
    g = Rig(robot, seed); s = g.s
    g.parked(); g.zero()
    hold, stop = [], []
    for _ in range(50):
        g.run(0.1, heartbeat=False)
        hold.append(abs(float(s.d.actuator_force[s._sa_id]))); stop.append(g.stop_torque())
    out = dict(lean_deg=r3(-s.true_pitch_deg()), servo_hold_mean_nm=r3(np.mean(hold)), servo_hold_max_nm=r3(g.servo_peak),
               stop_mean_nm=r3(np.mean(stop)), state=P.STATES[s.fsm])
    # servo switched off: no torque at all (worse than a real unpowered servo, which still has its gear friction)
    gain = s.m.actuator_gainprm[s._sa_id].copy(); bias = s.m.actuator_biasprm[s._sa_id].copy()
    s.m.actuator_gainprm[s._sa_id] = 0; s.m.actuator_biasprm[s._sa_id] = 0
    g.run(4.0, heartbeat=False)
    out["servo_off_stays"] = bool(abs(s.true_pitch_deg() - g.park) < 2.0 and s.stand_deg() > g.q_down - 4.0)
    s.m.actuator_gainprm[s._sa_id] = gain; s.m.actuator_biasprm[s._sa_id] = bias
    ok = out["servo_hold_max_nm"] < 0.07 and out["servo_off_stays"]
    for f in (0.5, -0.5, 1.0, -1.0, 2.0, -2.0):
        g.parked(); g.zero()
        s.push(f, 0.2)
        g.run(3.0, heartbeat=False)
        stays = abs(s.true_pitch_deg() - g.park) < 2.5
        out["push_%+.1fN" % f] = "stays" if stays else "tips %s (%.0f deg)" % ("forward" if s.true_pitch_deg() > g.park else "back", s.true_pitch_deg())
        out["push_%+.1fN_servo_peak_nm" % f] = r3(g.servo_peak)
    out["ok"] = bool(ok)
    return out


def sc_up(robot, seed):
    g = Rig(robot, seed); s = g.s
    g.parked(); g.zero()
    x0 = s.ground_truth()["x"]
    g.arm()
    t0 = s.time; t_up = [None]; pmax = [-99.0]

    def cond():
        pmax[0] = max(pmax[0], s.true_pitch_deg())
        if s.fsm == S_BALANCING and t_up[0] is None:
            t_up[0] = s.time - t0
        return s.fsm == S_FALLEN or (t_up[0] is not None and s.time - t0 > t_up[0] + 3.0)

    g.run(12.0, until=cond)
    ok = s.fsm == S_BALANCING and abs(s.true_pitch_deg()) < 6.0 and s.stand_deg() < 10.0 and g.min_phone > 0.02
    return dict(ok=ok, state=P.STATES[s.fsm], t_up_s=r3(t_up[0] if t_up[0] is not None else 12.0), tries=int(s.sup.getup_tries),
                overshoot_fwd_deg=r3(pmax[0]), drift_m=r3(s.ground_truth()["x"] - x0), servo_peak_nm=r3(g.servo_peak),
                servo_peak_loaded_nm=r3(g.servo_peak_loaded))


def _lying_get_up(robot, seed, pitch, expect_up):
    g = Rig(robot, seed); s = g.s
    g.lying(pitch); g.zero()
    p0 = s.true_pitch_deg(); q0 = s.stand_deg()
    on0 = sorted(g.contacts())
    g.arm()
    t0 = s.time; seen = set()

    def cond():
        seen.add(s.fsm)
        return s.fsm == S_FALLEN or (s.fsm == S_BALANCING and s.time - t0 > 1.0 and abs(s.true_pitch_deg()) < 6)

    g.run(14.0, until=cond)
    g.run(1.5)
    up = s.fsm == S_BALANCING and abs(s.true_pitch_deg()) < 8.0
    out = dict(lying_pitch_deg=r3(p0), lies_on=on0, got_up=bool(up), state=P.STATES[s.fsm], tries=int(s.sup.getup_tries), t_s=r3(s.time - t0 - 1.5),
               servo_peak_nm=r3(g.servo_peak), stand_moved_deg=r3(abs(s.stand_deg() - q0)), min_phone_mm=r3(g.min_phone * 1000),
               tried_get_up=S_GETTING_UP in seen)
    out["ok"] = bool(up) if expect_up else bool(s.fsm == S_FALLEN and not up)
    return out


def sc_flat(robot, seed):
    return _lying_get_up(robot, seed, -88.0, expect_up=False)


def sc_nose(robot, seed):
    return _lying_get_up(robot, seed, 50.0, expect_up=True)


def sc_fall(robot, seed):
    g = Rig(robot, seed); s = g.s
    if not g.balance():
        return dict(ok=False, note="never balanced")
    g.zero()
    s.push(-(6.0 if robot == "flamy" else 3.5), 0.3)
    g.run(6.0, until=lambda: s.fsm in (S_RESTING, S_FALLEN) and abs(s.d.qvel[4]) < 0.05)
    g.run(1.0)
    c = sorted(g.contacts())
    return dict(ok=bool(g.min_phone > 0.005), state=P.STATES[s.fsm], pitch_deg=r3(s.true_pitch_deg()), lies_on=c,
                min_phone_mm=r3(g.min_phone * 1000), touched=sorted(g.touched - {"left_tire", "right_tire"}),
                servo_peak_nm=r3(g.servo_peak), stow_rest_peak_nm=r3(g.stop_peak), stand_deg=r3(s.stand_deg()))


def sc_topple(robot, seed):
    """Power off while standing: the body tips over backward from 3 deg on its own (no shove), leg stowed."""
    g = Rig(robot, seed); s = g.s
    d = s.d
    th = math.radians(-3.0)
    d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
    d.qvel[:] = 0
    s._held = False
    mujoco.mj_forward(s.m, d)
    g.zero()
    g.run(5.0, heartbeat=False)
    c = sorted(g.contacts())
    return dict(ok=bool(g.min_phone > 0.02), pitch_deg=r3(s.true_pitch_deg()), lies_on=c, min_phone_mm=r3(g.min_phone * 1000),
                stow_rest_peak_nm=r3(g.stop_peak))


def sc_estop(robot, seed):
    g = Rig(robot, seed); s = g.s
    if not g.balance():
        return dict(ok=False, note="never balanced")
    g.zero()
    s.handle(P.ESTOP, b"", SRC)
    g.run(5.0)
    c = sorted(g.contacts())
    p = s.true_pitch_deg()
    where = "parked on the leg" if abs(p - g.park) < 2.5 else ("on the front bumper" if p > 20 else ("on its back" if p < -30 else "other"))
    return dict(ok=bool(g.min_phone > 0.005), where=where, state=P.STATES[s.fsm], pitch_deg=r3(p), lies_on=c, min_phone_mm=r3(g.min_phone * 1000),
                servo_peak_loaded_nm=r3(g.servo_peak_loaded), stop_peak_nm=r3(g.stop_peak))


SCEN = dict(rest=sc_rest, park=sc_park, up=sc_up, flat=sc_flat, nose=sc_nose, fall=sc_fall, topple=sc_topple, estop=sc_estop)


def summarize(name, rows):
    n = len(rows); ok = sum(bool(r.get("ok")) for r in rows)
    out = dict(n=n, ok=ok)
    keys = sorted({k for r in rows for k, v in r.items() if isinstance(v, (int, float)) and not isinstance(v, bool)})
    for k in keys:
        v = [r[k] for r in rows if k in r]
        out[k] = dict(mean=r3(np.mean(v)), min=r3(np.min(v)), max=r3(np.max(v)))
    for k in sorted({k for r in rows for k, v in r.items() if isinstance(v, (str, bool, list)) and k != "ok"}):
        vals = {}
        for r in rows:
            key = json.dumps(r.get(k)) if isinstance(r.get(k), list) else str(r.get(k))
            vals[key] = vals.get(key, 0) + 1
        out[k] = vals
    print("%-6s %2d/%2d ok" % (name, ok, n))
    for k, v in out.items():
        if k in ("n", "ok"):
            continue
        if "mean" in v:
            print("         %-28s mean %8.3f   min %8.3f   max %8.3f" % (k, v["mean"], v["min"], v["max"]))
        else:
            print("         %-28s %s" % (k, ", ".join("%s x%d" % kv for kv in v.items())))
    return out


def main():
    arg = lambda k, d: sys.argv[sys.argv.index(k) + 1] if k in sys.argv else d
    robot = arg("--robot", "flamy")
    n = int(arg("--n", 10))
    only = arg("--only", "")
    names = [x for x in only.split(",") if x] or list(SCEN)
    res, t0 = {}, time.time()
    print("robot %s, %d randomized trials per scenario" % (robot, n))
    g = Rig(robot, 0, randomize=False)
    print("parking leg: park lean %.2f deg, leg down at q = %.1f deg, servo stall %.3f N m" % (-g.park, g.q_down, g.stall))
    for name in names:
        rows = [SCEN[name](robot, 1000 + i) for i in range(n)]
        res[name] = dict(summary=summarize(name, rows), trials=rows)
    os.makedirs(os.path.join(HERE, "build"), exist_ok=True)
    fn = os.path.join(HERE, "build", "stand_parking_study_%s.json" % robot)
    with open(fn, "w") as f:
        json.dump(dict(robot=robot, n=n, park_lean_deg=-g.park, results=res), f, indent=1)
    print("wrote %s  (%.0f s)" % (fn, time.time() - t0))


if __name__ == "__main__":
    main()
