"""Kickstand / bumper feasibility proof in raw MuJoCo (numpy only, hand-written controllers).

    python3 robots/flamy/cad/stand_feasibility.py            # all scenarios, 8 randomized trials each (~2 min)
    python3 robots/flamy/cad/stand_feasibility.py --n 3      # quicker
    python3 robots/flamy/cad/stand_feasibility.py --only getup

Uses mjcf/flat.xml (the CAD-generated flamy.xml on an empty floor).  Wheels are modelled like
sim/flamy_sim.py: velocity servos (kv 0.25) with the NEMA17 torque-speed limit (0.4 N m falling to 30 % at
70 rad/s), switched off = free-rolling.  The stand is the MJCF stand_servo (DS3218MG position servo with its
torque / speed limits).  The balance law is a full-state discrete LQR on the CAD model (training/lqr.py),
acting on a commanded wheel acceleration like the firmware (v_w += a dt), with IMU-like noise on pitch rate.

Scenarios (each randomized: floor friction 0.5-1.2, body mass +-60 g at the phone, CoM height +-10 mm,
servo torque 85-105 %, stepper torque 0.3-0.45 N m, control latency 0-10 ms, push size / rest angle jitter):
  catch      balancing, shoved backward -> |pitch| > fall_angle (40 deg) -> wheels off, stand deploys to the
             rest angle -> must end RESTING on the foot (foot + tires only touch the floor)
  getup      RESTING at alpha 20 / 45 / 60 (and 2.5 = lying on the stowed leg) -> servo pushes the body up
             toward upright, LQR takes over at pitch > -10 deg, stand stows -> balancing 4 s
  restdown   balancing -> stand to the near-upright contact angle -> wheels off, body settles on the foot ->
             servo lowers to alpha 45 / 20 at 40 deg/s -> resting
  fwdfall    balancing, shoved forward -> wheels off at 40 deg -> lands on the TPU nose bar; ok = the phone case
             never touched the floor, else its touchdown speed / drop-height equivalent and whether it landed screen down
  fwdgetup   face-down on the nose (~45 deg) -> wheel thrust (bang-bang throw, swept over accel levels,
             with and without a back-swing pump) -> LQR at pitch < 15 deg
Prints a table and writes cad/build/stand_feasibility.json (scratch, git-ignored build dir).
"""
from __future__ import annotations

import json
import math
import os
import sys

import mujoco
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
FLAT = os.path.join(PKG, "mjcf", "flat.xml")
sys.path.insert(0, os.path.join(PKG, "training"))
import lqr as LQ  # noqa: E402

MP = json.load(open(os.path.join(HERE, "mass_properties.json")))
STAND_TAB = MP["stand"]["kinematics"]
A_TAB = np.array([r["alpha_deg"] for r in STAND_TAB])
Q_TAB = np.array([r["q_deg"] for r in STAND_TAB])
R_W = 0.045
DT = 0.005
FALL_DEG = 40.0


def q_for_alpha(alpha_deg):
    """Stand angle (rad) that holds the body at alpha_deg from the ground (CAD kinematics)."""
    return math.radians(float(np.interp(alpha_deg, A_TAB, Q_TAB)))


Q_UP = q_for_alpha(84.0)        # near-upright contact angle (~6 deg lean back)


# ------------------------------------------------------------------------------------- the plant
class Plant:
    def __init__(self, rng=None, rand=True):
        self.m = mujoco.MjModel.from_xml_path(FLAT)
        self.d = mujoco.MjData(self.m)
        m = self.m
        self.bid = m.body("base_link").id
        self.la, self.ra, self.sa = (m.actuator(n).id for n in ("left_motor", "right_motor", "stand_servo"))
        self.lw, self.rw, self.sj = (m.joint(n) for n in ("left_wheel_joint", "right_wheel_joint", "stand_joint"))
        self.kv = float(m.actuator_gainprm[self.la, 0])
        self.rng = rng or np.random.default_rng(0)
        r = self.rng
        self.cfg = dict(friction=1.0, dm=0.0, dz=0.0, servo=1.0, stall=0.40, latency=0.0)
        if rand:
            self.cfg = dict(friction=r.uniform(0.5, 1.2), dm=r.uniform(-0.06, 0.06), dz=r.uniform(-0.01, 0.01),
                            servo=r.uniform(0.85, 1.05), stall=r.uniform(0.30, 0.45), latency=r.uniform(0.0, 0.010))
        floor = m.geom("floor").id
        m.geom_friction[floor, 0] = self.cfg["friction"]
        m.body_mass[self.bid] += self.cfg["dm"]
        m.body_ipos[self.bid][2] += self.cfg["dz"]
        t = MP["stand"]["servo"]["stall_torque_nm_6v"] * self.cfg["servo"]
        m.actuator_forcerange[self.sa] = (-t, t)
        mujoco.mj_setConst(m, self.d)
        self.motor_on = False
        self.v_w = 0.0                       # commanded wheel surface speed (m/s)
        self.z_w = 0.0
        self.yaw_w = 0.0
        self.stand_cmd = 0.0
        self.peak_servo = 0.0
        self.peak_impact = 0.0
        self.t = 0.0
        self._lat = []
        self.set_motor(False)

    # state
    def pitch(self):
        w, x, y, z = self.d.qpos[3:7]
        return math.asin(max(-1.0, min(1.0, 2 * (w * y - z * x))))     # + = leaning forward

    def pitch_rate(self):
        return float(self.d.qvel[4])

    def stand_q(self):
        return float(self.d.qpos[self.sj.qposadr[0]])

    def wheel_speed(self):
        return 0.5 * (self.d.qvel[self.lw.dofadr[0]] + self.d.qvel[self.rw.dofadr[0]]) * R_W

    def set_motor(self, on):
        kv = self.kv if on else 0.0
        for a in (self.la, self.ra):
            self.m.actuator_gainprm[a, 0] = kv
            self.m.actuator_biasprm[a, 2] = -kv
        if on and not self.motor_on:
            self.v_w = self.wheel_speed()
        self.motor_on = on

    def pose(self, lean_back_deg, q_stand=0.0, x=0.0):
        d = self.d
        mujoco.mj_resetDataKeyframe(self.m, d, 0)
        th = -math.radians(lean_back_deg)
        d.qpos[0] = x
        d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        d.qpos[self.sj.qposadr[0]] = q_stand
        self.stand_cmd = q_stand
        mujoco.mj_forward(self.m, d)

    def contacts(self):
        """Names of robot geoms touching the floor."""
        out = set()
        floor = self.m.geom("floor").id
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if floor in (c.geom1, c.geom2):
                g = c.geom2 if c.geom1 == floor else c.geom1
                out.add(self.m.geom(g).name)
        return out

    def case_hit(self):
        """(speed m/s, screen-down) of the phone case at the instant it touches the floor, else None."""
        if "col_case" not in self.contacts():
            return None
        g = self.m.geom("col_case").id
        v = np.zeros(6)
        mujoco.mj_objectVelocity(self.m, self.d, mujoco.mjtObj.mjOBJ_GEOM, g, v, 0)
        R = self.d.geom_xmat[g].reshape(3, 3)
        return float(np.linalg.norm(v[3:])), bool(R[2, 0] < -0.5)

    def phone_clearance(self):
        """Lowest point of the phone collision box above the floor (m)."""
        g = self.m.geom("col_phone").id
        R = self.d.geom_xmat[g].reshape(3, 3); p = self.d.geom_xpos[g]; s = self.m.geom_size[g]
        corners = [p + R @ (s * np.array([a, b, c])) for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)]
        return min(c[2] for c in corners)

    def step(self, a_cmd=None, push=0.0):
        """One 5 ms control period: a_cmd (m/s^2, wheel acceleration command) if the motors are on."""
        m, d = self.m, self.d
        if self.motor_on and a_cmd is not None:
            self._lat.append((self.t + self.cfg["latency"], a_cmd))
            a = 0.0
            while self._lat and self._lat[0][0] <= self.t + 1e-9:
                a = self._lat.pop(0)[1]
            self.v_w = max(-1.4, min(1.4, self.v_w + a * DT))
            self.z_w += self.v_w * DT
        d.ctrl[self.la] = d.ctrl[self.ra] = self.v_w / R_W if self.motor_on else 0.0
        d.ctrl[self.sa] = self.stand_cmd
        n = int(round(DT / m.opt.timestep))
        for _ in range(n):
            for act, j in ((self.la, self.lw), (self.ra, self.rw)):
                om = abs(float(d.qvel[j.dofadr[0]]))
                T = self.cfg["stall"] * max(0.3, 1.0 - om / 70.0)
                m.actuator_forcerange[act] = (-T, T)
            d.xfrc_applied[self.bid] = 0
            if push:   # at the CoM of the whole upper body (base + head bodies), like sim/flamy_sim.py
                d.xfrc_applied[self.bid, 0] = push
                ids = [self.bid] + [m.body(n).id for n in ("neck_pan", "neck_tilt")]
                c = sum(m.body_mass[i] * d.xipos[i] for i in ids) / sum(m.body_mass[i] for i in ids)
                d.xfrc_applied[self.bid, 3:] = np.cross(c - d.xipos[self.bid], d.xfrc_applied[self.bid, :3])
            mujoco.mj_step(m, d)
            self.peak_servo = max(self.peak_servo, abs(float(d.actuator_force[self.sa])))
            self.peak_impact = max(self.peak_impact, abs(float(d.qvel[4])))
        self.t += DT


# ------------------------------------------------------------------------------------- balance law
_K = None


def lqr_gain():
    global _K
    if _K is None:
        Ar, Br, _ = LQ.linearize(mjcf=FLAT)
        A, B = LQ.augment(Ar, Br)
        Q, R = LQ.default_weights()
        K, _ = LQ.lqr(A, B, Q, R)
        _K = K[0]
    return _K


def balance_a(p: Plant, rng, pitch_ref=0.0):
    K = lqr_gain()
    d = p.d
    th = p.pitch() - pitch_ref + rng.normal(0, math.radians(0.3))
    thd = p.pitch_rate() + rng.normal(0, math.radians(0.1))
    wl = d.qvel[p.lw.dofadr[0]]; wr = d.qvel[p.rw.dofadr[0]]
    x = np.array([th, thd, float(d.qvel[0]), wl, wr, p.v_w, p.z_w])
    return float(np.clip(-K @ x, -12.0, 12.0))


def run_balance(p: Plant, rng, T, push=0.0, push_t=(0.0, 0.0), until=None):
    """Balance for T s; returns False if it falls (|pitch| > FALL) - 'until' callback can stop early."""
    p.set_motor(True)
    t0 = p.t
    while p.t - t0 < T:
        f = push if push_t[0] <= p.t - t0 < push_t[1] else 0.0
        p.step(balance_a(p, rng), push=f)
        if abs(math.degrees(p.pitch())) > FALL_DEG:
            return False
        if until and until(p):
            return True
    return True


def slew_stand(p: Plant, target, rate_dps):
    s = math.radians(rate_dps) * DT
    p.stand_cmd += max(-s, min(s, target - p.stand_cmd))


def settle(p: Plant, T, stand_target=None, rate=400.0):
    for _ in range(int(T / DT)):
        if stand_target is not None:
            slew_stand(p, stand_target, rate)
        p.step()


def resting_ok(p: Plant, alpha_target=None, tol=4.0):
    c = p.contacts()
    alpha = 90.0 + math.degrees(p.pitch())      # lean back -> pitch negative
    ok = "stand_foot" in c and c <= {"left_tire", "right_tire", "stand_foot"} and abs(p.pitch_rate()) < 0.05
    if alpha_target is not None:
        ok = ok and abs(alpha - alpha_target) < tol
    return ok, alpha, c


# ------------------------------------------------------------------------------------- scenarios
def sc_catch(rng, alpha):
    p = Plant(rng)
    p.pose(0.0)
    run_balance(p, rng, 1.0)
    push = -rng.uniform(15.0, 30.0)                     # backward shove (N) at the body CoM for 0.2 s
    fell = not run_balance(p, rng, 3.0, push=push, push_t=(0.0, 0.2))
    if not fell:
        return dict(ok=False, note="did not fall")
    rate_at_detect = abs(p.pitch_rate())
    p.set_motor(False)                                  # supervisor: motors off, stand catch
    # catch: full servo speed to the rest angle, but never above alpha 45 (a high stand would throw the body
    # forward over the wheels); then slew to the requested rest angle at 40 deg/s once it is resting
    p.stand_cmd = q_for_alpha(min(alpha, 45.0))         # servo runs at its own speed limit
    settle(p, 1.2)
    settle(p, 1.5, stand_target=q_for_alpha(alpha), rate=40.0)
    ok, a, c = resting_ok(p, alpha, tol=6.0)
    return dict(ok=ok, alpha=a, contacts=sorted(c), rate_detect_dps=math.degrees(rate_at_detect),
                peak_servo_nm=p.peak_servo, phone_mm=1000 * p.phone_clearance())


def sc_getup(rng, alpha, wheels_help=False):
    p = Plant(rng)
    a0 = alpha + rng.uniform(-1.0, 1.0)
    p.pose(90.0 - a0, q_for_alpha(a0) if a0 > MP["stand"]["rest_alpha_stowed_deg"] else 0.0)
    settle(p, 1.0)
    ok0, a_start, _ = resting_ok(p)
    p.peak_servo = 0.0
    t0 = p.t
    # phase stand_push: slew the stand to the near-upright contact angle at 90 deg/s
    while p.t - t0 < 4.0:
        slew_stand(p, Q_UP + math.radians(4), 90.0)
        if wheels_help and math.degrees(p.pitch()) < -30:
            p.set_motor(True); p.step(-4.0)            # roll the axle toward the foot
        else:
            p.set_motor(False); p.step()
        if math.degrees(p.pitch()) > -10.0:
            break
    t_push = p.t - t0
    if math.degrees(p.pitch()) <= -10.0:
        return dict(ok=False, note="stand push stalled at pitch %.1f" % math.degrees(p.pitch()), peak_servo_nm=p.peak_servo)
    # phase swing_up/catch: LQR on, stand stows at 200 deg/s
    p.set_motor(True)
    p.v_w = 0.0; p.z_w = 0.0
    t1 = p.t
    while p.t - t1 < 4.0:
        slew_stand(p, 0.0, 200.0)
        p.step(balance_a(p, rng))
        if abs(math.degrees(p.pitch())) > FALL_DEG:
            return dict(ok=False, note="fell after handover", t_push=t_push, peak_servo_nm=p.peak_servo)
    ok = abs(math.degrees(p.pitch())) < 5.0 and "stand_foot" not in p.contacts() and p.stand_q() < 0.1
    return dict(ok=ok, start_alpha=a_start, t_push_s=t_push, peak_servo_nm=p.peak_servo,
                final_pitch=math.degrees(p.pitch()), drift_m=float(p.d.qpos[0]))


def sc_restdown(rng, alpha):
    p = Plant(rng)
    p.pose(0.0)
    run_balance(p, rng, 1.0)
    # phase lower: stand out to the near-upright contact angle while balancing (0.6 s), then ramp the
    # balancer's pitch reference back (-4 deg/s up to -10 deg) so the body leans onto the foot; wheels off at
    # the first foot contact -> body settles on the stand
    t0 = p.t
    while p.t - t0 < 0.6:
        slew_stand(p, Q_UP, 200.0)
        p.step(balance_a(p, rng))
    t0 = p.t
    while p.t - t0 < 3.0 and "stand_foot" not in p.contacts():
        p.step(balance_a(p, rng, pitch_ref=-math.radians(min(10.0, 4.0 * (p.t - t0)))))
    p.set_motor(False)
    settle(p, 0.6)
    p.peak_servo = 0.0
    settle(p, 4.0, stand_target=q_for_alpha(alpha), rate=40.0)
    settle(p, 0.5)
    ok, a, c = resting_ok(p, alpha, tol=4.0)
    return dict(ok=ok, alpha=a, contacts=sorted(c), peak_servo_nm=p.peak_servo, phone_mm=1000 * p.phone_clearance())


def sc_fwdfall(rng, push_lo, push_hi, wheel_catch=False):
    """Forward fall.  wheel_catch=False: motors off at the fall angle (contract).  True: past the fall angle
    the wheels keep driving forward at 10 m/s^2 (a 'catch' throw) and LQR resumes below 15 deg."""
    p = Plant(rng)
    if push_hi <= 0:                                    # slow topple: motors cut while leaning 2-5 deg forward
        p.pose(-rng.uniform(2.0, 5.0))
        while math.degrees(p.pitch()) < FALL_DEG:
            p.step()
        p.set_motor(True); p.v_w = p.wheel_speed(); p.z_w = 0.0
    else:
        p.pose(0.0)
        run_balance(p, rng, 1.0)
        if run_balance(p, rng, 3.0, push=rng.uniform(push_lo, push_hi), push_t=(0.0, 0.2)):
            return dict(ok=False, note="did not fall")
    rate = math.degrees(abs(p.pitch_rate()))
    min_phone = 1.0
    recovered = False
    hit = [None]

    def note_hit():
        h = p.case_hit() if hit[0] is None else None
        if h:
            hit[0] = h
    if wheel_catch:
        t0 = p.t
        while p.t - t0 < 1.0 and math.degrees(p.pitch()) > 15.0:
            p.step(10.0)
            min_phone = min(min_phone, p.phone_clearance())
            note_hit()
        if math.degrees(p.pitch()) <= 15.0:
            p.z_w = 0.0
            recovered = run_balance(p, rng, 3.0)
    if not recovered:
        p.set_motor(False)
        for _ in range(int(2.0 / DT)):
            p.step()
            min_phone = min(min_phone, p.phone_clearance())
            note_hit()
    c = p.contacts()
    psi = math.degrees(p.pitch())
    on_nose = "col_bumper" in c and c <= {"left_tire", "right_tire", "col_bumper"}
    # The phone sits in a case (col_case) whose lip keeps the glass off the floor: the head may land on the case.
    # ok = the case never touched the floor; otherwise case_hit_mps = its speed at touchdown (a phone-drop
    # equivalent: h = v^2 / 2g) and screen_down = it landed on the lip side.  min_phone_mm is the bare phone box
    # (negative values while the case sinks into MuJoCo's soft contact on a hard hit).
    v_hit, screen_down = hit[0] if hit[0] else (0.0, False)
    ok = hit[0] is None
    return dict(ok=ok, recovered=float(recovered), on_nose=float(on_nose), rest_deg=psi, rate_detect_dps=rate,
                min_phone_mm=1000 * min_phone, case_hit_mps=v_hit, drop_equiv_cm=100 * v_hit ** 2 / (2 * 9.81),
                screen_down=float(screen_down), contacts=sorted(c))


def fwd_getup_try(rng, a_throw, pump, cfg_rng, start=-48.5):
    p = Plant(cfg_rng)
    p.pose(start)
    settle(p, 0.8)
    p.set_motor(True); p.v_w = 0.0; p.z_w = 0.0
    t0 = p.t
    if pump:                                             # back-swing: drive backward 0.15 s, then throw
        while p.t - t0 < 0.15:
            p.step(-a_throw)
    t0 = p.t
    caught = False
    while p.t - t0 < 1.2:
        if math.degrees(p.pitch()) < 15.0:
            caught = True
            break
        p.step(a_throw)
    if not caught:
        return False, math.degrees(p.pitch())
    p.z_w = 0.0
    ok = run_balance(p, rng, 3.0)
    return ok and abs(math.degrees(p.pitch())) < 8.0, math.degrees(p.pitch())


def sc_fwdgetup(rng, n):
    rows = []
    for start, label in ((-48.5, "nose 47"), (-82.0, "nose+guard 79")):
        for pump in (False, True):
            for a in (6.0, 10.0, 15.0, 20.0, 30.0, 45.0):
                res = [fwd_getup_try(rng, a, pump, np.random.default_rng(int(rng.integers(1 << 30))), start) for _ in range(n)]
                rows.append(dict(start=label, pump=pump, a_throw=a, success=sum(r[0] for r in res) / n,
                                 min_pitch_reached=min(r[1] for r in res)))
    return rows


# ------------------------------------------------------------------------------------- main
def summarize(name, res, keys):
    ok = sum(r["ok"] for r in res)
    stats = {}
    for k in keys:
        v = [r[k] for r in res if k in r and isinstance(r[k], (int, float))]
        if v:
            stats[k] = (round(min(v), 2), round(max(v), 2))
    print(f"  {name:<34} {ok}/{len(res)}  " + "  ".join(f"{k} {lo}..{hi}" for k, (lo, hi) in stats.items()))
    notes = sorted({r.get("note") for r in res if r.get("note")})
    if notes:
        print("      notes:", "; ".join(notes))
    return dict(name=name, success=ok / len(res), n=len(res), ranges=stats, notes=notes)


def main():
    n = int(sys.argv[sys.argv.index("--n") + 1]) if "--n" in sys.argv else 8
    only = sys.argv[sys.argv.index("--only") + 1] if "--only" in sys.argv else None
    rng = np.random.default_rng(7)
    out = {}
    print("Flamy kickstand feasibility (MuJoCo %s, %d randomized trials each)" % (mujoco.__version__, n))
    print("  K_lqr =", np.round(lqr_gain(), 3).tolist())
    if only in (None, "catch"):
        for al in (45.0, 60.0, 20.0):
            out[f"catch_a{al:.0f}"] = summarize(f"(a) backward fall caught, alpha {al:.0f}", [sc_catch(rng, al) for _ in range(n)],
                                                ["alpha", "rate_detect_dps", "peak_servo_nm", "phone_mm"])
    if only in (None, "getup"):
        for al in (2.5, 20.0, 45.0, 60.0):
            out[f"getup_a{al:g}"] = summarize(f"(b) get-up from resting alpha {al:g}", [sc_getup(rng, al) for _ in range(n)],
                                              ["start_alpha", "t_push_s", "peak_servo_nm", "final_pitch", "drift_m"])
    if only in (None, "restdown"):
        for al in (45.0, 20.0, 60.0):
            out[f"restdown_a{al:.0f}"] = summarize(f"(c) rest-down to alpha {al:.0f}", [sc_restdown(rng, al) for _ in range(n)],
                                                   ["alpha", "peak_servo_nm", "phone_mm"])
    if only in (None, "fwdfall"):
        for lo, hi, tag in ((0.0, 0.0, "slow topple"), (15.0, 30.0, "shove 15-30 N")):
            for wc in (False, True):
                out[f"fwdfall_{tag}_{wc}"] = summarize(
                    f"(d) fwd fall {tag}, {'wheel catch' if wc else 'motors off'}",
                    [sc_fwdfall(rng, lo, hi, wc) for _ in range(n)],
                    ["recovered", "on_nose", "rest_deg", "case_hit_mps", "drop_equiv_cm", "screen_down"])
    if only in (None, "fwdgetup"):
        rows = sc_fwdgetup(rng, max(2, n // 2))
        print("  (d) get-up from face-down with wheel thrust only (a_throw = wheel accel command until pitch < 15 deg):")
        for r in rows:
            print(f"      from {r['start']:<14} pump={r['pump']!s:<5} a_throw {r['a_throw']:4.0f} m/s^2  success {r['success']:.2f}  "
                  f"min pitch reached {r['min_pitch_reached']:.1f} deg")
        out["fwdgetup"] = rows
    os.makedirs(os.path.join(HERE, "build"), exist_ok=True)
    with open(os.path.join(HERE, "build", "stand_feasibility.json"), "w") as f:
        json.dump(out, f, indent=1, default=str)


if __name__ == "__main__":
    main()
