"""CrabSim - "virtual firmware" twin of the Crab radial hexapod in MuJoCo.

Implements protocol/SIM_INTERFACE.md.  The firmware half (planned C++ in robots/crab/firmware) is
written here first, as plain Python with no MuJoCo calls, so it can be ported line by line:

  CrabKinematics   leg geometry + analytic 3-DOF IK / FK (coxa yaw, femur pitch, tibia pitch)
  GaitEngine       tripod / ripple / wave gaits: body-frame foot trajectories for a body twist
                   (vx, vy, w), swing with step_height, stride-limited cycle adaptation, smooth stop,
                   attitude levelling from the IMU
  MoveRunner       crab_moves.py: 20 expressive moves ("emotes", SKILL 32-51) played while standing
  Supervisor       IDLE -> ARMED_WAIT (stand-up) -> ACTIVE; DISARM sits down; ESTOP latches (limp);
                   FALLEN on tip-over (auto re-stand when upright while armed); owner / TTL / cmd timeout
  CrabSim.handle   FWP1 dispatch (HELLO -> INFO + PARAMs, PARAM_SET/GET/SAVE with the crab's own table)

The physics half is MuJoCo with the CAD-derived model robots/crab/mjcf/scene.xml: 18 position servos
(Feetech STS3215 12 V variant: kp 20 N m/rad, +-2.94 N m with a torque-speed derating, 4.7 rad/s), foot spheres with
friction, IMU sensors, and a height-field terrain (set_terrain).

Frames: base_link at the body centre, x forward (the phone's rear camera), y left, z up.
Leg i sits at leg_angles_deg[i] (30, 90, ... 330), joints in manifest order legN_coxa/femur/tibia.
Joint zero = leg straight and flat (the "fully stretched" circle); femur + lifts, tibia + folds down.
"""
from __future__ import annotations

import json
import math
import os
import struct
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG = os.path.dirname(_HERE)                                   # robots/<id>
_REPO = os.path.dirname(os.path.dirname(_PKG))
try:
    from perceptx_studio import protocol                        # Studio puts studio/ on sys.path
except ImportError:  # plain script / training: find studio/ from the repo
    sys.path.insert(0, os.path.join(_REPO, "studio"))
    from perceptx_studio import protocol  # type: ignore

P = protocol
if _HERE not in sys.path:                                       # sibling module (Studio imports this file by path)
    sys.path.insert(0, _HERE)
import crab_moves as moves  # noqa: E402

_ROOT = _REPO
CRAB_DIR = _PKG
DEFAULT_MJCF = os.path.join(CRAB_DIR, "mjcf", "scene.xml")
MASS_PROPS = os.path.join(CRAB_DIR, "cad", "mass_properties.json")

G = 9.80665
CONTROL_HZ = 100                   # servo sync-write rate on the 1 Mbaud bus (18 servos)
FW_VERSION = "sim-crab-0.2.0"
ROBOT_NAME = "Crab-SIM"
MAX_TTL_MS = 1000
PHONE_PRIORITY_MS = 1000
FALL_DEG = 45.0                    # |roll| or |pitch| beyond this = tipped over
UPRIGHT_DEG = 12.0
REARM_UPRIGHT_MS = 1000
CAL_MS = 2000
LIN_ACCEL_MM_S2 = 400.0            # setpoint ramps
ANG_ACCEL_RAD_S2 = 3.0
LOW_BATT_MV = 10500.0              # 3S Li-ion
LOW_BATT_HOLD_MS = 2000
LOW_BATT_SPEED_SCALE = 0.5
SERVO_MAX_SPEED = 4.7              # rad/s goal slew, just under the no-load speed of the STS3215 12 V variant (0.222 s / 60 deg = 4.72)
SERVO_STALL_NM = 2.94              # N m: 30 kg cm, STS3215 12 V variant (ST-3215-C018) at 12 V (robots/parts/sts3215)
SIT_HEIGHT_MM = 62.0               # body centre height when sitting on the belly pod
STAND_FOOT_RADIUS_MM = 220.0       # nominal foot circle (from the body centre)
PREPOSE_S, STANDUP_S, SITDOWN_S = 0.8, 1.6, 1.4

# setup / maintenance skills (robot.yaml `skills:`, PROTOCOL.md "Setup skills"): SKILL id -> name.
# Mirrors robots/crab/firmware/src/setup_skills.cpp. Each ends with the LOG line
# "skill <name> done PASS|FAIL <summary>" (Studio's setup_action finish signal).
SETUP_SKILLS = {64: "imu_check", 65: "servo_scan", 66: "zero_pose", 67: "stand_test"}
IMU_CHECK_S = 1.0
IMU_STILL_BIAS_DPS = 1.0
IMU_STILL_NOISE_DPS = 0.5
SCAN_PING_S = 0.04                 # one STS ping + 3 register reads per servo
SERVO_STEPS_PER_REV = 4096         # STS3215 position units, 2048 = horn centre
SERVO_VOLT_RANGE = (9.0, 13.0)     # V, a 3S pack at the servo
SERVO_TEMP_MAX_C = 60.0
ZERO_MOVE_S = 1.5
ZERO_HOLD_DEFAULT_S = 60
STAND_HOLD_S = 3.0
STAND_TILT_MAX_DEG = 10.0

# FSM states (protocol.STATES) and faults
S_BOOT, S_IDLE, S_ARMED_WAIT, S_FALLEN, S_ESTOP, S_CALIBRATING, S_ACTIVE = 0, 1, 2, 4, 5, 7, 8
F_IMU, F_LOW_BATT, F_CMD_TIMEOUT, F_TILT, F_MOTOR, F_BROWNOUT = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
ACK_OK, ACK_REFUSED, ACK_BAD_PAYLOAD, ACK_NOT_OWNER = 0, 1, 2, 3
M_IDLE, M_BALANCE, M_WHEELS_TEST, M_CALIBRATE = 0, 1, 2, 3

GAITS = {  # duty factor, phase offset per leg (leg order = manifest)
    # tripod: legs 0,2,4 (30/150/270 deg) and 1,3,5 alternate
    0: ("tripod", 0.5, [0.0, 0.5, 0.0, 0.5, 0.0, 0.5]),
    # ripple: two legs in the air, never neighbours (time slots 0,2,5,3,1,4 sixths around the body)
    1: ("ripple", 2.0 / 3.0, [k / 6.0 for k in (0, 2, 5, 3, 1, 4)]),
    # wave: one leg at a time, same non-neighbour order
    2: ("wave", 5.0 / 6.0, [k / 6.0 for k in (0, 2, 5, 3, 1, 4)]),
}

# param table fallback (the manifest robots/crab/robot.yaml `params:` list is authoritative)
_PARAMS_FALLBACK = {
    32: ("gait", 0, 0, 2), 33: ("step_height_mm", 35, 10, 70), 34: ("stride_mm", 60, 10, 110),
    35: ("body_height_mm", 110, 60, 160), 36: ("cycle_s", 0.9, 0.4, 3.0), 37: ("max_speed_mm_s", 150, 20, 300),
    38: ("max_turn_mrad_s", 800, 100, 2000), 39: ("cmd_timeout_ms", 500, 100, 5000),
}


def load_param_table(path: Optional[str] = None) -> Dict[int, Tuple[str, float, float, float]]:
    try:
        import yaml  # type: ignore
        y = yaml.safe_load(open(path or os.path.join(CRAB_DIR, "robot.yaml")))
        t = {int(p["id"]): (str(p["name"]), float(p["default"]), float(p["min"]), float(p["max"])) for p in y["params"]}
        return t or dict(_PARAMS_FALLBACK)
    except Exception:
        return dict(_PARAMS_FALLBACK)


def load_joint_names(path: Optional[str] = None) -> List[str]:
    try:
        import yaml  # type: ignore
        return list(yaml.safe_load(open(path or os.path.join(CRAB_DIR, "robot.yaml")))["joints"])
    except Exception:
        return [f"leg{i}_{j}" for i in range(6) for j in ("coxa", "femur", "tibia")]


PARAMS = load_param_table()
PARAM_IDS = {v[0]: k for k, v in PARAMS.items()}
JOINT_NAMES = load_joint_names()


def clampf(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def approach(x, target, step):
    return min(x + step, target) if x < target else max(x - step, target)


def smoothstep(s):
    s = clampf(s, 0.0, 1.0)
    return s * s * (3.0 - 2.0 * s)


def wrap_pi(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# =============================================================================== kinematics
class CrabKinematics:
    """Leg geometry in metres. K = mass_properties.json['kinematics'] (or derived from the MJCF)."""

    def __init__(self, K: dict):
        self.K = K
        self.angles = np.radians(np.asarray(K["leg_angles_deg"], float))
        self.rc, _, self.zc = K["coxa_joint_xyz_m"]
        self.cl, _, self.fdz = K["femur_joint_xyz_m"]
        self.fl = K["tibia_joint_xyz_m"][0]
        self.tl = K["foot_xyz_m"][0]
        self.foot_r = K["foot_radius_m"]
        self.cos, self.sin = np.cos(self.angles), np.sin(self.angles)
        self.coxa_xy = np.stack([self.rc * self.cos, self.rc * self.sin], 1)

    @staticmethod
    def from_file(path: str = MASS_PROPS) -> "CrabKinematics":
        return CrabKinematics(json.load(open(path))["kinematics"])

    def ik(self, i: int, p) -> Tuple[np.ndarray, bool]:
        """Foot-cap centre p (base frame, m) -> (coxa, femur, tibia) rad, reachable flag."""
        dx, dy = p[0] - self.coxa_xy[i, 0], p[1] - self.coxa_xy[i, 1]
        c, s = self.cos[i], self.sin[i]
        lx, ly = c * dx + s * dy, -s * dx + c * dy
        q1 = math.atan2(ly, lx)
        h = math.hypot(lx, ly) - self.cl
        v = p[2] - self.zc - self.fdz
        fl, tl = self.fl, self.tl
        D2 = h * h + v * v
        cb = (D2 - fl * fl - tl * tl) / (2 * fl * tl)
        ok = -1.0 <= cb <= 1.0
        b = math.acos(clampf(cb, -1.0, 1.0))
        a = math.atan2(v, h) + math.atan2(tl * math.sin(b), fl + tl * math.cos(b))
        return np.array([q1, a, b]), ok

    def fk(self, i: int, q) -> np.ndarray:
        q1, a, b = q
        r = self.cl + self.fl * math.cos(a) + self.tl * math.cos(a - b)
        z = self.zc + self.fdz + self.fl * math.sin(a) + self.tl * math.sin(a - b)
        th = self.angles[i] + q1
        return np.array([self.coxa_xy[i, 0] + r * math.cos(th), self.coxa_xy[i, 1] + r * math.sin(th), z])

    def neutral(self, radius_m: float, height_m: float) -> np.ndarray:
        """Foot-cap centres on a circle of `radius_m` with the body centre `height_m` above flat ground."""
        z = -(height_m - self.foot_r)
        return np.stack([radius_m * self.cos, radius_m * self.sin, np.full(6, z)], 1)

    def ik_all(self, feet) -> Tuple[np.ndarray, bool]:
        q = np.zeros(18)
        ok = True
        for i in range(6):
            qi, o = self.ik(i, feet[i])
            q[3 * i:3 * i + 3] = qi
            ok &= o
        return q, ok


# =============================================================================== gait engine
class GaitEngine:
    """Body-frame foot trajectories for a commanded body twist (vx, vy m/s, w rad/s)."""

    def __init__(self, kin: CrabKinematics, foot_radius_m: float = STAND_FOOT_RADIUS_MM / 1000.0):
        self.kin = kin
        self.R = foot_radius_m
        self.gait = 0
        self.pending_gait = None
        self.reset(0.11)

    def reset(self, height_m: float, feet=None):
        self.height = height_m
        self.p0 = self.kin.neutral(self.R, height_m)
        self.feet = self.p0.copy() if feet is None else np.array(feet, float)
        self.phase = 0.0
        self.swing = np.zeros(6, bool)
        self.lift_off = self.feet.copy()
        self.lift_scale = 0.0
        self.frozen = True
        self.level = np.zeros(2)       # integrated (pitch, roll) levelling, rad
        self.twist = np.zeros(3)       # realised (vx, vy, w)
        self.cycle_eff = 0.9

    @property
    def name(self) -> str:
        return GAITS[self.gait][0]

    def set_gait(self, g: int):
        g = int(clampf(round(g), 0, 2))
        if g == self.gait:
            self.pending_gait = None
        elif self.frozen:
            self.gait, self.pending_gait = g, None
        else:
            self.pending_gait = g

    def limit_twist(self, v, w, stride_m, cycle_s, duty):
        """Scale the cycle (down to 0.4 s) and then the twist so no foot travels more than `stride_m`
        during stance.  Returns (vx, vy, w, cycle)."""
        p0 = self.p0[:, :2]
        vel = np.stack([v[0] - w * p0[:, 1], v[1] + w * p0[:, 0]], 1)
        dmax = float(np.max(np.linalg.norm(vel, axis=1))) * duty * cycle_s
        cyc = cycle_s
        if dmax > stride_m:
            cyc = max(0.4, cycle_s * stride_m / dmax)
            dmax2 = dmax * cyc / cycle_s
            if dmax2 > stride_m:
                k = stride_m / dmax2
                v, w = (v[0] * k, v[1] * k), w * k
        return v[0], v[1], w, cyc

    def update(self, dt, vx, vy, w, cfg: dict, attitude=(0.0, 0.0), level_gain=0.0):
        """Advance the gait by dt.  cfg: step_height_mm, stride_mm, body_height_mm, cycle_s.
        attitude = measured (pitch, roll) rad for levelling.  Returns the 18 foot targets (6x3)."""
        name, duty, offs = GAITS[self.gait]
        # body height: slew to the parameter (40 mm/s)
        self.height = approach(self.height, cfg["body_height_mm"] / 1000.0, 0.04 * dt)
        self.p0 = self.kin.neutral(self.R, self.height)
        z_st = self.p0[0, 2]
        vx, vy, w, cyc = self.limit_twist((vx, vy), w, cfg["stride_mm"] / 1000.0, cfg["cycle_s"], duty)
        self.cycle_eff = cyc
        cmd_zero = abs(vx) < 1e-4 and abs(vy) < 1e-4 and abs(w) < 1e-3
        dev = np.linalg.norm(self.feet[:, :2] - self.p0[:, :2], axis=1)
        settled = cmd_zero and float(dev.max()) < 0.004
        if settled:
            self.lift_scale = max(0.0, self.lift_scale - dt / 0.25)
            if self.lift_scale <= 0.0:
                self.frozen = True
        else:
            if self.frozen:
                self.frozen = False
            self.lift_scale = min(1.0, self.lift_scale + dt / 0.12)
        if self.frozen and self.pending_gait is not None:
            self.gait, self.pending_gait = self.pending_gait, None
            name, duty, offs = GAITS[self.gait]
        if not self.frozen:
            self.phase = (self.phase + dt / cyc) % 1.0
        h = cfg["step_height_mm"] / 1000.0 * self.lift_scale
        T_st = duty * cyc
        p0 = self.p0
        for i in range(6):
            ph = (self.phase + offs[i]) % 1.0
            in_swing = (ph >= duty) and not self.frozen
            x, y = self.feet[i, 0], self.feet[i, 1]
            if not in_swing:
                if not self.frozen:   # stance: the foot stays on the ground while the body moves
                    self.feet[i, 0] = x - (vx - w * y) * dt
                    self.feet[i, 1] = y - (vy + w * x) * dt
                self.feet[i, 2] = z_st
            else:
                if not self.swing[i]:
                    self.lift_off[i] = self.feet[i]
                s = (ph - duty) / (1.0 - duty)
                # touchdown target: half a stance stroke ahead of neutral
                tx = p0[i, 0] + 0.5 * T_st * (vx - w * p0[i, 1])
                ty = p0[i, 1] + 0.5 * T_st * (vy + w * p0[i, 0])
                sx = smoothstep((s - 0.08) / 0.84)
                self.feet[i, 0] = self.lift_off[i, 0] + (tx - self.lift_off[i, 0]) * sx
                self.feet[i, 1] = self.lift_off[i, 1] + (ty - self.lift_off[i, 1]) * sx
                self.feet[i, 2] = z_st + h * math.sin(math.pi * s)
            self.swing[i] = in_swing
        self.twist[:] = (0.0, 0.0, 0.0) if self.frozen else (vx, vy, w)
        # attitude levelling (integral on the IMU pitch / roll), applied as per-leg height offsets
        if level_gain > 0:
            self.level += level_gain * np.asarray(attitude, float) * dt
            self.level = np.clip(self.level, -math.radians(12), math.radians(12))
        else:
            self.level *= max(0.0, 1.0 - 2.0 * dt)
        out = self.feet.copy()
        lp, lr = self.level
        out[:, 2] += -out[:, 0] * math.sin(lp) + out[:, 1] * math.sin(lr)
        return out

    # helpers for renders / docs
    def stand_joints(self, height_mm=None):
        return self.kin.ik_all(self.kin.neutral(self.R, (height_mm or 110.0) / 1000.0))[0]


class PoseHelper:
    """Small facade used by robots/crab/cad/render.py (and docs) to get poses from the real engine."""

    def __init__(self, kin: CrabKinematics):
        self.kin = kin
        self.K = kin.K
        self.body_height_mm = float(PARAMS[35][1])

    def stand_joints(self, H_mm=None):
        return GaitEngine(self.kin).stand_joints(H_mm or self.body_height_mm)

    def sample_pose(self, vx=0.0, vy=0.0, w=0.0, gait=0, phase=0.25, warm_cycles=2.0):
        cfg = {PARAMS[k][0]: PARAMS[k][1] for k in PARAMS}
        g = GaitEngine(self.kin)
        g.gait = gait
        g.reset(cfg["body_height_mm"] / 1000.0)
        dt = 0.01
        t_end = warm_cycles * cfg["cycle_s"]
        t = 0.0
        while t < t_end or abs(((g.phase - phase + 0.5) % 1.0) - 0.5) > 0.006:
            feet = g.update(dt, vx, vy, w, cfg)
            t += dt
            if t > t_end + 5:
                break
        return self.kin.ik_all(feet)[0]


def load_kinematics(path: str = MASS_PROPS) -> PoseHelper:
    return PoseHelper(CrabKinematics.from_file(path))


# =============================================================================== supervisor
class Supervisor:
    """Crab safety state machine (time in integer ms).  Mirrors Flamy's safety::Supervisor where the
    rules are shared (ownership, phone priority, TTL, cmd timeout, ESTOP latch)."""

    def __init__(self, cfg_fn):
        self.cfg = cfg_fn
        self.begin(0)

    def begin(self, now):
        self.state = S_IDLE
        self.faults = 0
        self.owner = 0
        self.armed = False
        self.last_rx = [0] * 6
        self.seen = [False] * 6
        self.target = [0.0, 0.0, 0.0]          # vx, vy mm/s, w mrad/s
        self.cmd = [0.0, 0.0, 0.0]
        self.drive_expiry = 0
        self.drive_active = False
        self.upright_timing, self.upright_since = False, 0
        self.low_timing, self.low_since = False, 0
        self.cal_until = 0
        self.event = "boot complete"
        self.request = None                    # "stand" | "sit" | "limp" for the motion layer

    def enter(self, st):
        if st == self.state:
            return
        self.state = st
        self.upright_timing = False
        if st != S_ACTIVE:
            self.target = [0.0, 0.0, 0.0]
            self.drive_active = False

    def seen_recently(self, now, src, window):
        return 0 < src <= 5 and self.seen[src] and now - self.last_rx[src] < window

    def claim_allowed(self, now, src, force):
        return force or src == P.SRC_PHONE or not self.seen_recently(now, P.SRC_PHONE, PHONE_PRIORITY_MS)

    def do_arm(self, now, src, on):
        if not on:
            if self.owner not in (0, src):
                return ACK_NOT_OWNER
            self.armed = False
            if self.state in (S_ACTIVE, S_ARMED_WAIT):
                self.request = "sit"
                self.event = "disarmed: sitting down"
            elif self.state == S_FALLEN:
                self.faults &= ~F_TILT & 0xFF
                self.event = "disarmed"
            if self.state not in (S_ESTOP, S_CALIBRATING):
                self.enter(S_IDLE)
            return ACK_OK
        if self.owner != src:
            if self.owner != 0 and not self.claim_allowed(now, src, False):
                self.event = "arm refused: phone has priority"
                return ACK_NOT_OWNER
            self.owner = src
        if self.faults & (F_IMU | F_MOTOR):
            self.event = "arm refused: IMU/servo fault"
            return ACK_REFUSED
        if self.faults & F_LOW_BATT:
            self.event = "arm refused: low battery"
            return ACK_REFUSED
        if self.state == S_CALIBRATING:
            self.event = "arm refused: calibrating"
            return ACK_REFUSED
        self.faults &= ~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT) & 0xFF
        self.armed = True
        if self.state in (S_IDLE, S_ESTOP, S_FALLEN):
            self.enter(S_ARMED_WAIT)
            self.request = "stand"
            self.event = "armed: standing up"
        return ACK_OK

    def do_mode(self, now, src, m):
        if m > M_CALIBRATE:
            return ACK_BAD_PAYLOAD
        if self.owner not in (0, src):
            return ACK_NOT_OWNER
        if m == M_IDLE:
            return self.do_arm(now, src, False)
        if m == M_WHEELS_TEST:
            self.event = "mode refused: the crab has no wheels test"
            return ACK_REFUSED
        if m == M_CALIBRATE:
            if self.state != S_IDLE or self.armed:
                self.event = "calibrate refused: disarm first"
                return ACK_REFUSED
            self.enter(S_CALIBRATING)
            self.cal_until = now + CAL_MS
            self.event = "calibrating IMU: keep the robot still"
            return ACK_OK
        return ACK_OK                                   # M_BALANCE = normal walking mode

    def on_frame(self, now, src, typ, payload: bytes) -> Tuple[bool, int]:
        if typ == P.ESTOP:
            self.armed = False
            self.enter(S_ESTOP)
            self.request = "limp"
            self.event = "ESTOP"
            if 0 < src <= 5:
                self.last_rx[src] = now
                self.seen[src] = True
            return True, ACK_OK
        if src not in (1, 2, 5):
            return False, ACK_REFUSED
        self.last_rx[src] = now
        self.seen[src] = True
        if src == self.owner:
            self.faults &= ~F_CMD_TIMEOUT & 0xFF
        n = len(payload)
        if typ in (P.DRIVE, P.DRIVE3):
            if (typ == P.DRIVE and n != 6) or (typ == P.DRIVE3 and n != 8):
                return True, ACK_BAD_PAYLOAD
            if typ == P.DRIVE:
                vx, w, ttl = struct.unpack("<hhH", payload)
                vy = 0
            else:
                vx, vy, w, ttl = struct.unpack("<hhhH", payload)
            if self.owner == 0 or src != self.owner:
                return True, ACK_NOT_OWNER
            if self.state == S_ESTOP:
                return False, ACK_REFUSED
            c = self.cfg()
            vmax, wmax = c["max_speed_mm_s"], c["max_turn_mrad_s"]
            sp = math.hypot(vx, vy)
            k = min(1.0, vmax / sp) if sp > 0 else 1.0
            self.target = [vx * k, vy * k, clampf(float(w), -wmax, wmax)]
            ttl = min(ttl, MAX_TTL_MS)
            self.drive_expiry = now + ttl
            self.drive_active = ttl > 0
            return False, ACK_OK
        if typ in (P.ARM, P.MODE, P.CLAIM):
            if n != 1:
                return True, ACK_BAD_PAYLOAD
            b = payload[0]
            if typ == P.ARM:
                return True, self.do_arm(now, src, b)
            if typ == P.MODE:
                return True, self.do_mode(now, src, b)
            if self.owner == src:
                return True, ACK_OK
            if not self.claim_allowed(now, src, b != 0):
                self.event = "claim refused: phone has priority (use force)"
                return True, ACK_REFUSED
            self.owner = src
            self.target = [0.0, 0.0, 0.0]
            self.drive_active = False
            self.event = "ownership transferred"
            return True, ACK_OK
        return False, ACK_OK

    def stood_up(self):
        if self.state == S_ARMED_WAIT and self.armed:
            self.enter(S_ACTIVE)
            self.event = "standing: ready to walk"

    def tick(self, now, dt, roll_deg, pitch_deg, vbat_mv):
        c = self.cfg()
        if vbat_mv < LOW_BATT_MV:
            if not self.low_timing:
                self.low_timing, self.low_since = True, now
            if not (self.faults & F_LOW_BATT) and now - self.low_since >= LOW_BATT_HOLD_MS:
                self.faults |= F_LOW_BATT
                self.event = "low battery"
        else:
            self.low_timing = False
        if self.owner != 0 and self.seen[self.owner] and now - self.last_rx[self.owner] > c["cmd_timeout_ms"]:
            if not (self.faults & F_CMD_TIMEOUT):
                self.event = "command timeout: standing still"
            self.faults |= F_CMD_TIMEOUT
        tilt = max(abs(roll_deg), abs(pitch_deg))
        if self.state in (S_ACTIVE, S_ARMED_WAIT) and tilt > FALL_DEG:
            self.faults |= F_TILT
            self.enter(S_FALLEN)
            self.request = "limp"
            self.event = "fallen: servos off"
        elif self.state == S_FALLEN:
            if self.armed and tilt < UPRIGHT_DEG:
                if not self.upright_timing:
                    self.upright_timing, self.upright_since = True, now
                if now - self.upright_since >= REARM_UPRIGHT_MS:
                    self.faults &= ~F_TILT & 0xFF
                    self.enter(S_ARMED_WAIT)
                    self.request = "stand"
                    self.event = "upright again: standing up"
            else:
                self.upright_timing = False
        elif self.state == S_CALIBRATING and now >= self.cal_until:
            self.enter(S_IDLE)
            self.faults &= ~F_IMU & 0xFF
            self.event = "IMU calibration done"
        tgt = [0.0, 0.0, 0.0]
        if self.state == S_ACTIVE and self.drive_active and now - self.drive_expiry < 0 and not (self.faults & F_CMD_TIMEOUT):
            tgt = list(self.target)
        else:
            self.drive_active = False
        if self.faults & F_LOW_BATT:
            tgt = [x * LOW_BATT_SPEED_SCALE for x in tgt]
        if self.state == S_ACTIVE:
            a = LIN_ACCEL_MM_S2 * dt
            self.cmd[0] = approach(self.cmd[0], tgt[0], a)
            self.cmd[1] = approach(self.cmd[1], tgt[1], a)
            self.cmd[2] = approach(self.cmd[2], tgt[2], ANG_ACCEL_RAD_S2 * 1000.0 * dt)
        else:
            self.cmd = [0.0, 0.0, 0.0]


# =============================================================================== the sim
SIM_DEFAULTS = dict(
    friction=1.0,             # foot friction coefficient
    servo_kp=20.0,            # N m / rad (STS3215 position loop, as seen at the output)
    servo_kv=0.30,            # N m s / rad (servo D term; off when torque is disabled)
    imu_noise_deg=0.05,
    gyro_noise_dps=0.15,
    level_gain=1.5,           # 1/s, integral attitude levelling while walking
    odom_fusion=0.5,          # 1/s, pull of the dead-reckoned odometry towards the phone pose (sim truth)
    vbat_start_mv=12300.0,
    payload_g=0.0,            # extra mass on the cradle
)


class CrabSim:
    robot_id = "crab"

    def __init__(self, mjcf_path: Optional[str] = None, params: Optional[dict] = None, seed: int = 0,
                 realtime_render: bool = False):
        import mujoco  # noqa: F401  (lazy so the kinematics/gait part imports without MuJoCo)
        self._mj = mujoco
        self.mjcf_path = mjcf_path or DEFAULT_MJCF
        self.m = mujoco.MjModel.from_xml_path(self.mjcf_path)
        self.d = mujoco.MjData(self.m)
        self.rng = np.random.default_rng(seed)
        self.params: Dict[int, float] = {pid: float(v[1]) for pid, v in PARAMS.items()}
        self.sim_cfg = dict(SIM_DEFAULTS)
        for k, v in dict(params or {}).items():
            if k.startswith("_"):
                continue
            self.set_param(k, v)
        m = self.m
        self._bid = m.body("base_link").id
        self._jq = np.array([m.jnt_qposadr[m.joint(n).id] for n in JOINT_NAMES])
        self._jv = np.array([m.jnt_dofadr[m.joint(n).id] for n in JOINT_NAMES])
        self._act = np.array([m.actuator(n).id for n in JOINT_NAMES])
        self._jrange = np.array([m.jnt_range[m.joint(n).id] for n in JOINT_NAMES])
        self._foot_geoms = [m.geom(f"leg{i}_foot").id for i in range(6)]
        self._s_gyro = m.sensor("imu_gyro").adr[0]
        self._s_quat = m.sensor("imu_quat").adr[0]
        self._hf = m.hfield("terrain").id if m.nhfield else None
        self.kin = self._kinematics_from_model()
        self.gait = GaitEngine(self.kin)
        self.terrain = "flat"
        self.viewer = None
        if realtime_render:
            try:
                from mujoco import viewer as _mjviewer
                self.viewer = _mjviewer.launch_passive(self.m, self.d)
            except Exception:
                self.viewer = None
        self.saved_params = dict(self.params)
        self.reset()

    # ------------------------------------------------------------------ configuration
    def set_param(self, key, value) -> float:
        if isinstance(key, str) and key in self.sim_cfg:
            self.sim_cfg[key] = float(value)
            return float(value)
        pid = key if isinstance(key, int) else PARAM_IDS.get(key)
        if pid not in PARAMS:
            raise KeyError(key)
        _, _, lo, hi = PARAMS[pid]
        v = float(value)
        if not math.isfinite(v):
            v = self.params[pid]
        if PARAMS[pid][0] == "gait":
            v = float(round(v))
        self.params[pid] = min(max(v, lo), hi)
        return self.params[pid]

    def p(self, name: str) -> float:
        return self.params[PARAM_IDS[name]]

    def _cfg(self) -> dict:
        return {name: self.params[pid] for name, pid in PARAM_IDS.items()}

    def _kinematics_from_model(self) -> CrabKinematics:
        m = self._mj, self.m
        mm = self.m
        angles, rc, zc = [], None, None
        for i in range(6):
            b = mm.body(f"leg{i}_coxa_link")
            x, y, z = mm.body_pos[b.id]
            angles.append(math.degrees(math.atan2(y, x)))
            rc, zc = math.hypot(x, y), z
        f = mm.body_pos[mm.body("leg0_femur_link").id]
        t = mm.body_pos[mm.body("leg0_tibia_link").id]
        foot = mm.geom_pos[mm.geom("leg0_foot").id]
        K = dict(leg_angles_deg=angles, coxa_joint_xyz_m=[rc, 0.0, zc], femur_joint_xyz_m=[f[0], 0.0, f[2]],
                 tibia_joint_xyz_m=[t[0], 0.0, 0.0], foot_xyz_m=[foot[0], 0.0, 0.0],
                 foot_radius_m=float(mm.geom_size[mm.geom("leg0_foot").id][0]),
                 axes=dict(coxa=[0, 0, 1], femur=[0, -1, 0], tibia=[0, 1, 0]))
        return CrabKinematics(K)

    # ------------------------------------------------------------------ reset
    def reset(self, randomize: bool = False) -> None:
        mj, m, d = self._mj, self.m, self.d
        if randomize:
            r = self.rng
            self.sim_cfg.update(friction=float(r.uniform(0.6, 1.2)), servo_kp=float(r.uniform(15, 25)),
                                payload_g=float(r.uniform(-30, 60)))
        mj.mj_resetData(m, d)
        for g in self._foot_geoms:
            m.geom_friction[g, 0] = self.sim_cfg["friction"]
        self._apply_payload()
        # start sitting on the belly, legs on the sitting circle, servos limp
        H0 = SIT_HEIGHT_MM / 1000.0
        q, _ = self.kin.ik_all(self.kin.neutral(self.gait.R, H0))
        d.qpos[0:3] = [0.0, 0.0, H0 + 0.002]
        d.qpos[3:7] = [1, 0, 0, 0]
        if randomize:
            yaw = float(self.rng.uniform(-0.2, 0.2))
            d.qpos[3:7] = [math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        d.qpos[self._jq] = q
        d.ctrl[self._act] = q
        mj.mj_forward(m, d)
        self.time = 0.0
        self._tick = 0
        self.sup = Supervisor(self._cfg)
        self.gait.gait = int(self.p("gait"))
        self.gait.reset(H0)
        self.motion = "limp"
        self._mt = 0.0                     # motion timer
        self._q_from = q.copy()
        self._q_cmd = q.copy()
        self._H = H0
        self._set_torque(False)
        self.roll = self.pitch = 0.0
        self.pitch_rate = self.yaw_rate = 0.0
        self.x = self.y = self.heading = 0.0   # odometry (mm, mm, deg)
        self.vbat = self.sim_cfg["vbat_start_mv"]
        self.led = (0, 0, 0, 0)
        self._push_until = -1.0
        self._push_f = 0.0
        self.push_dir_deg = 0.0           # body-frame direction of push() (0 = forward)
        self.reachable = True
        self._logs: List[Tuple[int, str]] = []
        self._skill: Optional[list] = None          # [id, name, generator] of the running setup skill
        self._skill_q: Optional[np.ndarray] = None  # joint targets while a skill owns the motion layer
        self._gyro_dps = np.zeros(3)
        self._release_at = 0.0
        self.moves = moves.MoveRunner(self.gait)    # crab moves (SKILL 32-51), played while ACTIVE
        for _ in range(int(0.3 / m.opt.timestep)):   # settle onto the belly
            mj.mj_step(m, d)
        mj.mj_forward(m, d)
        self._origin = d.qpos[0:2].copy()
        self._yaw0 = self._true_yaw()

    def _apply_payload(self):
        if not hasattr(self, "_m0"):
            self._m0 = float(self.m.body_mass[self._bid])
            self._ipos0 = self.m.body_ipos[self._bid].copy()
        dm = self.sim_cfg["payload_g"] / 1000.0
        cradle = np.array([0.01, 0.0, 0.085])
        M = self._m0 + dm
        self.m.body_mass[self._bid] = M
        self.m.body_ipos[self._bid] = (self._m0 * self._ipos0 + dm * cradle) / M
        self._mj.mj_setConst(self.m, self.d)

    # ------------------------------------------------------------------ servo model
    def _set_torque(self, on: bool):
        kp = self.sim_cfg["servo_kp"] if on else 0.0
        kv = self.sim_cfg["servo_kv"] if on else 0.0
        a = self._act
        self.m.actuator_gainprm[a, 0] = kp
        self.m.actuator_biasprm[a, 1] = -kp
        self.m.actuator_biasprm[a, 2] = -kv
        self._torque = on

    # ------------------------------------------------------------------ attitude helpers
    def _quat(self):
        return self.d.sensordata[self._s_quat:self._s_quat + 4]

    def _true_rpy(self):
        w, x, y, z = self._quat()
        roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
        pitch = math.asin(clampf(2 * (w * y - z * x), -1.0, 1.0))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        return roll, pitch, yaw

    def _true_yaw(self):
        return self._true_rpy()[2]

    def true_pitch_deg(self) -> float:
        return math.degrees(self._true_rpy()[1])

    @property
    def fsm(self) -> int:
        return self.sup.state

    @property
    def owner(self) -> int:
        return self.sup.owner

    @property
    def faults(self) -> int:
        return self.sup.faults

    def _now_ms(self) -> int:
        return int(round(self.time * 1000.0))

    # ------------------------------------------------------------------ protocol
    def handle(self, msg_type: int, payload: bytes, src: int, seq: int = 0) -> List[Tuple[int, bytes]]:
        out: List[Tuple[int, bytes]] = []
        payload = bytes(payload)
        ack = lambda st: out.append((P.ACK, P.ack(msg_type, seq, st)))
        send_ack, status = self.sup.on_frame(self._now_ms(), src, msg_type, payload)
        if send_ack:
            ack(status)
        n = len(payload)
        walking = self.sup.state == S_ACTIVE and not self.gait.frozen
        if msg_type == P.HELLO:
            if n != 17:
                ack(ACK_BAD_PAYLOAD)
            else:
                caps = 0x01 | 0x02 | 0x08 | 0x10
                out.append((P.INFO, P.info(255, 2, caps, FW_VERSION, ROBOT_NAME)))
                out += [(P.PARAM, P.param(pid, v)) for pid, v in sorted(self.params.items())]
        elif msg_type == P.PARAM_SET:
            if n != 5 or payload[0] not in PARAMS:
                ack(ACK_BAD_PAYLOAD)
            else:
                pid, val = struct.unpack("<Bf", payload)
                out.append((P.PARAM, P.param(pid, self.set_param(pid, val))))
                if PARAMS[pid][0] == "gait":
                    self.gait.set_gait(int(self.params[pid]))
        elif msg_type == P.PARAM_GET:
            if n != 1:
                ack(ACK_BAD_PAYLOAD)
            elif payload[0] == 0xFF:
                out += [(P.PARAM, P.param(k, v)) for k, v in sorted(self.params.items())]
            elif payload[0] in self.params:
                out.append((P.PARAM, P.param(payload[0], self.params[payload[0]])))
            else:
                ack(ACK_BAD_PAYLOAD)
        elif msg_type == P.PARAM_SAVE:
            if walking:
                ack(ACK_REFUSED)
                out.append((P.LOG, P.log(2, "PARAM_SAVE refused while walking: stop first")))
            else:
                self.saved_params = dict(self.params)
                ack(ACK_OK)
        elif msg_type == P.WIFI_SET:
            ok = n >= 2 and 1 + payload[0] < n and 2 + payload[0] + payload[1 + payload[0]] == n
            ack(ACK_BAD_PAYLOAD if not ok else (ACK_REFUSED if walking else ACK_OK))
        elif msg_type == P.EMOTE_LED:
            if n != 4:
                ack(ACK_BAD_PAYLOAD)
            else:
                self.led = tuple(payload)
        elif msg_type == P.SKILL:
            ack(self._on_skill(payload, src))
        if self._skill and (msg_type == P.ESTOP or (msg_type == P.ARM and n == 1 and payload[0])
                            or msg_type == P.MODE):
            self._skill_end(False, f"aborted by {str(P.TYPE_NAMES.get(msg_type, msg_type)).upper()}",
                            limp=msg_type != P.ARM)
        return out

    # ------------------------------------------------------------------ setup skills
    def _log(self, level: int, text: str) -> None:
        self._logs.append((level, text))

    def drain_logs(self) -> List[Tuple[int, str]]:
        out, self._logs = self._logs, []
        return out

    def _on_skill(self, payload: bytes, src: int) -> int:
        if len(payload) != 4:
            return ACK_BAD_PAYLOAD
        sid, act, arg = struct.unpack("<BBh", payload)
        if act > 1:
            return ACK_BAD_PAYLOAD
        if moves.MOVE_FIRST <= sid <= 63:
            return self._on_move(sid, act, arg, src)
        if sid not in SETUP_SKILLS:
            return P.ACK_UNKNOWN_SKILL
        if self.sup.owner not in (0, src):
            return ACK_NOT_OWNER
        name = SETUP_SKILLS[sid]
        if act == 0:
            if self._skill and self._skill[0] == sid:
                self._skill_end(False, "stopped")
            elif sid == 66 and self.motion == "skill":       # release a zero pose that already reported done
                self.motion, self._skill_q = "limp", None
                self._log(1, "zero pose released: servos limp")
            return ACK_OK
        if self._skill:
            self._log(2, f"skill {name} refused: {self._skill[1]} is running")
            return ACK_REFUSED
        if self.sup.state != S_IDLE or self.motion not in ("limp", "skill"):
            self._log(2, f"skill {name} refused: disarm first (state {P.STATES[self.sup.state]})")
            return ACK_REFUSED
        self.sup.owner = self.sup.owner or src
        self._skill = [sid, name, getattr(self, "_sk_" + name)(arg)]
        self._log(1, f"skill {name} start")
        return ACK_OK

    def _on_move(self, sid: int, act: int, arg: int, src: int) -> int:
        """Crab moves (PROTOCOL.md "Crab moves"): owner only, while standing (ACTIVE); a new move replaces the
        running one (it blends back to the stance first); SKILL stop ends it; a DRIVE that moves cancels it."""
        if sid not in moves.MOVES:
            return P.ACK_UNKNOWN_SKILL
        name = moves.MOVES[sid][0]
        if act == 1 and (self.sup.state != S_ACTIVE or self.motion != "active"):
            self._log(2, f"move {name} refused: stand up first (state {P.STATES[self.sup.state]})")
            return ACK_REFUSED
        if self.sup.owner == 0 or src != self.sup.owner:
            return ACK_NOT_OWNER
        if act == 0:
            if self.moves.busy and sid == self.moves.mid:
                self.moves.stop("stopped")
            return ACK_OK
        self.moves.start(sid, arg)
        return ACK_OK

    def _skill_end(self, ok: bool, summary: str, limp: bool = True) -> None:
        name = self._skill[1] if self._skill else "?"
        self._skill = None
        if limp and self.motion == "skill":
            self.motion, self._skill_q = "limp", None
        self._log(1 if ok else 2, f"skill {name} done {'PASS' if ok else 'FAIL'} {summary}".rstrip())

    def _skill_tick(self) -> None:
        if not self._skill:
            if self.motion == "skill" and self.sup.state != S_IDLE:
                self.motion, self._skill_q = "limp", None
            return
        if self.sup.state != S_IDLE:
            self._skill_end(False, f"aborted: state {P.STATES[self.sup.state]}")
            return
        try:
            next(self._skill[2])
        except StopIteration as e:
            ok, summary = e.value if isinstance(e.value, tuple) else (False, "no result")
            self._skill_end(bool(ok), str(summary), limp=False)

    def _hold(self, seconds: float, sample=None):
        t_end = self.time + seconds - 1e-9
        while self.time < t_end:
            if sample:
                sample()
            yield

    def _sk_imu_check(self, arg: int):
        rows = []
        yield from self._hold(IMU_CHECK_S, lambda: rows.append((math.degrees(self.pitch), math.degrees(self.roll),
                                                                *self._gyro_dps)))
        a = np.array(rows)
        mean, std = a.mean(axis=0), a.std(axis=0)
        bias, noise = mean[2:5], float(std[2:5].max())
        ok = bool(np.all(np.abs(bias) < IMU_STILL_BIAS_DPS) and noise < IMU_STILL_NOISE_DPS)
        self._log(1 if ok else 2, f"imu pitch_deg={mean[0]:+.2f} roll_deg={mean[1]:+.2f} gyro_bias_x={bias[0]:+.3f} "
                                  f"gyro_bias_y={bias[1]:+.3f} gyro_bias_z={bias[2]:+.3f} noise_dps={noise:.3f} "
                                  + ("ok" if ok else "FAIL - not still or not calibrated"))
        return ok, (f"still (bias {np.abs(bias).max():.2f} deg/s, noise {noise:.2f} deg/s)" if ok else
                    f"not still or not calibrated (bias {np.abs(bias).max():.2f} deg/s, noise {noise:.2f} deg/s)")

    def _sk_servo_scan(self, arg: int):
        """Ping ids 1..18 (servo id = leg*3 + joint + 1) and read position / voltage / temperature, faked
        realistically from the model: position from the joint angle, the pack voltage minus wiring drop,
        temperature from ambient + load."""
        bad = []
        load = np.abs(self.d.actuator_force[self._act]) if self._torque else np.zeros(len(self._act))
        for k, jname in enumerate(JOINT_NAMES):
            yield from self._hold(SCAN_PING_S)
            q = float(self.d.qpos[self._jq[k]])
            pos = int(round(2048 + q * SERVO_STEPS_PER_REV / (2 * math.pi))) % SERVO_STEPS_PER_REV
            volt = self.vbat / 1000.0 - 0.15 - 0.02 * (k // 3) + float(self.rng.normal(0, 0.03))
            temp = int(round(27 + 2.5 * load[k] + float(self.rng.uniform(0, 4))))
            why = ("over temperature" if temp >= SERVO_TEMP_MAX_C else
                   "voltage out of range" if not SERVO_VOLT_RANGE[0] <= volt <= SERVO_VOLT_RANGE[1] else None)
            if why:
                bad.append(k + 1)
            self._log(2 if why else 1, f"servo {k + 1} id={k + 1} joint={jname} pos={pos} deg={math.degrees(q):+.1f} "
                                       f"volt={volt:.1f} temp={temp} " + (f"FAIL - {why}" if why else "ok"))
        n = len(JOINT_NAMES)
        return (not bad), (f"{n}/{n} servos answer" if not bad else
                           f"{n - len(bad)}/{n} ok, check id {', '.join(map(str, bad))}")

    def _sk_zero_pose(self, arg: int):
        hold_s = float(arg) if arg and arg > 0 else ZERO_HOLD_DEFAULT_S
        q0 = self.d.qpos[self._jq].copy()
        self.motion = "skill"
        t0 = self.time
        while self.time - t0 < ZERO_MOVE_S:
            self._skill_q = q0 * (1.0 - smoothstep((self.time - t0) / ZERO_MOVE_S))
            yield
        self._skill_q = np.zeros(len(self._jq))
        yield from self._hold(0.3)
        err = float(np.degrees(np.abs(self.d.qpos[self._jq]).max()))
        self._log(1 if err < 5.0 else 2, f"zero_pose joints=18 max_err_deg={err:.1f} hold_s={hold_s:.0f} "
                                         + ("ok - fit the horns straight; SKILL stop releases" if err < 5.0
                                            else "FAIL - a joint did not reach 0"))
        # report done now (the hold continues in the motion layer), release later
        self._release_at = self.time + hold_s
        return err < 5.0, f"legs straight, max joint error {err:.1f} deg"

    def _sk_stand_test(self, arg: int):
        H_target = self.p("body_height_mm")
        self.motion, self._mt = "prepose", 0.0
        self._q_from = self.d.qpos[self._jq].copy()
        self.gait.gait = int(self.p("gait"))
        self.gait.reset(SIT_HEIGHT_MM / 1000.0)
        while self.motion != "active":
            if self.motion == "limp":
                return False, "stand-up interrupted"
            yield
        hs, tilts = [], []
        yield from self._hold(STAND_HOLD_S, lambda: (hs.append(self.ground_truth()["z"] * 1000.0),
                                                     tilts.append(max(abs(math.degrees(self.roll)),
                                                                      abs(math.degrees(self.pitch))))))
        h, tilt = float(np.mean(hs)), float(max(tilts))
        self.motion, self._mt, self._H = "sitdown", 0.0, self.gait.height
        while self.motion != "limp":
            yield
        ok = abs(h - H_target) < 0.2 * H_target and tilt < STAND_TILT_MAX_DEG and self.reachable
        self._log(1 if ok else 2, f"stand height_mm={h:.0f} target_mm={H_target:.0f} max_tilt_deg={tilt:.1f} "
                                  + ("ok" if ok else "FAIL - too low or not level"))
        return ok, (f"stood {STAND_HOLD_S:.0f} s at {h:.0f} mm, level within {tilt:.1f} deg" if ok else
                    f"height {h:.0f} mm (target {H_target:.0f}) / tilt {tilt:.1f} deg")

    # ------------------------------------------------------------------ disturbances / terrain
    def push(self, force_n: float, duration_s: float = 0.2) -> None:
        self._push_f = float(force_n)
        self._push_until = self.time + float(duration_s)

    def set_terrain(self, name: str) -> None:
        """'flat' | 'rough' (random 0-25 mm bumps) | 'rocks' (scattered 20-40 mm stones) | 'ramp' (8 deg).
        A flat pad of 0.3 m radius is kept around the origin so the robot starts on level ground."""
        if self._hf is None:
            return
        m = self.m
        nr, nc = int(m.hfield_nrow[self._hf]), int(m.hfield_ncol[self._hf])
        sx, sy, sz, _ = m.hfield_size[self._hf]
        xs = np.linspace(-sx, sx, nc)
        ys = np.linspace(-sy, sy, nr)
        X, Y = np.meshgrid(xs, ys)
        r = np.hypot(X, Y)
        rng = np.random.default_rng(1234)
        Z = np.zeros_like(X)
        name = str(name).lower()
        if name == "rough":      # ~60 smooth hummocks per m^2, 5-22 mm high, 6-14 cm wide, + 1.5 mm grit
            dx = 2 * sx / (nc - 1)
            for _ in range(int(60 * 4 * sx * sy)):
                cx, cy = rng.uniform(-sx, sx), rng.uniform(-sy, sy)
                s = rng.uniform(0.03, 0.07)
                j0, j1 = int((cx - 3 * s + sx) / dx), int((cx + 3 * s + sx) / dx) + 1
                i0, i1 = int((cy - 3 * s + sy) / dx), int((cy + 3 * s + sy) / dx) + 1
                j0, i0 = max(j0, 0), max(i0, 0)
                win = (slice(i0, i1), slice(j0, j1))
                bump = rng.uniform(0.005, 0.022) * np.exp(-((X[win] - cx) ** 2 + (Y[win] - cy) ** 2) / (2 * s * s))
                Z[win] = np.maximum(Z[win], bump)
            Z += 0.0015 * rng.uniform(0, 1, Z.shape)
        elif name == "rocks":
            for _ in range(160):
                cx, cy = rng.uniform(-sx, sx), rng.uniform(-sy, sy)
                s = rng.uniform(0.02, 0.05)
                Z = np.maximum(Z, rng.uniform(0.02, 0.04) * np.clip(1 - ((X - cx) ** 2 + (Y - cy) ** 2) / (s * s), 0, 1) ** 0.5)
        elif name == "ramp":
            Z = np.clip((X - 0.4) * math.tan(math.radians(8)), 0, 0.06)
        if name != "ramp":
            Z *= smoothstep_arr((r - 0.30) / 0.15)
        self.terrain = name if name in ("rough", "rocks", "ramp") else "flat"
        m.hfield_data[:] = np.clip(Z / sz, 0, 1).ravel()
        if self.viewer is not None:
            try:
                self.viewer.update_hfield(self._hf)
            except Exception:
                pass

    # ------------------------------------------------------------------ loop
    def step(self, dt: float) -> None:
        h = self.m.opt.timestep
        n = max(1, int(round(dt / h)))
        every = max(1, int(round(1.0 / (CONTROL_HZ * h))))
        for _ in range(n):
            if self._tick % every == 0:
                self._control(every * h)
            self._physics_step(h)
            self._tick += 1
        if self.viewer is not None:
            try:
                self.viewer.sync()
            except Exception:
                self.viewer = None

    def _physics_step(self, h):
        mj, m, d = self._mj, self.m, self.d
        if self._torque:   # STS3215 torque falls with speed (stall SERVO_STALL_NM, ~0 at 1.1 x no-load speed)
            om = np.abs(d.qvel[self._jv])
            T = SERVO_STALL_NM * np.clip(1.0 - om / (1.1 * SERVO_MAX_SPEED), 0.25, 1.0)
            m.actuator_forcerange[self._act, 0] = -T
            m.actuator_forcerange[self._act, 1] = T
        d.xfrc_applied[self._bid] = 0
        if self.time < self._push_until:
            R = d.xmat[self._bid].reshape(3, 3)
            a = math.radians(self.push_dir_deg)
            dirv = R @ np.array([math.cos(a), math.sin(a), 0.0])
            dirv[2] = 0.0
            dirv /= np.linalg.norm(dirv) + 1e-9
            d.xfrc_applied[self._bid, :3] = self._push_f * dirv
        mj.mj_step(m, d)
        self.time += h

    def _control(self, dt):
        now = self._now_ms()
        cfg = self._cfg()
        d = self.d
        # 1. IMU (attitude from the phone/IMU fusion; modelled as truth + noise)
        roll, pitch, _ = self._true_rpy()
        nz = math.radians(self.sim_cfg["imu_noise_deg"])
        self.roll = roll + float(self.rng.normal(0, nz))
        self.pitch = pitch + float(self.rng.normal(0, nz))
        gy = d.sensordata[self._s_gyro:self._s_gyro + 3] + self.rng.normal(0, math.radians(self.sim_cfg["gyro_noise_dps"]), 3)
        self._gyro_dps = np.degrees(gy)
        self.pitch_rate = math.degrees(float(gy[1]))
        self.yaw_rate = math.degrees(float(gy[2]))
        # battery: idle draw + servo load
        load = float(np.abs(d.actuator_force[self._act]).sum()) if self._torque else 0.0
        self.vbat = max(9000.0, self.vbat - (0.02 + 0.004 * load) * dt)
        # 2. supervisor
        self.sup.tick(now, dt, math.degrees(self.roll), math.degrees(self.pitch), self.vbat)
        req, self.sup.request = self.sup.request, None
        if req in ("limp", "stand"):
            self.moves.abort()
        elif req == "sit" and self.moves.busy:
            self.moves.stop("disarmed")
        elif self.moves.busy and self.sup.drive_active and any(abs(v) > 1e-6 for v in self.sup.target):
            self.moves.stop("drive command")
        if req == "limp":
            self.motion = "limp"
        elif req == "stand":
            self.motion = "prepose"
            self._mt = 0.0
            self._q_from = d.qpos[self._jq].copy()
            self.gait.gait = int(self.p("gait"))
            self.gait.reset(SIT_HEIGHT_MM / 1000.0)
        elif req == "sit":
            self.motion = "stopping" if self.motion == "active" else "sitdown"
            self._mt = 0.0
            self._H = self.gait.height
        self._skill_tick()
        if self.motion == "skill" and not self._skill and self.time >= getattr(self, "_release_at", 0.0):
            self.motion, self._skill_q = "limp", None
            self._log(1, "zero pose released: servos limp")
        # 3. motion layer -> joint targets
        H_sit = SIT_HEIGHT_MM / 1000.0
        H_stand = cfg["body_height_mm"] / 1000.0
        q = None
        if self.motion == "limp":
            if self._torque:
                self._set_torque(False)
            self._q_cmd = d.qpos[self._jq].copy()
        else:
            if not self._torque:
                self._set_torque(True)
            if self.motion == "prepose":
                self._mt += dt
                q_sit, _ = self.kin.ik_all(self.kin.neutral(self.gait.R, H_sit))
                s = smoothstep(self._mt / PREPOSE_S)
                q = self._q_from + (q_sit - self._q_from) * s
                if self._mt >= PREPOSE_S:
                    self.motion, self._mt = "standup", 0.0
            elif self.motion == "standup":
                self._mt += dt
                Hh = H_sit + (H_stand - H_sit) * smoothstep(self._mt / STANDUP_S)
                q, self.reachable = self.kin.ik_all(self.kin.neutral(self.gait.R, Hh))
                if self._mt >= STANDUP_S:
                    self.gait.reset(H_stand)
                    self.motion = "active"
                    self.sup.stood_up()
            elif self.motion in ("active", "stopping"):
                if self.motion == "active":
                    self.gait.set_gait(int(self.p("gait")))
                    vx, vy, w = self.sup.cmd[0] / 1000.0, self.sup.cmd[1] / 1000.0, self.sup.cmd[2] / 1000.0
                else:
                    vx = vy = w = 0.0
                lg = self.sim_cfg["level_gain"] if self.motion == "active" else 0.0
                feet = self.moves.update(dt, cfg, attitude=(self.pitch, self.roll), level_gain=lg) \
                    if self.moves.busy else None
                if feet is None:
                    feet = self.gait.update(dt, vx, vy, w, cfg, attitude=(self.pitch, self.roll), level_gain=lg)
                q, self.reachable = self.kin.ik_all(np.asarray(feet))
                if self.motion == "stopping" and self.gait.frozen and not self.moves.busy:
                    self.motion, self._mt, self._H = "sitdown", 0.0, self.gait.height
            elif self.motion == "skill":
                q = self._skill_q
            elif self.motion == "sitdown":
                self._mt += dt
                Hh = self._H + (H_sit - self._H) * smoothstep(self._mt / SITDOWN_S)
                q, self.reachable = self.kin.ik_all(self.kin.neutral(self.gait.R, Hh))
                if self._mt >= SITDOWN_S + 0.2:
                    self.motion = "limp"
        if self.motion not in ("active", "stopping") and self.moves.busy:
            self.moves.abort()
        for ev in self.moves.events:
            self._log(1, ev)
        self.moves.events.clear()
        if q is not None:
            q = np.clip(q, self._jrange[:, 0], self._jrange[:, 1])
            step = SERVO_MAX_SPEED * dt                    # goal-position speed limit (servo register)
            self._q_cmd = self._q_cmd + np.clip(q - self._q_cmd, -step, step)
            d.ctrl[self._act] = self._q_cmd
        # 4. odometry: realised gait twist, gyro heading, fused towards the phone pose (sim truth)
        vx, vy, w = self.gait.twist if self.motion == "active" else (0.0, 0.0, 0.0)
        self.heading += self.yaw_rate * dt
        hd = math.radians(self.heading)
        self.x += (vx * math.cos(hd) - vy * math.sin(hd)) * 1000.0 * dt
        self.y += (vx * math.sin(hd) + vy * math.cos(hd)) * 1000.0 * dt
        k = self.sim_cfg["odom_fusion"] * dt
        if k > 0:
            gt = self.ground_truth()
            self.x += k * (gt["x"] * 1000.0 - self.x)
            self.y += k * (gt["y"] * 1000.0 - self.y)
            self.heading += k * math.degrees(wrap_pi(math.radians(gt["yaw_deg"] - self.heading)))
        self.heading = (self.heading + 180.0) % 360.0 - 180.0
        self._twist = (vx, vy, w)

    # ------------------------------------------------------------------ telemetry
    def state(self) -> "protocol.State":
        vx, vy, w = getattr(self, "_twist", (0.0, 0.0, 0.0))
        half_track = self.gait.R * 1000.0            # mm, foot circle radius = side "track" / 2
        return P.State(
            t_ms=self._now_ms() & 0xFFFFFFFF, pitch_deg=math.degrees(self.pitch), pitch_rate_dps=self.pitch_rate,
            yaw_rate_dps=self.yaw_rate, v_left=vx * 1000.0 - w * half_track, v_right=vx * 1000.0 + w * half_track,
            x_mm=self.x, y_mm=self.y, heading_deg=self.heading, vbat_mv=int(self.vbat), state=self.sup.state,
            faults=self.sup.faults, owner=self.sup.owner, cmd_v=self.sup.cmd[0], cmd_w=self.sup.cmd[2],
            loop_us=int(1e6 / CONTROL_HZ))

    def joints(self) -> List[float]:
        return [float(v) for v in self.d.qpos[self._jq]]

    # convenience for training / eval
    def ground_truth(self) -> dict:
        d = self.d
        roll, pitch, yaw = self._true_rpy()
        c, s = math.cos(yaw), math.sin(yaw)
        vw = d.qvel[0:3]
        rel = d.qpos[0:2] - self._origin if hasattr(self, "_origin") else d.qpos[0:2]
        y0 = getattr(self, "_yaw0", 0.0)
        c0, s0 = math.cos(-y0), math.sin(-y0)
        return dict(x=float(c0 * rel[0] - s0 * rel[1]), y=float(s0 * rel[0] + c0 * rel[1]), z=float(d.qpos[2]),
                    roll_deg=math.degrees(roll), pitch_deg=math.degrees(pitch), yaw_deg=math.degrees(wrap_pi(yaw - y0)),
                    vx_body=float(c * vw[0] + s * vw[1]), vy_body=float(-s * vw[0] + c * vw[1]),
                    yaw_rate=float(d.qvel[5]))

    def foot_contacts(self) -> np.ndarray:
        """Bool[6]: foot sphere touching the ground (for eval / plots)."""
        hit = np.zeros(6, bool)
        idx = {g: i for i, g in enumerate(self._foot_geoms)}
        for k in range(self.d.ncon):
            c = self.d.contact[k]
            for g in (c.geom1, c.geom2):
                if g in idx:
                    hit[idx[g]] = True
        return hit

    def start_walking(self, src: int = P.SRC_STUDIO, settle_s: float = 3.5) -> None:
        """Helper: HELLO + ARM from `src`, then wait out the stand-up (prepose + standup)."""
        self.handle(P.HELLO, P.hello(src, "trainer"), src)
        self.handle(P.ARM, P.arm(True), src)
        t_end = self.time + settle_s
        while self.time < t_end and self.sup.state != S_ACTIVE:
            self.handle(P.HEARTBEAT, P.heartbeat(self._now_ms()), src)
            self.step(0.02)


def smoothstep_arr(s):
    s = np.clip(s, 0.0, 1.0)
    return s * s * (3.0 - 2.0 * s)
