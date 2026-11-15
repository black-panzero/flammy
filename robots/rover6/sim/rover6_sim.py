"""Rover6Sim: a "virtual firmware" twin of the six-wheel rocker-bogie rover (servo hips + 4 steered corners), in MuJoCo.

Implements protocol/SIM_INTERFACE.md.  The firmware half mirrors the planned ESP32-S3 firmware
(robots/rover6/README.md "Firmware"):
  Supervisor      IDLE -> (ARM) -> ACTIVE, ESTOP latch, FALLEN on tip-over, ownership, DRIVE ttl, cmd timeout,
                  accel ramp, low-battery derate (same rules as the 16-wheel rover)
  TiltFilter      complementary filter for pitch and roll (MPU-6050)
  Ackermann       v, w -> 4 steering angles + 6 wheel speeds about one turning centre on the middle axle
                  (|v| small -> turns in place, no scrub).  Wheels wait for the steering (speed scaled down while
                  any corner is more than STEER_WAIT_DEG off its target).  Each TT motor has a slotted-disc encoder: duty = feed-forward (speed / no-load) + a speed PI.
  Hips            VIRTUAL DIFFERENTIAL: both hip servos are fed  target = b +- (q_left - q_right) / 2,  so they
                  hold only the common mode b and leave the difference free (Curiosity's differential bar, in
                  software).  b comes from the body-level loop (level_gain, hip_trim_deg) plus the move's pitch.
  Moves           rover6_moves.py: 10 expressive moves (SKILL 32-41) while ACTIVE and parked.
  Setup skills    imu_check 64, servo_scan 65, wheel_test 66, steer_check 67, suspension_check 68.
The physics half is MuJoCo (robots/rover6/mjcf/scene.xml): 6 STS3215 position actuators (torque limited),
6 TT gear motor velocity actuators (the DC-motor torque-speed line), passive bogies, terrains in lanes.

STATE: pitch = body pitch (+ = nose down, the shared FWP1 sign), v_left / v_right = side ground speeds (mean of the
three wheels x r; the corner wheels counted along the body x), x/y/heading odometry, vbat from a 2S Li-ion model.
joints() reports the 8 joint angles in manifest order (hips and bogies + = nose up; steering + = left).
"""
from __future__ import annotations

import math
import os
import struct
import sys
from typing import Dict, List, Optional, Tuple

import numpy as np
import mujoco

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG = os.path.dirname(_HERE)                                   # robots/<id>
_REPO = os.path.dirname(os.path.dirname(_PKG))
try:
    from perceptx_studio import protocol                        # Studio puts studio/ on sys.path
except ImportError:  # plain script / training: find studio/ from the repo
    sys.path.insert(0, os.path.join(_REPO, "studio"))
    from perceptx_studio import protocol  # type: ignore
sys.path.insert(0, _HERE)
sys.path.insert(0, os.path.join(_PKG, "cad"))
import rover6_moves as moves  # noqa: E402
import rover6_geometry as GEO  # noqa: E402

P = protocol
G = 9.80665
CONTROL_HZ = 200
FW_VERSION = "rover6-sim-0.1.0"

S_BOOT, S_IDLE, S_ARMED_WAIT, S_BALANCING, S_FALLEN, S_ESTOP, S_WHEELS_TEST, S_CALIBRATING, S_ACTIVE = range(9)
M_IDLE, M_DRIVE, M_WHEELS_TEST, M_CALIBRATE = range(4)
F_IMU, F_LOW_BATT, F_CMD_TIMEOUT, F_TILT, F_MOTOR, F_BROWNOUT = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
ACK_OK, ACK_REFUSED, ACK_BAD_PAYLOAD, ACK_NOT_OWNER = 0, 1, 2, 3

PHONE_PRIORITY_MS = 1000
MAX_TTL_MS = 1000
TURN_RAMP_PER_S = 4.0
REARM_UPRIGHT_MS = 1000
UPRIGHT_FRACTION = 0.5
CALIBRATE_MS = 2000
LOW_BATT_MV = 6600.0
LOW_BATT_HOLD_MS = 2000
LOW_BATT_HYST_MV = 200.0
LOW_BATT_SPEED_SCALE = 0.5
COMP_ALPHA = 0.98
YAW_KP = 0.8                     # gyro yaw-rate loop on top of the (kinematically exact) Ackermann feed-forward
YAW_KI = 1.5
YAW_I_MAX = 0.6
FF_GAIN = 0.99
FF_STATIC_DUTY = 0.020
WHEEL_KP = 0.004                 # duty per mm/s of wheel speed error (TT motor with an encoder disc on each wheel)
WHEEL_KI = 0.04                  # duty per mm of integrated error
WHEEL_I_MAX = 0.6
MOTOR_RATED_V = 6.0
ENC_EDGES = 40                   # 20-slot disc, both edges, per wheel turn
ENC_STEP = 2 * math.pi / ENC_EDGES
ENC_TIMEOUT_S = 0.25             # no edge for this long = stopped
I_STALL_A = 1.5                 # TT 1:120 6 V stall current
I_SERVO_STALL_A = 2.5            # STS3215 7.4 V variant, stall current at 7.4 V (robots/parts/sts3215)
I_IDLE_A = 0.30                  # ESP32-S3 + IMU + drivers + 6 idle servos
STEER_WAIT_DEG = 12.0            # wheels hold back while a corner is further off its target than this
HIP_MARGIN_DEG = 4.0             # level loop keeps the common mode this far inside the hip range
LEVEL_MAX_DEG = 22.0             # largest pitch the level loop corrects (steeper: the body follows the rockers)

SETUP_SKILLS = {64: "imu_check", 65: "servo_scan", 66: "wheel_test", 67: "steer_check", 68: "suspension_check"}
SERVOS = ["left_rocker", "right_rocker", "left_front_steer", "left_rear_steer", "right_front_steer", "right_rear_steer"]
WHEELS = ["left_wheel_1", "left_wheel_2", "left_wheel_3", "right_wheel_1", "right_wheel_2", "right_wheel_3"]
CHANNEL_TEST_S = 0.4
IMU_CHECK_S = 1.0
IMU_STILL_BIAS_DPS = 1.0
IMU_STILL_NOISE_DPS = 0.5
SUSP_MIN_SWING_DEG = 4.0
SUSP_DRIVE_MM_S = 150.0
SUSP_MAX_S = 14.0

DEFAULT_MJCF = os.path.join(_PKG, "mjcf", "scene.xml")
MANIFEST = os.path.join(_PKG, "robot.yaml")

_PARAMS_FALLBACK = [
    (32, "max_speed_mm_s", 350, 50, 600), (33, "max_turn_mrad_s", 1500, 100, 3000),
    (34, "max_accel_mm_s2", 600, 100, 3000), (35, "cmd_timeout_ms", 500, 100, 5000),
    (36, "fall_angle_deg", 45, 20, 80), (37, "level_gain", 1.0, 0.0, 4.0),
    (38, "steer_speed_dps", 270, 60, 600), (39, "hip_trim_deg", 0, -15, 15),
]
JOINTS_FALLBACK = GEO.joint_order()
LANES = {"flat": (0.0, 0.0), "rough": (2.0, -0.45), "rocks": (4.0, -0.45), "step": (-2.0, -0.45), "ramp": (-4.0, -0.45)}

SIM_DEFAULTS = dict(
    friction=1.0, stall_scale=1.0, accel_noise=0.04, gyro_noise_dps=0.08, gyro_bias_dps=0.0,
    soc_start=0.92, r_int_ohm=0.12, motor_rpm=GEO.P["motor_no_load_rpm"], motor_stall_nm=GEO.P["motor_stall_nm"],
)


def clampf(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def approach(x, target, step):
    if x < target:
        return min(x + step, target)
    if x > target:
        return max(x - step, target)
    return x


def load_manifest():
    try:
        import yaml  # type: ignore
        with open(MANIFEST) as fh:
            y = yaml.safe_load(fh) or {}
        table = [(int(p["id"]), str(p["name"]), float(p["default"]), float(p["min"]), float(p["max"]))
                 for p in y.get("params", [])]
        joints = [str(j) for j in y.get("joints", [])]
        return (table or _PARAMS_FALLBACK), (joints or JOINTS_FALLBACK)
    except Exception:
        return _PARAMS_FALLBACK, JOINTS_FALLBACK


# =============================================================================== firmware parts
class TiltFilter:
    """Complementary filter: pitch (+ nose down) and roll (+ right side down), deg."""

    def __init__(self):
        self.pitch = self.roll = 0.0
        self.ok = False

    def update(self, a, g_dps, dt, alpha=COMP_ALPHA):
        ax, ay, az = a
        ap = math.degrees(math.atan2(-ax, math.hypot(ay, az)))
        ar = math.degrees(math.atan2(ay, az))
        if not self.ok:
            self.pitch, self.roll, self.ok = ap, ar, True
            return
        n = math.sqrt(ax * ax + ay * ay + az * az) / G
        k = (1.0 - alpha) * clampf(1.0 - abs(n - 1.0) / 0.5, 0.0, 1.0)
        self.pitch = (1 - k) * (self.pitch + g_dps[1] * dt) + k * ap
        self.roll = (1 - k) * (self.roll + g_dps[0] * dt) + k * ar


class Supervisor:
    """Safety supervisor (same rules as robots/rover/sim/rover_sim.py; time in ms)."""

    def __init__(self, cfg):
        self.cfg = cfg
        self.state = S_IDLE
        self.faults = 0
        self.owner = 0
        self.mode = M_DRIVE
        self.armed = False
        self.last_rx = [0] * 8
        self.seen = [False] * 8
        self.target_v = self.target_w = 0.0
        self.drive_expiry = 0
        self.drive_active = False
        self.cmd_v = self.cmd_w = 0.0
        self.upright_since: Optional[int] = None
        self.cal_until = 0
        self.low_since: Optional[int] = None
        self.high_since: Optional[int] = None
        self.event = "boot complete"

    def enter(self, st):
        if st == self.state:
            return
        self.state = st
        self.upright_since = None
        if st not in (S_ACTIVE, S_WHEELS_TEST):
            self.cmd_v = self.cmd_w = self.target_v = self.target_w = 0.0
            self.drive_active = False

    def motors_enabled(self):
        return self.state in (S_ACTIVE, S_WHEELS_TEST)

    def claim_allowed(self, now, src, force):
        if force or src == P.SRC_PHONE:
            return True
        return not (self.seen[P.SRC_PHONE] and now - self.last_rx[P.SRC_PHONE] < PHONE_PRIORITY_MS)

    def apply_mode(self):
        if self.state in (S_ESTOP, S_CALIBRATING):
            return
        if not self.armed:
            self.enter(S_IDLE)
        elif self.mode == M_WHEELS_TEST:
            self.enter(S_WHEELS_TEST)
        elif self.state != S_FALLEN:
            self.enter(S_ACTIVE)

    def do_arm(self, now, src, on):
        if not on:
            if self.owner not in (0, src):
                return ACK_NOT_OWNER
            self.armed = False
            if self.state not in (S_ESTOP, S_CALIBRATING):
                self.enter(S_IDLE)
            self.event = "disarmed"
            return ACK_OK
        if self.owner != src:
            if self.owner != 0 and not self.claim_allowed(now, src, False):
                self.event = "arm refused: phone has priority"
                return ACK_NOT_OWNER
            self.owner = src
        if self.faults & (F_IMU | F_MOTOR | F_LOW_BATT):
            self.event = "arm refused: fault"
            return ACK_REFUSED
        if self.state == S_CALIBRATING:
            return ACK_REFUSED
        self.faults &= ~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT) & 0xFF
        if self.mode not in (M_DRIVE, M_WHEELS_TEST):
            self.mode = M_DRIVE
        self.armed = True
        if self.state in (S_ESTOP, S_FALLEN):
            self.state = S_IDLE
        self.apply_mode()
        self.event = "armed"
        return ACK_OK

    def do_mode(self, now, src, m):
        if m > M_CALIBRATE:
            return ACK_BAD_PAYLOAD
        if self.owner not in (0, src):
            return ACK_NOT_OWNER
        if m == M_CALIBRATE:
            if self.state in (S_ACTIVE, S_WHEELS_TEST, S_ESTOP):
                self.event = "calibrate refused: disarm first"
                return ACK_REFUSED
            self.mode, self.armed = m, False
            self.enter(S_CALIBRATING)
            self.cal_until = now + CALIBRATE_MS
            self.event = "calibrating IMU: keep the rover still"
            return ACK_OK
        if self.state == S_CALIBRATING:
            return ACK_REFUSED
        self.mode = m
        if m == M_IDLE:
            self.armed = False
        self.apply_mode()
        return ACK_OK

    def on_frame(self, now, src, typ, payload: bytes) -> Tuple[bool, int]:
        if typ == P.ESTOP:
            self.armed = False
            self.enter(S_ESTOP)
            self.event = "ESTOP"
            if 0 <= src < len(self.seen):
                self.last_rx[src], self.seen[src] = now, True
            return True, ACK_OK
        if src not in (P.SRC_PHONE, P.SRC_STUDIO, P.SRC_GAMEPAD):
            return False, ACK_REFUSED
        self.last_rx[src], self.seen[src] = now, True
        if src == self.owner:
            self.faults &= ~F_CMD_TIMEOUT & 0xFF
        n = len(payload)
        if typ in (P.DRIVE, P.DRIVE3):
            if typ == P.DRIVE:
                if n != 6:
                    return True, ACK_BAD_PAYLOAD
                v, w, ttl = struct.unpack("<hhH", payload)
            else:
                if n != 8:
                    return True, ACK_BAD_PAYLOAD
                v, _vy, w, ttl = struct.unpack("<hhhH", payload)    # no crab steering: vy ignored
            if self.owner == 0 or src != self.owner:
                return True, ACK_NOT_OWNER
            if self.state == S_ESTOP:
                return False, ACK_REFUSED
            c = self.cfg()
            self.target_v = clampf(float(v), -c["max_speed_mm_s"], c["max_speed_mm_s"])
            self.target_w = clampf(float(w), -c["max_turn_mrad_s"], c["max_turn_mrad_s"])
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
            self.target_v = self.target_w = 0.0
            self.drive_active = False
            self.event = "ownership transferred"
            return True, ACK_OK
        return False, ACK_OK

    def tick(self, now, dt, pitch, roll, vbat_mv):
        c = self.cfg()
        if vbat_mv < LOW_BATT_MV:
            self.high_since = None
            self.low_since = now if self.low_since is None else self.low_since
            if not (self.faults & F_LOW_BATT) and now - self.low_since >= LOW_BATT_HOLD_MS:
                self.faults |= F_LOW_BATT
                self.event = "low battery"
        elif vbat_mv > LOW_BATT_MV + LOW_BATT_HYST_MV:
            self.low_since = None
            self.high_since = now if self.high_since is None else self.high_since
            if (self.faults & F_LOW_BATT) and now - self.high_since >= LOW_BATT_HOLD_MS:
                self.faults &= ~F_LOW_BATT & 0xFF
        if self.owner and self.seen[self.owner] and now - self.last_rx[self.owner] > c["cmd_timeout_ms"]:
            if not (self.faults & F_CMD_TIMEOUT):
                self.event = "command timeout: setpoint 0"
            self.faults |= F_CMD_TIMEOUT
        if self.state == S_CALIBRATING and now >= self.cal_until:
            self.state, self.mode, self.armed = S_IDLE, M_DRIVE, False
            self.faults &= ~F_IMU & 0xFF
            self.event = "IMU calibration done"
        fa = c["fall_angle_deg"]
        tilted = abs(pitch) > fa or abs(roll) > fa
        upright = abs(pitch) < fa * UPRIGHT_FRACTION and abs(roll) < fa * UPRIGHT_FRACTION
        if self.state in (S_ACTIVE, S_WHEELS_TEST) and tilted:
            self.faults |= F_TILT
            self.enter(S_FALLEN)
            self.event = "fallen: motors off"
        elif self.state == S_FALLEN:
            if self.armed and upright:
                if self.upright_since is None:
                    self.upright_since = now
                if now - self.upright_since >= REARM_UPRIGHT_MS:
                    self.faults &= ~F_TILT & 0xFF
                    self.enter(S_WHEELS_TEST if self.mode == M_WHEELS_TEST else S_ACTIVE)
                    self.event = "upright again: active"
            else:
                self.upright_since = None
        tv = tw = 0.0
        active = self.motors_enabled()
        if active and self.drive_active and now < self.drive_expiry and not (self.faults & F_CMD_TIMEOUT):
            tv, tw = self.target_v, self.target_w
        else:
            self.drive_active = False
        if self.faults & F_LOW_BATT:
            tv *= LOW_BATT_SPEED_SCALE
            tw *= LOW_BATT_SPEED_SCALE
        if active:
            self.cmd_v = approach(self.cmd_v, tv, c["max_accel_mm_s2"] * dt)
            self.cmd_w = approach(self.cmd_w, tw, c["max_turn_mrad_s"] * TURN_RAMP_PER_S * dt)
        else:
            self.cmd_v = self.cmd_w = 0.0


# =============================================================================== the twin
class Rover6Sim:
    robot_id = "rover6"

    def __init__(self, mjcf_path: Optional[str] = None, params: Optional[dict] = None, seed: int = 0,
                 realtime_render: bool = False):
        self.mjcf_path = mjcf_path or DEFAULT_MJCF
        self.m = mujoco.MjModel.from_xml_path(self.mjcf_path)
        self.d = mujoco.MjData(self.m)
        self.rng = np.random.default_rng(seed)
        table, self.joint_names = load_manifest()
        self.param_table = {pid: (name, lo, hi) for pid, name, _d, lo, hi in table}
        self.param_ids = {name: pid for pid, name, _d, _lo, _hi in table}
        self.params: Dict[int, float] = {pid: float(dv) for pid, _n, dv, _lo, _hi in table}
        self.sim_cfg = dict(SIM_DEFAULTS)
        for k, v in dict(params or {}).items():
            self.set_param(k, v)
        self.saved_params = dict(self.params)
        m = self.m
        self._bid = m.body("base_link").id
        self._jadr = [m.jnt_qposadr[m.joint(n).id] for n in self.joint_names]
        self._sv = {n: m.actuator(n + "_servo").id for n in SERVOS}
        self._sq = {n: m.jnt_qposadr[m.joint(n).id] for n in SERVOS}
        self._wa = np.array([m.actuator(w + "_motor").id for w in WHEELS])
        self._wdof = np.array([m.joint(w + "_joint").dofadr[0] for w in WHEELS])
        self._wqadr = np.array([m.joint(w + "_joint").qposadr[0] for w in WHEELS])
        self._wside = np.array([1 if w.startswith("left") else -1 for w in WHEELS])
        self._tyre = np.array([m.geom(w + "_tyre").id for w in WHEELS])
        self._tyre_set = {int(g): i for i, g in enumerate(self._tyre)}
        self._wheel_r = float(m.geom_size[self._tyre[0], 0])
        self._wpos = {k: v for k, v in GEO.wheel_positions().items()}
        self._steer_of = {"left_wheel_1": "left_front_steer", "left_wheel_3": "left_rear_steer",
                          "right_wheel_1": "right_front_steer", "right_wheel_3": "right_rear_steer"}
        self._steer_lim = math.radians(GEO.P["steer_range"])
        self._hip_lim = math.radians(GEO.P["hip_range"])
        self._motor_from_cfg()
        self._sa, self._sg = m.sensor("imu_accel"), m.sensor("imu_gyro")
        self._terrain_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] == 0}
        self._mass0 = m.body_mass.copy()
        self.terrain = "flat"
        self.viewer = None
        if realtime_render:
            try:
                from mujoco import viewer as _v
                self.viewer = _v.launch_passive(self.m, self.d)
            except Exception:
                self.viewer = None
        self.reset()

    def _motor_from_cfg(self):
        rpm = self.sim_cfg["motor_rpm"]
        self._w0_nom = rpm * 2 * math.pi / 60.0
        self._ts_nom = self.sim_cfg["motor_stall_nm"] * GEO.P["motor_no_load_rpm"] / rpm    # another rpm = another gear ratio
        self._kv = self._ts_nom / self._w0_nom

    # ------------------------------------------------------------------ params
    def set_param(self, key, value) -> float:
        if isinstance(key, str) and key in self.sim_cfg:
            self.sim_cfg[key] = float(value)
            if key.startswith("motor_") and hasattr(self, "_w0_nom"):
                self._motor_from_cfg()
            return float(value)
        pid = key if isinstance(key, int) else self.param_ids.get(key)
        if pid not in self.param_table:
            raise KeyError(key)
        _n, lo, hi = self.param_table[pid]
        v = float(value)
        if not math.isfinite(v):
            v = self.params[pid]
        self.params[pid] = min(max(v, lo), hi)
        return self.params[pid]

    def p(self, name):
        return self.params[self.param_ids[name]]

    def _cfg(self):
        return {n: self.params[pid] for n, pid in self.param_ids.items()}

    # ------------------------------------------------------------------ reset / terrain
    def reset(self, randomize: bool = False) -> None:
        m = self.m
        if randomize:
            r = self.rng
            self.sim_cfg.update(friction=float(r.uniform(0.7, 1.2)), stall_scale=float(r.uniform(0.85, 1.15)),
                                gyro_bias_dps=float(r.uniform(-0.3, 0.3)), soc_start=float(r.uniform(0.5, 1.0)),
                                accel_noise=SIM_DEFAULTS["accel_noise"] * float(r.uniform(0.5, 2)),
                                gyro_noise_dps=SIM_DEFAULTS["gyro_noise_dps"] * float(r.uniform(0.5, 2)))
            m.body_mass[:] = self._mass0
            m.body_mass[self._bid] = self._mass0[self._bid] * float(r.uniform(0.9, 1.1))
        else:
            m.body_mass[:] = self._mass0
        m.geom_friction[self._tyre, 0] = self.sim_cfg["friction"]
        mujoco.mj_setConst(m, self.d)
        self.time = 0.0
        self._tick = 0
        self.sup = Supervisor(self._cfg)
        self.filt = TiltFilter()
        self.pitch = self.roll = self.pitch_rate = self.roll_rate = self.yaw_rate = 0.0
        self.v_left = self.v_right = 0.0
        self.x = self.y = self.heading = 0.0
        self.soc = self.sim_cfg["soc_start"]
        self.current_a = I_IDLE_A
        self.vbat = self._ocv()
        self.led = (0, 0, 0, 0)
        self._push_until, self._push_f = -1.0, 0.0
        self._duty = np.zeros(len(WHEELS))
        self._yaw_i = 0.0
        self._wi = np.zeros(len(WHEELS))               # wheel speed loop integrators (duty)
        self._enc_q = None                             # slotted-disc encoder model state (see _encoder_speeds)
        self._b = 0.0                                   # hip common-mode target (rad, + = rockers nose up)
        self._steer_cmd = {n: 0.0 for n in SERVOS[2:]}  # rate-limited steering targets (rad)
        self._servo_target = {n: 0.0 for n in SERVOS}
        self.moves = moves.MoveRunner()
        self._mv = dict(moves.ZERO)
        self._mv_heading0 = 0.0
        self._logs: List[Tuple[int, str]] = []
        self._skill: Optional[list] = None
        self._skill_duty: Optional[np.ndarray] = None
        self._skill_steer: Optional[Dict[str, float]] = None
        self._gyro = np.zeros(3)
        self._acc = np.array([0.0, 0.0, G])
        self._place(self.terrain)

    def _place(self, name):
        m, d = self.m, self.d
        mujoco.mj_resetData(m, d)
        y, x = LANES.get(name, LANES["flat"])
        d.qpos[0:3] = [x, y, m.body_pos[self._bid][2]]
        d.qpos[3:7] = [1, 0, 0, 0]
        d.ctrl[:] = 0
        mujoco.mj_forward(m, d)
        for _ in range(int(0.4 / m.opt.timestep)):
            mujoco.mj_step(m, d)
        d.time = 0.0
        self._origin = d.qpos[0:2].copy()

    def set_terrain(self, name: str) -> None:
        if name not in LANES:
            return
        self.terrain = name
        self._place(name)
        self.sup.cmd_v = self.sup.cmd_w = 0.0
        self.filt = TiltFilter()
        self.x = self.y = self.heading = 0.0
        self._b = 0.0
        self._steer_cmd = {n: 0.0 for n in SERVOS[2:]}

    # ------------------------------------------------------------------ protocol
    def _now_ms(self):
        return int(round(self.time * 1000.0))

    def handle(self, msg_type: int, payload: bytes, src: int, seq: int = 0) -> List[Tuple[int, bytes]]:
        out: List[Tuple[int, bytes]] = []
        payload = bytes(payload)
        ack = lambda st: out.append((P.ACK, P.ack(msg_type, seq, st)))
        send_ack, status = self.sup.on_frame(self._now_ms(), src, msg_type, payload)
        if send_ack:
            ack(status)
        n = len(payload)
        moving = self.sup.motors_enabled()
        if msg_type == P.HELLO:
            if n != 17:
                ack(ACK_BAD_PAYLOAD)
            else:
                caps = 0x01 | 0x02 | 0x08 | 0x10
                out.append((P.INFO, P.info(255, 3, caps, FW_VERSION, "Rover6-SIM")))
                out += [(P.PARAM, P.param(pid, v)) for pid, v in sorted(self.params.items())]
        elif msg_type == P.PARAM_SET:
            if n != 5 or payload[0] not in self.param_table:
                ack(ACK_BAD_PAYLOAD)
            else:
                pid, val = struct.unpack("<Bf", payload)
                out.append((P.PARAM, P.param(pid, self.set_param(pid, val))))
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
            if moving:
                ack(ACK_REFUSED)
                out.append((P.LOG, P.log(2, "PARAM_SAVE refused while active: disarm first")))
            else:
                self.saved_params = dict(self.params)
                ack(ACK_OK)
        elif msg_type == P.WIFI_SET:
            ok = n >= 2 and 1 + payload[0] < n and 2 + payload[0] + payload[1 + payload[0]] == n
            ack(ACK_BAD_PAYLOAD if not ok else (ACK_REFUSED if moving else ACK_OK))
        elif msg_type == P.EMOTE_LED:
            if n != 4:
                ack(ACK_BAD_PAYLOAD)
            else:
                self.led = tuple(payload)
        elif msg_type == P.SKILL:
            ack(self._on_skill(payload, src))
        if self._skill and (msg_type == P.ESTOP or (msg_type == P.ARM and n == 1 and payload[0])
                            or msg_type == P.MODE):
            self._skill_end(False, f"aborted by {str(P.TYPE_NAMES.get(msg_type, msg_type)).upper()}")
        if self.moves.busy and (msg_type == P.ESTOP or (msg_type == P.ARM and n == 1 and not payload[0])):
            self.moves.stop("disarmed" if msg_type == P.ARM else "ESTOP")
        return out

    # ------------------------------------------------------------------ skills + moves
    def _log(self, level: int, text: str) -> None:
        self._logs.append((level, text))

    def drain_logs(self) -> List[Tuple[int, str]]:
        for e in self.moves.drain():
            self._logs.append((1 if " refused" not in e else 2, e))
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
            return ACK_OK
        if self._skill:
            self._log(2, f"skill {name} refused: {self._skill[1]} is running")
            return ACK_REFUSED
        if self.sup.state != S_IDLE:
            self._log(2, f"skill {name} refused: disarm first (state {P.STATES[self.sup.state]})")
            return ACK_REFUSED
        self.sup.owner = self.sup.owner or src
        self._skill = [sid, name, getattr(self, "_sk_" + name)(arg)]
        self._log(1, f"skill {name} start")
        return ACK_OK

    def _on_move(self, sid: int, act: int, arg: int, src: int) -> int:
        """Moves: owner only, while ACTIVE; a new move replaces the running one; SKILL stop ends it;
        a DRIVE that moves cancels it."""
        if sid not in moves.MOVES:
            return P.ACK_UNKNOWN_SKILL
        name = moves.MOVES[sid][0]
        if act == 1 and self.sup.state != S_ACTIVE:
            self._log(2, f"move {name} refused: arm first (state {P.STATES[self.sup.state]})")
            return ACK_REFUSED
        if self.sup.owner == 0 or src != self.sup.owner:
            return ACK_NOT_OWNER
        if act == 0:
            if self.moves.busy and sid == self.moves.mid:
                self.moves.stop("stopped")
            return ACK_OK
        self.moves.start(sid, arg)
        return ACK_OK

    def _skill_end(self, ok: bool, summary: str) -> None:
        name = self._skill[1] if self._skill else "?"
        self._skill, self._skill_duty, self._skill_steer = None, None, None
        self._log(1 if ok else 2, f"skill {name} done {'PASS' if ok else 'FAIL'} {summary}".rstrip())

    def _skill_tick(self) -> None:
        if not self._skill:
            return
        if self.sup.state != S_IDLE:
            self._skill_end(False, f"aborted: state {P.STATES[self.sup.state]}")
            return
        try:
            next(self._skill[2])
        except StopIteration as e:
            ok, summary = e.value if isinstance(e.value, tuple) else (False, "no result")
            self._skill_end(bool(ok), str(summary))

    def _hold(self, seconds: float, sample=None):
        t_end = self.time + seconds - 1e-9
        while self.time < t_end:
            if sample:
                sample()
            yield

    def _sk_imu_check(self, arg: int):
        rows = []
        yield from self._hold(IMU_CHECK_S, lambda: rows.append((self.pitch, self.roll, *self._gyro,
                                                                float(np.linalg.norm(self._acc)) / G)))
        a = np.array(rows)
        mean, std = a.mean(axis=0), a.std(axis=0)
        bias, noise, acc_g = mean[2:5], float(std[2:5].max()), float(mean[5])
        ok = bool(np.all(np.abs(bias) < IMU_STILL_BIAS_DPS) and noise < IMU_STILL_NOISE_DPS and abs(acc_g - 1) < 0.1)
        self._log(1 if ok else 2, f"imu pitch_deg={mean[0]:+.2f} roll_deg={mean[1]:+.2f} gyro_bias_x={bias[0]:+.3f} "
                                  f"gyro_bias_y={bias[1]:+.3f} gyro_bias_z={bias[2]:+.3f} noise_dps={noise:.3f} "
                                  f"accel_g={acc_g:.3f} " + ("ok" if ok else "FAIL - not still or not calibrated"))
        return ok, (f"still (bias {np.abs(bias).max():.2f} deg/s, noise {noise:.2f} deg/s)" if ok else
                    f"not still or not calibrated (bias {np.abs(bias).max():.2f} deg/s, noise {noise:.2f} deg/s, "
                    f"|a| {acc_g:.2f} g)")

    def _sk_servo_scan(self, arg: int):
        yield from self._hold(0.2)
        volt = self.vbat / 1000.0
        for i, n in enumerate(SERVOS):
            q = math.degrees(float(self.d.qpos[self._sq[n]]))
            self._log(1, f"servo id={i + 1} joint={n} pos_deg={q:+.1f} volt={volt:.1f} temp=31 ok")
        return True, f"{len(SERVOS)}/{len(SERVOS)} servos answer ({volt:.1f} V)"

    def _sk_wheel_test(self, arg: int):
        duty = clampf((arg or 40) / 100.0, 0.1, 1.0)
        bad = []
        for ch, wname in enumerate(WHEELS):
            speeds = []
            for sign in (1.0, -1.0):
                self._skill_duty = np.zeros(len(WHEELS))
                self._skill_duty[ch] = sign * duty
                t_mid = self.time + CHANNEL_TEST_S / 2
                vs: List[float] = []
                yield from self._hold(CHANNEL_TEST_S, lambda: vs.append(float(self.d.qvel[self._wdof[ch]]) * self._wheel_r * 1000.0)
                                      if self.time >= t_mid else None)
                speeds.append(float(np.mean(vs)) if vs else 0.0)
            self._skill_duty = np.zeros(len(WHEELS))
            yield from self._hold(0.1)
            fwd, back = speeds
            verdict = "fwd_back" if fwd > 20 and back < -20 else ("rev" if fwd < -20 and back > 20 else "stalled")
            if verdict != "fwd_back":
                bad.append(wname)
            self._log(1 if verdict == "fwd_back" else 2,
                      f"ch {ch + 1} name={wname} duty_pct={duty * 100:.0f} fwd_mm_s={fwd:+.0f} back_mm_s={back:+.0f} "
                      f"dir={verdict} expected=fwd_back " + ("ok" if verdict == "fwd_back" else
                                                           ("FAIL - reversed (swap the motor leads)" if verdict == "rev" else "FAIL - stalled")))
        return (not bad), ("6/6 wheels forward then back" if not bad else f"check {', '.join(bad)}")

    def _sk_steer_check(self, arg: int):
        amp = math.radians(clampf(arg or 40, 10, 65))
        worst = {n: 0.0 for n in SERVOS[2:]}
        for tgt in (amp, -amp, 0.0):
            self._skill_steer = {n: tgt for n in SERVOS[2:]}
            yield from self._hold(0.6)
            for n in SERVOS[2:]:
                err = abs(math.degrees(float(self.d.qpos[self._sq[n]]) - tgt))
                worst[n] = max(worst[n], err)
        self._skill_steer = None
        bad = [n for n, e in worst.items() if e > 3.0]
        for n, e in worst.items():
            self._log(1 if e <= 3.0 else 2, f"steer {n} name={n} sweep_deg={math.degrees(amp):.0f} max_err_deg={e:.1f} "
                                            + ("ok" if e <= 3.0 else "FAIL - check the horn / bracket"))
        return (not bad), (f"4 corners to +-{math.degrees(amp):.0f} deg, worst {max(worst.values()):.1f} deg off"
                           if not bad else f"check {', '.join(bad)}")

    def _sk_suspension_check(self, arg: int):
        prev = self.terrain
        self.set_terrain("step")
        yield from self._hold(0.3)
        v0 = self._w0_nom * (self.vbat / 1000.0 / MOTOR_RATED_V) * self._wheel_r * 1000.0
        q = np.array(self.joints())
        lo, hi = q.copy(), q.copy()
        t_end = self.time + SUSP_MAX_S
        while self.time < t_end:
            self._skill_duty = np.full(len(WHEELS), FF_GAIN * SUSP_DRIVE_MM_S / v0 + FF_STATIC_DUTY)
            q = np.array(self.joints())
            lo, hi = np.minimum(lo, q), np.maximum(hi, q)
            if np.all(np.degrees(hi[:4] - lo[:4]) > 2 * SUSP_MIN_SWING_DEG) and self.x > 700:
                break
            yield
        self._skill_duty = np.zeros(len(WHEELS))
        yield from self._hold(0.3)
        swing = np.degrees(hi - lo)
        bad = []
        for i, name in enumerate(self.joint_names[:4]):
            stiff = swing[i] < SUSP_MIN_SWING_DEG
            if stiff:
                bad.append(name)
            self._log(1 if not stiff else 2, f"joint {name} name={name} swing_deg={swing[i]:.1f} "
                                             f"min_deg={math.degrees(lo[i]):+.1f} max_deg={math.degrees(hi[i]):+.1f} "
                                             + ("FAIL - stiff: check the pivot" if stiff else "ok"))
        self.set_terrain(prev)
        return (not bad), (f"over the 80 mm step: rockers and bogies swung {swing[:4].min():.0f}-{swing[:4].max():.0f} deg"
                           if not bad else f"stiff: {', '.join(bad)}")

    # ------------------------------------------------------------------ physics + firmware loop
    def push(self, force_n: float, duration_s: float = 0.2) -> None:
        self._push_f = float(force_n)
        self._push_until = self.time + float(duration_s)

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
        m, d = self.m, self.d
        vs = self.vbat / 1000.0 / MOTOR_RATED_V
        ts = self._ts_nom * vs * self.sim_cfg["stall_scale"]
        wa = self._wa
        m.actuator_forcerange[wa, 0] = -ts
        m.actuator_forcerange[wa, 1] = ts
        m.actuator_gainprm[wa, 0] = self._kv * self.sim_cfg["stall_scale"]
        m.actuator_biasprm[wa, 2] = -self._kv * self.sim_cfg["stall_scale"]
        d.ctrl[wa] = self._duty * self._w0_nom * vs
        # hips: virtual differential, re-evaluated every physics step (the servo's own loop is ~1 kHz)
        qL, qR = float(d.qpos[self._sq["left_rocker"]]), float(d.qpos[self._sq["right_rocker"]])
        mv = self._mv
        hold = clampf(mv["hold"], 0.0, 1.0)
        diff = (1 - hold) * (qL - qR) + hold * math.radians(mv["roll"])
        lim = self._hip_lim
        bc = self._b + math.radians(mv["pitch"])                   # moves pitch the body by feed-forward
        tL = clampf(bc + diff / 2, -lim, lim)
        tR = clampf(bc - diff / 2, -lim, lim)      # wave: only the left rocker swings nose up (hold = 1)
        d.ctrl[self._sv["left_rocker"]] = tL
        d.ctrl[self._sv["right_rocker"]] = tR
        for n in SERVOS[2:]:
            d.ctrl[self._sv[n]] = self._steer_cmd[n]
        d.xfrc_applied[self._bid] = 0
        if self.time < self._push_until:
            R = d.xmat[self._bid].reshape(3, 3)
            fwd = np.array([R[0, 0], R[1, 0], 0.0])
            fwd /= np.linalg.norm(fwd) + 1e-9
            d.xfrc_applied[self._bid, :3] = self._push_f * fwd
        mujoco.mj_step(m, d)
        self.time += h

    def _ocv(self):
        cell = 3.30 + 0.62 * self.soc + 0.28 * self.soc ** 4 - 0.25 * math.exp(-self.soc / 0.06)
        return 2000.0 * cell

    def _encoder_speeds(self, dt):
        """Wheel speeds (mm/s) as the firmware can know them: a 20-slot disc on each TT motor's inner shaft stub read by
        one slotted opto sensor = ENC_EDGES edges per wheel turn (6.3 mm of travel each), no direction signal.  Speed =
        one edge spacing / the time between the last two edges (timer capture), falling towards zero while no new edge
        arrives; the sign is the sign of the duty being applied."""
        q = self.d.qpos[self._wqadr].copy()
        t = self.time
        if self._enc_q is None:
            self._enc_q = q.copy(); self._enc_cnt = np.floor(q / ENC_STEP); self._enc_t = np.full(len(q), t)
            self._enc_spd = np.zeros(len(q))
        cnt = np.floor(q / ENC_STEP)
        for i in range(len(q)):
            n = int(cnt[i] - self._enc_cnt[i])
            if n:
                dq = q[i] - self._enc_q[i]
                edge = (cnt[i] if n > 0 else cnt[i] + 1) * ENC_STEP            # the last edge crossed in this step
                te = t - dt * (q[i] - edge) / dq if abs(dq) > 1e-12 else t     # its time, interpolated (timer capture)
                span = max(te - self._enc_t[i], 1e-4)
                self._enc_spd[i] = abs(n) * ENC_STEP / span
                self._enc_t[i] = te; self._enc_cnt[i] = cnt[i]
            else:
                self._enc_spd[i] = min(self._enc_spd[i], ENC_STEP / max(t - self._enc_t[i], 1e-4))
                if t - self._enc_t[i] > ENC_TIMEOUT_S:
                    self._enc_spd[i] = 0.0
        self._enc_q = q
        sign = np.where(np.abs(self._duty) > 1e-3, np.sign(self._duty), np.sign(self.d.qvel[self._wdof]))
        return sign * self._enc_spd * self._wheel_r * 1000.0

    def _control(self, dt):
        now = self._now_ms()
        cfg = self._cfg()
        d = self.d
        # 1. IMU
        a = d.sensordata[self._sa.adr[0]:self._sa.adr[0] + 3] + self.rng.normal(0, self.sim_cfg["accel_noise"], 3)
        g = np.degrees(d.sensordata[self._sg.adr[0]:self._sg.adr[0] + 3]) \
            + self.rng.normal(0, self.sim_cfg["gyro_noise_dps"], 3) + self.sim_cfg["gyro_bias_dps"]
        self.filt.update(a, g, dt)
        self.pitch, self.roll = self.filt.pitch, self.filt.roll
        self.roll_rate, self.pitch_rate, self.yaw_rate = float(g[0]), float(g[1]), float(g[2])
        self._gyro, self._acc = g, a
        # 2. battery
        tau_w = np.abs(d.actuator_force[self._wa])
        tau_s = np.abs([d.actuator_force[self._sv[n]] for n in SERVOS])
        self.current_a = (I_IDLE_A + float(np.sum(tau_w)) / max(self._ts_nom, 1e-9) * I_STALL_A
                          + float(np.sum(tau_s)) / GEO.P["servo_stall_nm"] * I_SERVO_STALL_A)
        self.soc = max(0.0, self.soc - self.current_a * dt / (3.0 * 3600.0))
        self.vbat = max(5000.0, self._ocv() - 1000.0 * self.current_a * self.sim_cfg["r_int_ohm"])
        # 3. supervisor + skills
        self.sup.tick(now, dt, self.pitch, self.roll, self.vbat)
        self._skill_tick()
        active = self.sup.motors_enabled()
        v, w = (self.sup.cmd_v, self.sup.cmd_w * 0.001) if active else (0.0, 0.0)
        # 4. moves (parked only: a DRIVE that moves cancels the move)
        if self.moves.busy and (not active or abs(self.sup.target_v) > 5 or abs(self.sup.target_w) > 50):
            self.moves.stop("driving" if active else "disarmed")
        self._mv = self.moves.update(dt) if active else dict(moves.ZERO)
        mv = self._mv
        if self.moves.busy and self.moves.t <= dt + 1e-9:
            self._mv_heading0 = self.heading
        if mv["yaw"]:
            w = mv["yaw"]
        elif mv["yaw_to"] is not None:                       # heading loop on the gyro heading
            err = math.radians(((self.heading - self._mv_heading0) + 180.0) % 360.0 - 180.0)
            w = clampf(4.0 * (mv["yaw_to"] - err), -1.6, 1.6)
        # 5. hips: body-level loop on the common mode b (pitch + = nose down = rockers nose up vs. the body)
        lim = self._hip_lim - math.radians(HIP_MARGIN_DEG)
        trim = math.radians(cfg["hip_trim_deg"])
        pr = math.radians(clampf(self.pitch, -LEVEL_MAX_DEG, LEVEL_MAX_DEG))
        kl = cfg["level_gain"] if (active or self.sup.state == S_IDLE) and self.sup.state != S_FALLEN else 0.0
        target_pitch = trim + math.radians(mv["pitch"])       # wanted body pitch (rad, + nose down); the move's
                                                              # pitch is also fed forward to the hips (_physics_step)
        if kl > 0:
            self._b = clampf(self._b - kl * (pr - target_pitch) * dt * 2.0, -lim, lim)
        else:
            self._b = approach(self._b, trim, 0.5 * dt)
        # 6. Ackermann: steering targets (rate limited) + wheel speeds
        # steering follows the commanded twist only (feed-forward geometry); the gyro yaw-rate PI trims the
        # wheel speeds left/right (it holds the heading when w = 0 and makes up scrub in tight turns)
        corr = 0.0
        if active and (abs(v) > 20 or abs(w) > 0.05):
            e = w - math.radians(self.yaw_rate)
            self._yaw_i = clampf(self._yaw_i + e * dt, -YAW_I_MAX, YAW_I_MAX)
            corr = YAW_KP * e + YAW_KI * self._yaw_i
        else:
            self._yaw_i = 0.0
        cur = {wn: self._steer_cmd[sn] for wn, sn in self._steer_of.items()}
        kin = GEO.ackermann(v, w, self._wpos, self._steer_lim, cur)
        rate = math.radians(cfg["steer_speed_dps"]) * dt
        steer_tgt = {}
        for wn, sn in self._steer_of.items():
            ang = kin[wn][0]
            if ang is None:
                ang = self._steer_cmd[sn] if abs(w) < 1e-3 and abs(v) < 1 else 0.0
            if self._mv["toe"]:
                ang += math.radians(self._mv["toe"]) * (1 if "front" in sn else -1) * (1 if sn.startswith("left") else -1)
            if sn == "left_front_steer" and self._mv["wave"]:
                ang = math.radians(self._mv["wave"])
            steer_tgt[sn] = clampf(ang, -self._steer_lim, self._steer_lim)
        if self._skill_steer is not None:
            steer_tgt = dict(self._skill_steer)
        for sn, tg in steer_tgt.items():
            self._steer_cmd[sn] = approach(self._steer_cmd[sn], tg, rate)
        # wheels wait for the steering: scale speeds by the worst corner error
        err = max(abs(float(d.qpos[self._sq[sn]]) - steer_tgt[sn]) for sn in steer_tgt)
        wait = clampf(1.0 - (math.degrees(err) - STEER_WAIT_DEG / 2) / STEER_WAIT_DEG, 0.0, 1.0)
        v0 = self._w0_nom * (self.vbat / 1000.0 / MOTOR_RATED_V) * self._wheel_r * 1000.0
        ff = lambda s: (FF_GAIN * s / v0 + math.copysign(FF_STATIC_DUTY, s)) if abs(s) > 5.0 else 0.0
        wv = self._encoder_speeds(dt)                                     # encoder wheel speeds (mm/s)
        if active:
            vmax = cfg["max_speed_mm_s"] * 1.6
            sp = np.clip(np.array([kin[wn][1] - corr * self._wpos[wn][1] for wn in WHEELS]) * wait, -vmax, vmax)
            # per-wheel speed loop: feed-forward + PI on the encoder speed (full torque when a wheel is blocked)
            err = sp - wv
            moving = np.abs(sp) > 5.0
            self._wi = np.where(moving, np.clip(self._wi + WHEEL_KI * err * dt, -WHEEL_I_MAX, WHEEL_I_MAX), 0.0)
            ffd = np.array([ff(x) for x in sp])
            self._duty = np.where(moving, np.clip(ffd + WHEEL_KP * err + self._wi, -1, 1), 0.0)
        else:
            self._wi[:] = 0.0
            self._duty = np.zeros(len(WHEELS))
        if self._skill_duty is not None:
            self._duty = self._skill_duty.astype(float)
        # 7. side speeds (along the body x) + odometry from the gyro heading
        cosd = np.array([math.cos(float(d.qpos[self._sq[self._steer_of[wn]]])) if wn in self._steer_of else 1.0
                         for wn in WHEELS])
        along = wv * cosd
        self.v_left = float(np.mean(along[self._wside > 0]))
        self.v_right = float(np.mean(along[self._wside < 0]))
        ds = 0.5 * (self.v_left + self.v_right) * dt
        self.heading = ((self.heading + self.yaw_rate * dt) + 180.0) % 360.0 - 180.0
        hd = math.radians(self.heading)
        self.x += ds * math.cos(hd)
        self.y += ds * math.sin(hd)

    # ------------------------------------------------------------------ telemetry
    def state(self) -> "protocol.State":
        return P.State(
            t_ms=self._now_ms() & 0xFFFFFFFF, pitch_deg=self.pitch, pitch_rate_dps=self.pitch_rate,
            yaw_rate_dps=self.yaw_rate, v_left=self.v_left, v_right=self.v_right, x_mm=self.x, y_mm=self.y,
            heading_deg=self.heading, vbat_mv=int(self.vbat), state=self.sup.state, faults=self.sup.faults,
            owner=self.sup.owner, cmd_v=self.sup.cmd_v, cmd_w=self.sup.cmd_w, loop_us=int(1e6 / CONTROL_HZ))

    def joints(self) -> List[float]:
        """8 joint angles (rad) in manifest order: hips, bogies (+ = nose up), steering (+ = left)."""
        return [float(self.d.qpos[a]) for a in self._jadr]

    # ------------------------------------------------------------------ eval helpers
    @property
    def fsm(self):
        return self.sup.state

    def wheel_contacts(self) -> np.ndarray:
        c = np.zeros(len(self._tyre), bool)
        d = self.d
        for k in range(d.ncon):
            g1, g2 = int(d.contact[k].geom1), int(d.contact[k].geom2)
            if g1 in self._tyre_set and g2 in self._terrain_geoms:
                c[self._tyre_set[g1]] = True
            elif g2 in self._tyre_set and g1 in self._terrain_geoms:
                c[self._tyre_set[g2]] = True
        return c

    def ground_truth(self) -> dict:
        d = self.d
        w, x, y, z = d.qpos[3:7]
        pitch = math.degrees(math.asin(clampf(2 * (w * y - z * x), -1, 1)))
        roll = math.degrees(math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
        yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        R = d.xmat[self._bid].reshape(3, 3)
        fwd = np.array([R[0, 0], R[1, 0]]); fwd /= np.linalg.norm(fwd) + 1e-9
        return dict(x=float(d.qpos[0]) - self._origin[0], y=float(d.qpos[1]) - self._origin[1], z=float(d.qpos[2]),
                    pitch_deg=pitch, roll_deg=roll, yaw=yaw, v_fwd=float(d.qvel[:2] @ fwd),
                    yaw_rate=float(d.qvel[5]))

    def start_driving(self, src: int = P.SRC_STUDIO) -> None:
        self.handle(P.HELLO, P.hello(src, "eval"), src)
        self.handle(P.CLAIM, P.claim(True), src)
        self.handle(P.ARM, P.arm(True), src)
