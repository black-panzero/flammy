"""FlamySim — a "virtual firmware" twin of Flamy in MuJoCo.

The firmware half is a line-by-line Python port of the ESP32 firmware's pure-C++ libraries
(robots/flamy/firmware/lib/):
  imu_math/src/comp_filter.h      -> ComplementaryFilter (modified complementary filter)
  controller/src/controller.{h,cpp} -> BalanceController (speed PI @50 Hz, pitch PD(+I), a_cmd
                                       integration, yaw split, clamps, anti-windup)
  safety/src/safety.{h,cpp}       -> Supervisor (state machine, ownership, TTL, timeouts, ramps)
  src/comms.cpp dispatch          -> FlamySim.handle (HELLO/PARAM_*/WIFI/EMOTE replies)
  src/control.cpp control_task    -> FlamySim._control (order of operations, odometry)
  src/motors_stepper.cpp          -> step generator model (setSpeedInMilliHz + ramp accel
                                       STEPPER_TRACK_ACCEL_STEPS_S2, min speed stop)
Keep it in sync with those files.  The physics half is MuJoCo with the CAD-derived model
(robots/flamy/mjcf/scene.xml); the wheels are velocity servos tracking the step generator.
Studio wraps FlamySim in a UDP server (sim_robot.py).
"""
from __future__ import annotations

import math
import os
import struct
import sys
from collections import deque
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

P = protocol
G = 9.80665
CONTROL_HZ = 200
FW_VERSION = "sim-0.2.0"
NOMINAL_PHONE_G = 174.0

S_BOOT, S_IDLE, S_ARMED_WAIT, S_BALANCING, S_FALLEN, S_ESTOP, S_WHEELS_TEST, S_CALIBRATING = range(8)
M_IDLE, M_BALANCE, M_WHEELS_TEST, M_CALIBRATE = range(4)
F_IMU, F_LOW_BATT, F_CMD_TIMEOUT, F_TILT, F_MOTOR, F_BROWNOUT = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
ACK_OK, ACK_REFUSED, ACK_BAD_PAYLOAD, ACK_NOT_OWNER = 0, 1, 2, 3

# firmware constants (safety.h, controller.h, flamy_config.h, imu_mpu6050.h)
UPRIGHT_DEG = 5.0
ARM_UPRIGHT_MS = 500
REARM_UPRIGHT_MS = 1000
PHONE_PRIORITY_MS = 1000
LOW_BATT_HOLD_MS = 2000
LOW_BATT_HYST_MV = 300.0
VBAT_PRESENT_MV = 3000.0
LOW_BATT_SPEED_SCALE = 0.5
TURN_RAMP_PER_S = 4.0
MAX_TTL_MS = 1000
SPEED_LOOP_DECIMATION = 4
STEPPER_TRACK_ACCEL_STEPS_S2 = 120000.0
STEPPER_MIN_SPEED_STEPS_S = 2.0
STEPPER_MAX_SPEED_STEPS_S = 40000.0
CAL_SAMPLES = 400
CAL_MAX_RATE_DPS = 3.0
CAL_MAX_RESTARTS = 5

DEFAULT_MJCF = os.path.join(_PKG, "mjcf", "scene.xml")

# Recommended balance defaults (MuJoCo LQR seed + CEM with domain randomisation, robots/flamy/training/results/
# tuned_params.json). Applied on top of protocol.py defaults so Studio works out of the box; pass
# params={"_protocol_defaults": True} to run the pure protocol.py table instead.
RECOMMENDED = {"kp_pitch": 1.40657, "kd_pitch": 0.05578, "kp_speed": 0.01834, "ki_speed": 0.00139, "comp_alpha": 0.99382, "kp_yaw": 0.18911, "max_speed_mm_s": 900}

# simulated-hardware parameters (not part of the FWP1 table); override through `params`
SIM_DEFAULTS = dict(
    motor_tau_s=0.002,         # stepper rotor following the step generator (electrical + compliance)
    stall_torque_nm=0.40,      # NEMA17 pull-out torque at low speed
    torque_zero_speed_rad_s=70.0,  # torque-speed line, floored at 30 %
    latency_s=0.0,             # extra sensor->step latency on top of the 5 ms loop (I2C, queueing)
    accel_noise=0.05,          # m/s^2 rms (MPU-6050 + stepper vibration)
    gyro_noise_dps=0.08,       # deg/s rms
    gyro_bias_dps=0.0,         # residual bias after calibration
    friction=1.0,              # tire-floor sliding friction
    com_dz_m=0.0,              # CoM height error vs CAD
    com_dx_m=0.0,              # CoM fore-aft error vs CAD (shows up as needed pitch trim)
    vbat_start_mv=12300.0,
)


def clampf(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def approach(x, target, max_step):
    if x < target:
        return x + max_step if target - x > max_step else target
    if x > target:
        return x - max_step if x - target > max_step else target
    return x


# =============================================================================== firmware ports
class ComplementaryFilter:
    """imu_math::ComplementaryFilter (accel in g, gyro in deg/s)."""

    def __init__(self):
        self.pitch = 0.0
        self.rate = 0.0
        self.initialised = False

    @staticmethod
    def accel_trust(ax, ay, az, dev_max_g=0.5):
        n = math.sqrt(ax * ax + ay * ay + az * az)
        return clampf(1.0 - abs(n - 1.0) / dev_max_g, 0.0, 1.0)

    @staticmethod
    def accel_pitch_deg(ax, az):
        return math.degrees(math.atan2(-ax, az))

    def reset(self, a, gy):
        self.pitch = self.accel_pitch_deg(a[0], a[2])
        self.rate = gy
        self.initialised = True

    def update(self, a, gy, alpha, dt):
        if not self.initialised:
            self.reset(a, gy)
            return self.pitch
        self.rate = gy
        gyro_pitch = self.pitch + self.rate * dt
        acc_pitch = self.accel_pitch_deg(a[0], a[2])
        k = (1.0 - alpha) * self.accel_trust(*a)
        self.pitch = (1.0 - k) * gyro_pitch + k * acc_pitch
        return self.pitch

    def invalidate(self):
        self.initialised = False


class BalanceController:
    """control::BalanceController."""

    def __init__(self):
        self.reset(0.0)

    def reset(self, v_wheel_mm_s=0.0):
        self.v_wheel = v_wheel_mm_s
        self.speed_i = 0.0
        self.pitch_i = 0.0
        self.target_pitch = 0.0
        self.speed_dt_acc = 0.0
        self.tick = 0
        self.a_cmd = 0.0

    def step(self, g: dict, pitch, pitch_rate, yaw_rate_dps, v_meas, cmd_v, cmd_w_mrad, dt):
        if not dt > 0:
            dt = 0.005
        max_tilt = abs(g["max_tilt_deg"])
        vmax = abs(g["max_speed_mm_s"])
        self.speed_dt_acc += dt
        if self.tick == 0:
            sdt = self.speed_dt_acc
            self.speed_dt_acc = 0.0
            err = cmd_v - v_meas
            self.speed_i += err * sdt
            if g["ki_speed"] > 0:
                lim = max_tilt / g["ki_speed"]
                self.speed_i = clampf(self.speed_i, -lim, lim)
            else:
                self.speed_i = 0.0
            tp = g["kp_speed"] * err + g["ki_speed"] * self.speed_i
            self.target_pitch = clampf(tp, -max_tilt, max_tilt) + g["pitch_trim_deg"]
        self.tick = (self.tick + 1) % SPEED_LOOP_DECIMATION
        e = pitch - self.target_pitch
        if g["ki_pitch"] > 0:
            self.pitch_i += e * dt
            lim = 10.0 / g["ki_pitch"]
            self.pitch_i = clampf(self.pitch_i, -lim, lim)
        else:
            self.pitch_i = 0.0
        self.a_cmd = g["kp_pitch"] * e + g["ki_pitch"] * self.pitch_i + g["kd_pitch"] * pitch_rate
        self.v_wheel = clampf(self.v_wheel + self.a_cmd * 1000.0 * dt, -vmax, vmax)
        dv = yaw_differential(g, cmd_w_mrad, yaw_rate_dps)
        return (clampf(self.v_wheel - dv, -vmax, vmax), clampf(self.v_wheel + dv, -vmax, vmax))


def yaw_differential(g, cmd_w_mrad, yaw_rate_dps):
    w_cmd = cmd_w_mrad * 0.001
    w_meas = math.radians(yaw_rate_dps)
    return (g["k_yaw"] * w_cmd + g["kp_yaw"] * (w_cmd - w_meas)) * g["track_mm"] * 0.5


class Supervisor:
    """safety::Supervisor (time in integer ms)."""

    def __init__(self, cfg_fn):
        self.cfg = cfg_fn          # callable -> dict of current params
        self.begin(0)

    def begin(self, now):
        self.state = S_BOOT
        self.faults = 0
        self.owner = 0
        self.mode = M_BALANCE
        self.armed = False
        self.reset_req = False
        self.last_rx = [0] * 6
        self.seen = [False] * 6
        self.target_v = self.target_w = 0.0
        self.drive_expiry = 0
        self.drive_active = False
        self.cmd_v = self.cmd_w = 0.0
        self.upright_timing = False
        self.upright_since = 0
        self.low_timing = self.high_timing = False
        self.low_since = self.high_since = 0
        self.event = ""
        self.enter(S_IDLE)
        self.event = "boot complete"

    def enter(self, st):
        if st == self.state:
            return
        self.state = st
        self.upright_timing = False
        if st == S_BALANCING:
            self.reset_req = True
        if st not in (S_BALANCING, S_WHEELS_TEST):
            self.cmd_v = self.cmd_w = 0.0
            self.target_v = self.target_w = 0.0
            self.drive_active = False

    def disarm_to(self, st):
        self.armed = False
        self.enter(st)

    def motors_enabled(self):
        return self.state in (S_BALANCING, S_WHEELS_TEST)

    def take_reset_request(self):
        r, self.reset_req = self.reset_req, False
        return r

    def seen_recently(self, now, src, window):
        if src > 5 or not self.seen[src]:
            return False
        return now - self.last_rx[src] < window

    def claim_allowed(self, now, src, force):
        if force or src == P.SRC_PHONE:
            return True
        return not self.seen_recently(now, P.SRC_PHONE, PHONE_PRIORITY_MS)

    def apply_mode_state(self):
        if self.state in (S_ESTOP, S_CALIBRATING):
            return
        if not self.armed:
            self.enter(S_IDLE)
            return
        if self.mode == M_BALANCE:
            if self.state not in (S_BALANCING, S_FALLEN):
                self.enter(S_ARMED_WAIT)
        elif self.mode == M_WHEELS_TEST:
            self.enter(S_WHEELS_TEST)
        else:
            self.disarm_to(S_IDLE)

    def do_arm(self, now, src, on):
        if not on:
            if self.owner not in (0, src):
                return True, ACK_NOT_OWNER
            if self.state == S_ESTOP:
                self.armed = False
                return True, ACK_OK
            if self.state == S_CALIBRATING:
                return True, ACK_OK
            self.disarm_to(S_IDLE)
            self.event = "disarmed"
            return True, ACK_OK
        if self.owner != src:
            if self.owner != 0 and not self.claim_allowed(now, src, False):
                self.event = "arm refused: phone has priority"
                return True, ACK_NOT_OWNER
            self.owner = src
        if self.faults & (F_IMU | F_MOTOR):
            self.event = "arm refused: IMU/motor fault"
            return True, ACK_REFUSED
        if self.faults & F_LOW_BATT:
            self.event = "arm refused: low battery"
            return True, ACK_REFUSED
        if self.state == S_CALIBRATING:
            self.event = "arm refused: calibrating"
            return True, ACK_REFUSED
        self.faults &= ~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT) & 0xFF
        if self.mode not in (M_BALANCE, M_WHEELS_TEST):
            self.mode = M_BALANCE
        self.armed = True
        if self.state == S_ESTOP:
            self.state = S_IDLE
        self.apply_mode_state()
        self.event = "armed"
        return True, ACK_OK

    def do_mode(self, now, src, m):
        if m > M_CALIBRATE:
            return True, ACK_BAD_PAYLOAD
        if self.owner not in (0, src):
            return True, ACK_NOT_OWNER
        if m == M_CALIBRATE:
            if self.state in (S_BALANCING, S_ESTOP):
                self.event = "calibrate refused: disarm first"
                return True, ACK_REFUSED
            self.mode = m
            self.armed = False
            self.enter(S_CALIBRATING)
            self.event = "calibrating IMU: keep the robot still"
            return True, ACK_OK
        if self.state == S_CALIBRATING:
            return True, ACK_REFUSED
        if m == M_WHEELS_TEST and self.state in (S_BALANCING, S_FALLEN):
            self.event = "wheels test refused while balancing: disarm first"
            return True, ACK_REFUSED
        self.mode = m
        if m == M_IDLE:
            self.armed = False
        self.apply_mode_state()
        return True, ACK_OK

    def on_frame(self, now, src, typ, payload: bytes) -> Tuple[bool, int]:
        if typ == P.ESTOP:
            self.armed = False
            self.enter(S_ESTOP)
            self.event = "ESTOP"
            if src <= 5:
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
        if typ == P.DRIVE3:  # firmware parity (safety.cpp): vx -> v, w -> w; Flamy can't strafe, vy ignored
            if n != 8:
                return True, ACK_BAD_PAYLOAD
            vx, _vy, w3, ttl3 = struct.unpack("<hhhH", payload)
            typ, payload, n = P.DRIVE, struct.pack("<hhH", vx, w3, ttl3), 6
        if typ == P.DRIVE:
            if n != 6:
                return True, ACK_BAD_PAYLOAD
            v, w, ttl = struct.unpack("<hhH", payload)
            if self.owner == 0 or src != self.owner:
                return True, ACK_NOT_OWNER
            if self.state == S_ESTOP:
                return False, ACK_REFUSED
            c = self.cfg()
            vmax, wmax = c["max_speed_mm_s"], c["max_turn_mrad_s"]
            self.target_v = clampf(float(v), -vmax, vmax)
            self.target_w = clampf(float(w), -wmax, wmax)
            ttl = min(ttl, MAX_TTL_MS)
            self.drive_expiry = now + ttl
            self.drive_active = ttl > 0
            return False, ACK_OK
        if typ in (P.ARM, P.MODE, P.CLAIM):
            if n != 1:
                return True, ACK_BAD_PAYLOAD
            b = payload[0]
            if typ == P.ARM:
                return self.do_arm(now, src, b)
            if typ == P.MODE:
                return self.do_mode(now, src, b)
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

    def calibration_done(self, ok):
        if self.state != S_CALIBRATING:
            return
        self.mode = M_BALANCE
        self.state = S_IDLE
        self.armed = False
        if ok:
            self.faults &= ~F_IMU & 0xFF
            self.event = "IMU calibration done"
        else:
            self.event = "IMU calibration failed: robot moved"

    def tick(self, now, dt, pitch, vbat_mv, imu_ok=True):
        if self.state == S_BOOT:
            return
        c = self.cfg()
        dt = dt if 0 < dt < 0.1 else 0.005
        if vbat_mv >= VBAT_PRESENT_MV:
            if vbat_mv < c["vbat_low_mv"]:
                self.high_timing = False
                if not self.low_timing:
                    self.low_timing, self.low_since = True, now
                if not (self.faults & F_LOW_BATT) and now - self.low_since >= LOW_BATT_HOLD_MS:
                    self.faults |= F_LOW_BATT
                    self.event = "low battery"
            elif vbat_mv > c["vbat_low_mv"] + LOW_BATT_HYST_MV:
                self.low_timing = False
                if not self.high_timing:
                    self.high_timing, self.high_since = True, now
                if (self.faults & F_LOW_BATT) and now - self.high_since >= LOW_BATT_HOLD_MS:
                    self.faults &= ~F_LOW_BATT & 0xFF
        else:
            self.low_timing = self.high_timing = False
        if self.owner != 0 and self.seen[self.owner] and now - self.last_rx[self.owner] > c["cmd_timeout_ms"]:
            if not (self.faults & F_CMD_TIMEOUT):
                self.event = "command timeout: setpoint 0"
            self.faults |= F_CMD_TIMEOUT
        upright = imu_ok and abs(pitch - c["pitch_trim_deg"]) < UPRIGHT_DEG
        if self.state == S_ARMED_WAIT:
            if upright:
                if not self.upright_timing:
                    self.upright_timing, self.upright_since = True, now
                if now - self.upright_since >= ARM_UPRIGHT_MS:
                    self.enter(S_BALANCING)
                    self.event = "balancing"
            else:
                self.upright_timing = False
        elif self.state == S_BALANCING:
            if abs(pitch) > c["fall_angle_deg"]:
                self.faults |= F_TILT
                self.enter(S_FALLEN)
                self.event = "fallen: motors off"
        elif self.state == S_FALLEN:
            if self.armed and upright:
                if not self.upright_timing:
                    self.upright_timing, self.upright_since = True, now
                if now - self.upright_since >= REARM_UPRIGHT_MS:
                    self.faults &= ~F_TILT & 0xFF
                    self.enter(S_BALANCING)
                    self.event = "recovered: balancing"
            else:
                self.upright_timing = False
        tv = tw = 0.0
        active = self.motors_enabled()
        if active and self.drive_active and now - self.drive_expiry < 0 and not (self.faults & F_CMD_TIMEOUT):
            tv, tw = self.target_v, self.target_w
        else:
            self.drive_active = False
        if self.faults & F_LOW_BATT:
            tv *= LOW_BATT_SPEED_SCALE
        if active:
            self.cmd_v = approach(self.cmd_v, tv, c["max_accel_mm_s2"] * dt)
            self.cmd_w = approach(self.cmd_w, tw, c["max_turn_mrad_s"] * TURN_RAMP_PER_S * dt)
        else:
            self.cmd_v = self.cmd_w = 0.0


class GyroCalibrator:
    def start(self):
        self.n = 0
        self.restarts = 0
        self.sum = np.zeros(3)
        self.ref = np.zeros(3)
        self.failed = False

    def add(self, g) -> bool:
        if self.n == 0:
            self.ref = np.array(g, float)
        elif np.max(np.abs(np.asarray(g) - self.ref)) > CAL_MAX_RATE_DPS:
            self.restarts += 1
            self.n = 0
            self.sum[:] = 0
            if self.restarts > CAL_MAX_RESTARTS:
                self.failed = True
                return True
            return False
        self.sum += g
        self.n += 1
        return self.n >= CAL_SAMPLES

    def result(self):
        return self.sum / max(1, self.n)


# =============================================================================== the twin
class FlamySim:
    robot_id = "flamy"  # protocol/SIM_INTERFACE.md

    def __init__(self, mjcf_path: Optional[str] = None, params: Optional[dict] = None, seed: int = 0,
                 realtime_render: bool = False):
        self.mjcf_path = mjcf_path or DEFAULT_MJCF
        self.m = mujoco.MjModel.from_xml_path(self.mjcf_path)
        self.d = mujoco.MjData(self.m)
        self.rng = np.random.default_rng(seed)
        self.params: Dict[int, float] = {pid: float(v[1]) for pid, v in P.PARAMS.items()}
        self.sim_cfg = dict(SIM_DEFAULTS)
        params = dict(params or {})
        if not params.pop("_protocol_defaults", False):
            for k, v in RECOMMENDED.items():
                self.set_param(k, v)
        for k, v in params.items():
            self.set_param(k, v)
        m = self.m
        self._bid = m.body("base_link").id
        self._lw, self._rw = m.joint("left_wheel_joint"), m.joint("right_wheel_joint")
        self._la, self._ra = m.actuator("left_motor").id, m.actuator("right_motor").id
        self._kv = float(m.actuator_gainprm[self._la, 0])
        self._sa, self._sg = m.sensor("imu_accel"), m.sensor("imu_gyro")
        self._tire_geoms = [m.geom("left_tire").id, m.geom("right_tire").id]
        self._key = 0 if m.nkey > 0 else None
        self._m0 = float(m.body_mass[self._bid])
        self._ipos0 = m.body_ipos[self._bid].copy()
        self._I0 = self._full_inertia(m.body_inertia[self._bid], m.body_iquat[self._bid])
        names = [m.site(i).name for i in range(m.nsite)]
        self._phone_pos = m.site_pos[m.site("phone").id].copy() if "phone" in names else np.array([0.004, 0, 0.26])
        self.phone_mass_g = NOMINAL_PHONE_G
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
        """Set an FWP1 param (id or name, clamped like ParamTable::set) or a SIM_DEFAULTS key."""
        if isinstance(key, str) and key in self.sim_cfg:
            self.sim_cfg[key] = float(value)
            return float(value)
        pid = key if isinstance(key, int) else P.PARAM_IDS.get(key)
        if pid not in P.PARAMS:
            raise KeyError(key)
        _, _, lo, hi = P.PARAMS[pid]
        v = float(value)
        if not math.isfinite(v):
            v = self.params[pid]
        self.params[pid] = min(max(v, lo), hi)
        return self.params[pid]

    def p(self, name: str) -> float:
        return self.params[P.PARAM_IDS[name]]

    def _cfg(self) -> dict:
        return {name: self.params[pid] for name, pid in P.PARAM_IDS.items()}

    @staticmethod
    def _full_inertia(diag, quat):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, np.asarray(quat, float))
        R = R.reshape(3, 3)
        return R @ np.diag(diag) @ R.T

    def _apply_inertial(self):
        dm = (self.phone_mass_g - NOMINAL_PHONE_G) / 1000.0
        c0 = self._ipos0 + np.array([self.sim_cfg["com_dx_m"], 0.0, self.sim_cfg["com_dz_m"]])
        M = self._m0 + dm
        c = (self._m0 * c0 + dm * self._phone_pos) / M
        I = np.zeros((3, 3))
        for mass, pos, Ic in ((self._m0, c0, self._I0), (dm, self._phone_pos, np.zeros((3, 3)))):
            r = pos - c
            I += Ic + mass * (np.dot(r, r) * np.eye(3) - np.outer(r, r))
        w, V = np.linalg.eigh(I)
        if np.linalg.det(V) < 0:
            V[:, 0] *= -1
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, V.reshape(-1))
        m = self.m
        m.body_mass[self._bid] = M
        m.body_ipos[self._bid] = c
        m.body_inertia[self._bid] = np.maximum(w, 1e-7)
        m.body_iquat[self._bid] = q
        mujoco.mj_setConst(self.m, self.d)

    def set_phone_mass(self, grams: float) -> None:
        self.phone_mass_g = float(min(max(grams, 0.0), 400.0))
        self._apply_inertial()

    # ------------------------------------------------------------------ reset
    def reset(self, randomize: bool = False) -> None:
        m, d = self.m, self.d
        if randomize:
            r = self.rng
            self.sim_cfg.update(
                motor_tau_s=float(r.uniform(0.001, 0.006)),
                latency_s=float(r.uniform(0.0, 0.006)),
                accel_noise=float(SIM_DEFAULTS["accel_noise"] * r.uniform(0.5, 2.0)),
                gyro_noise_dps=float(SIM_DEFAULTS["gyro_noise_dps"] * r.uniform(0.5, 2.0)),
                gyro_bias_dps=float(r.uniform(-0.3, 0.3)),
                friction=float(r.uniform(0.5, 1.2)),
                com_dz_m=float(r.uniform(-0.015, 0.015)),
                com_dx_m=float(r.uniform(-0.003, 0.003)),
                stall_torque_nm=float(r.uniform(0.3, 0.45)),
            )
            self.phone_mass_g = NOMINAL_PHONE_G + float(r.uniform(-40, 40))
        self._apply_inertial()
        for g in self._tire_geoms:
            m.geom_friction[g, 0] = self.sim_cfg["friction"]
        if self._key is not None:
            mujoco.mj_resetDataKeyframe(m, d, self._key)
        else:
            mujoco.mj_resetData(m, d)
            d.qpos[2] = 0.045
        if randomize:
            th = math.radians(float(self.rng.uniform(-2, 2)))
            d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        mujoco.mj_forward(m, d)
        self._held = True                   # a "hand" holds the robot still until it balances
        self._hold_pose = d.qpos[:7].copy()
        self.time = 0.0
        self._tick = 0
        # firmware objects
        self.sup = Supervisor(self._cfg)
        self.ctrl = BalanceController()
        self.filt = ComplementaryFilter()
        self.cal = GyroCalibrator()
        self._cal_running = False
        self._gyro_bias = np.zeros(3)       # stored bias (sim: true bias assumed calibrated)
        self.pitch = self.pitch_rate = self.yaw_rate = 0.0
        self.a_cmd = 0.0
        self.v_left = self.v_right = 0.0    # measured (step generator) wheel speeds, mm/s
        self.x = self.y = self.heading = 0.0
        self.vbat = self.sim_cfg["vbat_start_mv"]
        self.led = (0, 0, 0, 0)
        # step generator + motor state
        self._gen = np.zeros(2)             # generator speed mm/s (what getCurrentSpeedInMilliHz reports)
        self._gen_target = np.zeros(2)
        self._ctrl = np.zeros(2)            # rotor speed command after the following lag, rad/s
        self._lat: deque = deque()
        self._push_until = -1.0
        self._push_f = 0.0
        self._motor_on = False
        d.ctrl[:] = 0
        self._set_motor(False)

    # ------------------------------------------------------------------ helpers
    def _set_motor(self, on: bool):
        kv = self._kv if on else 0.0
        for a in (self._la, self._ra):
            self.m.actuator_gainprm[a, 0] = kv
            self.m.actuator_biasprm[a, 2] = -kv
        if not on:                          # forceStop(): generator speed to zero at once
            self._gen[:] = 0
            self._gen_target[:] = 0
            self._ctrl[:] = 0
            self._lat.clear()
        self._motor_on = on

    def _read_imu_true(self):
        if self._held:   # held still by hand: static IMU (specific force = -gravity in body frame)
            R = self.d.xmat[self._bid].reshape(3, 3)
            return R.T @ np.array([0.0, 0.0, G]), np.zeros(3)
        a = self.d.sensordata[self._sa.adr[0]:self._sa.adr[0] + 3].copy()
        g = self.d.sensordata[self._sg.adr[0]:self._sg.adr[0] + 3].copy()
        return a, g

    def true_pitch_deg(self) -> float:
        w, x, y, z = self.d.qpos[3:7]
        return math.degrees(math.atan2(2 * (x * z + w * y), 1 - 2 * (x * x + y * y)))

    @property
    def fsm(self) -> int:
        return self.sup.state

    @property
    def owner(self) -> int:
        return self.sup.owner

    @property
    def faults(self) -> int:
        return self.sup.faults

    @property
    def v_wheel(self) -> float:
        return self.ctrl.v_wheel

    @property
    def target_pitch(self) -> float:
        return self.ctrl.target_pitch

    def _now_ms(self) -> int:
        return int(round(self.time * 1000.0))

    # ------------------------------------------------------------------ protocol (comms.cpp dispatch)
    def handle(self, msg_type: int, payload: bytes, src: int, seq: int = 0) -> List[Tuple[int, bytes]]:
        out: List[Tuple[int, bytes]] = []
        payload = bytes(payload)
        ack = lambda st: out.append((P.ACK, P.ack(msg_type, seq, st)))
        send_ack, status = self.sup.on_frame(self._now_ms(), src, msg_type, payload)
        if send_ack:
            ack(status)
        n = len(payload)
        balancing = self.sup.state == S_BALANCING
        if msg_type == P.HELLO:
            if n != 17:
                ack(ACK_BAD_PAYLOAD)
            else:
                caps = 0x01 | 0x02 | 0x08 | 0x10
                out.append((P.INFO, P.info(255, 0, caps, FW_VERSION, "Flamy-SIM")))
                out += [(P.PARAM, P.param(pid, v)) for pid, v in sorted(self.params.items())]
        elif msg_type == P.PARAM_SET:
            if n != 5 or payload[0] not in P.PARAMS:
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
            if balancing:
                ack(ACK_REFUSED)
                out.append((P.LOG, P.log(2, "PARAM_SAVE refused while balancing: disarm first")))
            else:
                self.saved_params = dict(self.params)
                ack(ACK_OK)
        elif msg_type == P.WIFI_SET:
            ok = n >= 2 and 1 + payload[0] < n and 2 + payload[0] + payload[1 + payload[0]] == n
            ack(ACK_BAD_PAYLOAD if not ok else (ACK_REFUSED if balancing else ACK_OK))
        elif msg_type == P.EMOTE_LED:
            if n != 4:
                ack(ACK_BAD_PAYLOAD)
            else:
                self.led = tuple(payload)
        return out

    # ------------------------------------------------------------------ physics + firmware loop
    def push(self, force_n: float, duration_s: float = 0.2) -> None:
        self._push_f = float(force_n)
        self._push_until = self.time + float(duration_s)

    def step(self, dt: float) -> None:
        """Advance by dt seconds (physics at the model timestep, firmware loop at 200 Hz)."""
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
        while self._lat and self._lat[0][0] <= self.time + 1e-9:
            self._gen_target = self._lat.popleft()[1]
        if self._motor_on:
            # step generator: setSpeedInMilliHz + ramp at STEPPER_TRACK_ACCEL, stop below min speed
            spr, dia = self.p("steps_per_rev"), self.p("wheel_diameter_mm")
            mm_per_step = math.pi * dia / spr
            acc = STEPPER_TRACK_ACCEL_STEPS_S2 * mm_per_step * h
            vmax_gen = STEPPER_MAX_SPEED_STEPS_S * mm_per_step
            for i in range(2):
                tgt = clampf(self._gen_target[i], -vmax_gen, vmax_gen)
                if abs(tgt) < STEPPER_MIN_SPEED_STEPS_S * mm_per_step:
                    tgt = 0.0
                self._gen[i] = approach(self._gen[i], tgt, acc)
            r_mm = dia / 2.0
            a = min(1.0, h / max(self.sim_cfg["motor_tau_s"], 1e-4))
            self._ctrl += (self._gen / r_mm - self._ctrl) * a
        d.ctrl[self._la], d.ctrl[self._ra] = self._ctrl
        T0, wz = self.sim_cfg["stall_torque_nm"], self.sim_cfg["torque_zero_speed_rad_s"]
        for act, jnt in ((self._la, self._lw), (self._ra, self._rw)):
            om = abs(float(d.qvel[jnt.dofadr[0]]))
            T = T0 * max(0.3, 1.0 - om / wz)
            m.actuator_forcerange[act] = (-T, T)
        d.xfrc_applied[self._bid] = 0
        if self.time < self._push_until:     # horizontal shove at the body CoM (xfrc acts at xipos)
            R = d.xmat[self._bid].reshape(3, 3)
            fwd = np.array([R[0, 0], R[1, 0], 0.0])
            fwd /= np.linalg.norm(fwd) + 1e-9
            d.xfrc_applied[self._bid, :3] = self._push_f * fwd
        if self._held:
            d.qpos[:7] = self._hold_pose
            d.qvel[:6] = 0
        mujoco.mj_step(m, d)
        self.time += h

    def _control(self, dt):
        """One pass of control_task() (src/control.cpp)."""
        now = self._now_ms()
        cfg = self._cfg()
        # 1. IMU + filter (accel in g, gyro deg/s, bias removed)
        acc, gyr = self._read_imu_true()
        acc = acc + self.rng.normal(0, self.sim_cfg["accel_noise"], 3)
        raw_dps = np.degrees(gyr) + self.rng.normal(0, self.sim_cfg["gyro_noise_dps"], 3) + self.sim_cfg["gyro_bias_dps"]
        body_g = raw_dps - self._gyro_bias
        a_g = acc / G
        self.filt.update(a_g, float(body_g[1]), cfg["comp_alpha"], dt)
        self.pitch = self.filt.pitch
        self.pitch_rate = float(body_g[1])
        self.yaw_rate = float(body_g[2])
        # battery (slow discharge model)
        self.vbat = max(9000.0, self.vbat - (0.35 if self._motor_on else 0.03) * dt)
        # 2. supervisor
        self.sup.tick(now, dt, self.pitch, self.vbat)
        state = self.sup.state
        cmd_v, cmd_w = self.sup.cmd_v, self.sup.cmd_w
        reset_req = self.sup.take_reset_request()
        # 3. gyro calibration
        if state == S_CALIBRATING:
            if not self._cal_running:
                self.cal.start()
                self._cal_running = True
            if self.cal.add(raw_dps):
                ok = not self.cal.failed
                if ok:
                    self._gyro_bias = self.cal.result()
                    self.filt.invalidate()
                self._cal_running = False
                self.sup.calibration_done(ok)
        else:
            self._cal_running = False
        # 4. drive
        vl_meas, vr_meas = float(self._gen[0]), float(self._gen[1])
        if state == S_BALANCING:
            if reset_req:
                self.ctrl.reset(0.0)
            self._held = False
            vl, vr = self.ctrl.step(cfg, self.pitch, self.pitch_rate, self.yaw_rate, 0.5 * (vl_meas + vr_meas),
                                    cmd_v, cmd_w, dt)
            self.a_cmd = self.ctrl.a_cmd
            self._enable_and_set(vl, vr)
        elif state == S_WHEELS_TEST:
            dv = cmd_w * 0.001 * cfg["track_mm"] * 0.5
            self._enable_and_set(cmd_v - dv, cmd_v + dv)
            self.ctrl.reset(0.0)
            self.a_cmd = 0.0
        else:
            if self._motor_on:
                self._set_motor(False)
            self.ctrl.reset(0.0)
            self.a_cmd = 0.0
        # 5. odometry: wheel travel for distance, gyro for heading
        ds = 0.5 * (vl_meas + vr_meas) * dt
        self.heading += self.yaw_rate * dt
        if self.heading > 180.0:
            self.heading -= 360.0
        if self.heading < -180.0:
            self.heading += 360.0
        hd = math.radians(self.heading)
        self.x += ds * math.cos(hd)
        self.y += ds * math.sin(hd)
        self.v_left, self.v_right = vl_meas, vr_meas

    def _enable_and_set(self, vl, vr):
        if not self._motor_on:
            self._set_motor(True)
        u = np.array([vl, vr], float)
        lat = self.sim_cfg["latency_s"]
        if lat > 0:
            self._lat.append((self.time + lat, u))
        else:
            self._gen_target = u

    # ------------------------------------------------------------------ telemetry
    def state(self) -> "protocol.State":
        return P.State(
            t_ms=self._now_ms() & 0xFFFFFFFF, pitch_deg=self.pitch, pitch_rate_dps=self.pitch_rate,
            yaw_rate_dps=self.yaw_rate, v_left=self.v_left, v_right=self.v_right, x_mm=self.x, y_mm=self.y,
            heading_deg=self.heading, vbat_mv=int(self.vbat), state=self.sup.state, faults=self.sup.faults,
            owner=self.sup.owner, cmd_v=self.sup.cmd_v, cmd_w=self.sup.cmd_w, loop_us=int(1e6 / CONTROL_HZ))

    def joints(self) -> List[float]:
        """No articulated joints to report (SIM_INTERFACE.md): Flamy sends no JOINTS."""
        return []

    def set_terrain(self, name: str) -> None:
        """Flamy runs on the flat floor only (SIM_INTERFACE.md: no-op if unsupported)."""

    # convenience for training / eval
    def ground_truth(self) -> dict:
        d = self.d
        R = d.xmat[self._bid].reshape(3, 3)
        fwd = np.array([R[0, 0], R[1, 0]])
        fwd /= np.linalg.norm(fwd) + 1e-9
        return dict(pitch_deg=self.true_pitch_deg(), x=float(d.qpos[0]), y=float(d.qpos[1]),
                    v_fwd=float(d.qvel[:2] @ fwd), yaw_rate=float(d.qvel[5]), z=float(d.qpos[2]))

    def start_balancing(self, src: int = P.SRC_STUDIO, settle_s: float = 0.6) -> None:
        """Helper: HELLO + MODE(BALANCE) + ARM from `src`, then wait out ARMED_WAIT (0.5 s upright)."""
        self.handle(P.HELLO, P.hello(src, "trainer"), src)
        self.handle(P.MODE, P.mode(M_BALANCE), src)
        self.handle(P.ARM, P.arm(True), src)
        t_end = self.time + settle_s
        while self.time < t_end and self.sup.state != S_BALANCING:
            self.handle(P.HEARTBEAT, P.heartbeat(self._now_ms()), src)
            self.step(0.01)
