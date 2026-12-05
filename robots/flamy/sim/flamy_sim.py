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

def _load_sibling(name):
    """robots/flamy/sim/<name>.py, imported by path (the sim itself is imported by path, not as a package)."""
    import importlib.util
    key = f"perceptx_robot_flamy_{name}"
    if key in sys.modules:
        return sys.modules[key]
    spec = importlib.util.spec_from_file_location(key, os.path.join(_HERE, f"{name}.py"))
    mod = importlib.util.module_from_spec(spec)
    sys.modules[key] = mod
    spec.loader.exec_module(mod)
    return mod


SR = _load_sibling("skill_runtime")
SK_NONE, SK_BALANCE, SK_GET_UP, SK_REST_DOWN, SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN, SK_DRIVE_STRAIGHT, SK_CATCH = range(9)
SKILLS_DIR = os.path.join(_PKG, "skills")

P = protocol
G = 9.80665
CONTROL_HZ = 200
FW_VERSION = "sim-0.3.0"
NOMINAL_PHONE_G = 174.0

S_BOOT, S_IDLE, S_ARMED_WAIT, S_BALANCING, S_FALLEN, S_ESTOP, S_WHEELS_TEST, S_CALIBRATING = range(8)
S_GETTING_UP, S_RESTING, S_LOWERING = 9, 10, 11
STAND_STOW, STAND_DEPLOY, STAND_AUTO = 0, 1, 2
STAND_REAR, STAND_FRONT, STAND_BOTH = 0, 1, 2      # STAND `which`
M_IDLE, M_BALANCE, M_WHEELS_TEST, M_CALIBRATE = range(4)
F_IMU, F_LOW_BATT, F_CMD_TIMEOUT, F_TILT, F_MOTOR, F_BROWNOUT = 0x01, 0x02, 0x04, 0x08, 0x10, 0x20
ACK_OK, ACK_REFUSED, ACK_BAD_PAYLOAD, ACK_NOT_OWNER, ACK_UNKNOWN_SKILL = 0, 1, 2, 3, 4

# firmware constants (safety.h, controller.h, flamy_config.h, imu_mpu6050.h)
UPRIGHT_DEG = 5.0
PARK_WINDOW_DEG = 2.5
ARM_UPRIGHT_MS = 500
ARM_SELF_START_DEG = 45.0  # ARMED_WAIT -> BALANCING within this of the trim (lib/safety)
REARM_UPRIGHT_MS = 1000
PHONE_PRIORITY_MS = 1000
LOW_BATT_HOLD_MS = 2000
LOW_BATT_HYST_MV = 300.0
VBAT_PRESENT_MV = 3000.0
LOW_BATT_SPEED_SCALE = 0.5
TURN_RAMP_PER_S = 4.0
MAX_TTL_MS = 1000
SPEED_LOOP_DECIMATION = 4
YAW_TI_S = 0.1             # controller.h: integral time of the turn-rate loop
YAW_I_MAX_RAD_S = 3.0      # controller.h: the integral term is limited to this much turn rate
DIRECT_MAX_LEAN_DEG = 12.0  # controller.h, direct law: authority of the speed regulation over the target lean
DIRECT_RATE_TAU_S = 0.025   # low-pass of the gyro rate in the D term
DIRECT_V_EST_TAU_S = 0.3    # low-pass of the duty -> speed estimate
DIRECT_CMD_ACC_TAU_S = 0.12 # low-pass of the commanded acceleration
DIRECT_YAW_I_LEAK_S = 1.0   # the turn integral drains at this rate with no turn command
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
    torque_floor=0.3,          # floor of that line as a share of stall
    latency_s=0.0,             # extra sensor->step latency on top of the 5 ms loop (I2C, queueing)
    accel_noise=0.05,          # m/s^2 rms (MPU-6050 + stepper vibration)
    gyro_noise_dps=0.08,       # deg/s rms
    gyro_bias_dps=0.0,         # residual bias after calibration
    friction=1.0,              # tire-floor sliding friction
    com_dz_m=0.0,              # CoM height error vs CAD
    com_dx_m=0.0,              # CoM fore-aft error vs CAD (shows up as needed pitch trim)
    vbat_start_mv=12300.0,
    servo_speed_dps=600.0,     # stand servo's own no-load speed (MG90S ~0.10 s/60 deg)
)


def clampf(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def wrap180(d):
    """imu_math::wrap180: angle difference in (-180, 180]."""
    while d > 180.0:
        d -= 360.0
    while d <= -180.0:
        d += 360.0
    return d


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
        self.trust = 0.0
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
        self.trust = self.accel_trust(*a)
        k = (1.0 - alpha) * self.trust
        self.pitch = wrap180(gyro_pitch + k * wrap180(acc_pitch - gyro_pitch))   # valid lying down (±180)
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
        self.yaw_i = 0.0
        self.duty_lp = 0.0        # direct law: low-passed duty (speed estimate / v_full)
        self.rate_lp = 0.0        # direct law: low-passed pitch rate for the D term
        self.cmd_prev = 0.0       # direct law: last drive command
        self.cmd_acc_lp = 0.0     # direct law: low-passed commanded acceleration [mm/s2]

    def step(self, g: dict, pitch, pitch_rate, yaw_rate_dps, v_meas, cmd_v, cmd_w_mrad, dt):
        if not dt > 0:
            dt = 0.005
        if g.get("bal_mode", 0.0) >= 0.5 and g.get("v_full_mm_s", 0.0) > 1.0:
            return self.step_direct(g, pitch, pitch_rate, yaw_rate_dps, cmd_v, cmd_w_mrad, dt)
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
        # 5. yaw: feedforward + PI on the gyro's turn rate (the integral is what makes wheels that are not
        #    speed-servoed, i.e. DC motors without encoders, and scrubbing tyres reach the commanded rate)
        err = cmd_w_mrad * 0.001 - math.radians(yaw_rate_dps)
        if g["kp_yaw"] > 0:
            lim = YAW_I_MAX_RAD_S * YAW_TI_S / g["kp_yaw"]
            yaw_i = clampf(self.yaw_i + err * dt, -lim, lim)
        else:
            yaw_i = 0.0
        dv = yaw_differential(g, cmd_w_mrad, yaw_rate_dps, yaw_i)
        # 6. balance comes first: the differential only gets the wheel speed the common speed leaves free, so a
        #    fast drive with a fast turn never clips one wheel (that would change the mean speed under the pitch
        #    loop).  While it is limited the integral holds.
        room = max(0.0, vmax - abs(self.v_wheel))
        if abs(dv) > room:
            dv = clampf(dv, -room, room)
            if yaw_i * err < 0 or abs(yaw_i) < abs(self.yaw_i):     # only let the integral unwind
                self.yaw_i = yaw_i
        else:
            self.yaw_i = yaw_i
        return (clampf(self.v_wheel - dv, -vmax, vmax), clampf(self.v_wheel + dv, -vmax, vmax))


    def step_direct(self, g: dict, pitch, pitch_rate, yaw_rate_dps, cmd_v, cmd_w_mrad, dt):
        """control::BalanceController::step_direct (param bal_mode = 1, DC motors without encoders): PID on the
        tilt -> duty; the speed regulation (speed estimated from the duty) sets the target lean and is the one path
        from the drive command to the wheels.  g["v_full_mm_s"] = wheel speed at 100 % duty."""
        vf = g["v_full_mm_s"]
        v_err = self.duty_lp * vf - cmd_v
        if g["ki_speed"] > 0:
            raw = g["kp_speed"] * v_err + g["ki_speed"] * self.speed_i
            if not ((raw >= DIRECT_MAX_LEAN_DEG and v_err > 0) or (raw <= -DIRECT_MAX_LEAN_DEG and v_err < 0)):
                self.speed_i += v_err * dt
            lim = DIRECT_MAX_LEAN_DEG / g["ki_speed"]
            self.speed_i = clampf(self.speed_i, -lim, lim)
        else:
            self.speed_i = 0.0
        # take-off and stop (0.9.6): the lean the commanded acceleration needs goes on the target at once
        k_acc = g.get("k_accel_lean", 0.0)
        acc_lean = 0.0
        if k_acc > 0 and dt > 0:
            self.cmd_acc_lp += ((cmd_v - self.cmd_prev) / dt - self.cmd_acc_lp) * clampf(dt / DIRECT_CMD_ACC_TAU_S, 0.0, 1.0)
            acc_lean = k_acc * self.cmd_acc_lp
        else:
            self.cmd_acc_lp = 0.0
        self.cmd_prev = cmd_v
        reg = clampf(g["kp_speed"] * v_err + g["ki_speed"] * self.speed_i - acc_lean, -DIRECT_MAX_LEAN_DEG, DIRECT_MAX_LEAN_DEG)
        self.target_pitch = g["pitch_trim_deg"] - reg
        e = pitch - self.target_pitch
        self.rate_lp += (pitch_rate - self.rate_lp) * clampf(dt / DIRECT_RATE_TAU_S, 0.0, 1.0)
        pd = g["bal_kp"] * e + g["bal_kd"] * self.rate_lp
        if g["bal_ki"] > 0:
            raw = pd + g["bal_ki"] * self.pitch_i
            if not ((raw >= 1.0 and e > 0) or (raw <= -1.0 and e < 0)):
                self.pitch_i += e * dt
            lim = 1.0 / g["bal_ki"]
            self.pitch_i = clampf(self.pitch_i, -lim, lim)
        else:
            self.pitch_i = 0.0
        duty = clampf(pd + g["bal_ki"] * self.pitch_i, -1.0, 1.0)
        self.duty_lp += (duty - self.duty_lp) * clampf(dt / DIRECT_V_EST_TAU_S, 0.0, 1.0)
        self.v_wheel = duty * vf
        self.a_cmd = 0.0
        err = cmd_w_mrad * 0.001 - math.radians(yaw_rate_dps)
        yaw_i = 0.0
        if g["kp_yaw"] > 0:
            lim = YAW_I_MAX_RAD_S * YAW_TI_S / g["kp_yaw"]
            yaw_i = clampf(self.yaw_i + err * dt, -lim, lim)
        if cmd_w_mrad == 0:
            yaw_i *= 1.0 - clampf(dt / DIRECT_YAW_I_LEAK_S, 0.0, 1.0)
        dv = yaw_differential(g, cmd_w_mrad, yaw_rate_dps, yaw_i)
        room = max(0.0, vf - abs(self.v_wheel))
        if abs(dv) > room:
            dv = clampf(dv, -room, room)
            if yaw_i * err < 0 or abs(yaw_i) < abs(self.yaw_i):
                self.yaw_i = yaw_i
        else:
            self.yaw_i = yaw_i
        return (clampf(self.v_wheel - dv, -vf, vf), clampf(self.v_wheel + dv, -vf, vf))


def yaw_differential(g, cmd_w_mrad, yaw_rate_dps, yaw_i=0.0):
    """control::yaw_differential. yaw_i = integral of (cmd_w - yaw rate) in rad (BalanceController keeps it)."""
    w_cmd = cmd_w_mrad * 0.001
    w_meas = math.radians(yaw_rate_dps)
    return (g["k_yaw"] * w_cmd + g["kp_yaw"] * ((w_cmd - w_meas) + yaw_i / YAW_TI_S)) * g["track_mm"] * 0.5


class Supervisor:
    """safety::Supervisor (time in integer ms). States 9-11 + skills: protocol/PROTOCOL.md "Kickstand, get-up
    and skills". skill_known(id) -> bool says which skills the runtime can run (ACK 4 otherwise).
    front_fn() -> bool = Config.front_stand (front kickstand fitted and enabled: STAND which=front accepted)."""

    def __init__(self, cfg_fn, skill_known=None, front_fn=None, park_fn=None):
        self.cfg = cfg_fn          # callable -> dict of current params
        self.skill_known = skill_known or (lambda sid: sid in (SK_BALANCE, SK_GET_UP, SK_REST_DOWN, SK_TURN_LEFT,
                                                                  SK_TURN_RIGHT, SK_SPIN, SK_DRIVE_STRAIGHT))
        self.front_fn = front_fn or (lambda: False)
        self.park_fn = park_fn or (lambda: 0.0)   # Config.park_pitch_deg: lean (< 0) parked on a tail, 0 = none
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
        self.pitch = 0.0
        self.skill_req = SK_NONE
        self.skill_arg = 0
        self.skill_epoch = 0
        self.getup_tries = 0
        self.stand_override = STAND_AUTO        # rear (STAND which 0)
        self.stand_rest_override = 0.0
        self.front_override = STAND_AUTO        # front (STAND which 1)
        self.front_rest_override = 0.0
        self.event = ""
        self.event_level = 1
        self.events: List[Tuple[int, str]] = []
        self.enter(S_IDLE)
        self._ev("boot complete")

    def _ev(self, text, level=1):
        self.event, self.event_level = text, level
        self.events.append((level, text))
        del self.events[:-16]

    def enter(self, st, keep_controller=False):
        if st == self.state:
            return
        self.state = st
        self.upright_timing = False
        self.skill_req = SK_NONE
        if st == S_BALANCING and not keep_controller:
            self.reset_req = True
        if st not in (S_BALANCING, S_WHEELS_TEST):
            self.cmd_v = self.cmd_w = 0.0
            self.target_v = self.target_w = 0.0
            self.drive_active = False

    def request_skill(self, sid, arg=0):
        self.skill_req, self.skill_arg = sid, arg
        self.skill_epoch += 1

    def disarm_to(self, st):
        self.armed = False
        self.enter(st)

    def motors_enabled(self):
        return self.state in (S_BALANCING, S_WHEELS_TEST, S_GETTING_UP, S_LOWERING)

    def take_reset_request(self):
        r, self.reset_req = self.reset_req, False
        return r

    def lying(self):
        c = self.cfg()
        return abs(self.pitch - c["pitch_trim_deg"]) > c["fall_angle_deg"]

    def parked(self):
        """Leaning on the parking tail (Config.park_pitch_deg, the shell Flamys): like lying, ARM / get_up start
        the get-up skill instead of waiting for an upright body."""
        park = self.park_fn()
        return park < 0.0 and abs(self.pitch - park) < PARK_WINDOW_DEG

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
            if self.state not in (S_BALANCING, S_FALLEN, S_GETTING_UP, S_LOWERING, S_RESTING):
                self.enter(S_ARMED_WAIT)
        elif self.mode == M_WHEELS_TEST:
            self.enter(S_WHEELS_TEST)
        else:
            self.disarm_to(S_IDLE)

    def start_getup(self):
        self.getup_tries = 0
        self.faults &= ~F_TILT & 0xFF
        self.enter(S_GETTING_UP)
        self.request_skill(SK_GET_UP)
        self._ev("getting up")

    def start_lowering(self, sid, why):
        self.enter(S_LOWERING)
        self.request_skill(sid)
        self._ev(why)

    def do_arm(self, now, src, on):
        c = self.cfg()
        if not on:
            if self.owner not in (0, src):
                return True, ACK_NOT_OWNER
            if self.state == S_ESTOP:
                self.armed = False
                return True, ACK_OK
            if self.state == S_CALIBRATING:
                return True, ACK_OK
            self.armed = False
            if self.state == S_BALANCING and c["stand_auto"] >= 0.5:
                self.start_lowering(SK_REST_DOWN, "disarmed: resting down on the stand")
            elif self.state == S_GETTING_UP:
                self.start_lowering(SK_CATCH, "get-up aborted: back onto the stand")
            elif self.state in (S_LOWERING, S_RESTING):
                self._ev("disarmed")
            else:
                self.disarm_to(S_IDLE)
                self._ev("disarmed")
            return True, ACK_OK
        if self.owner != src:
            if self.owner != 0 and not self.claim_allowed(now, src, False):
                self._ev("arm refused: phone has priority")
                return True, ACK_NOT_OWNER
            self.owner = src
        if self.faults & (F_IMU | F_MOTOR):
            self._ev("arm refused: IMU/motor fault")
            return True, ACK_REFUSED
        if self.faults & F_LOW_BATT:
            self._ev("arm refused: low battery")
            return True, ACK_REFUSED
        if self.state == S_CALIBRATING:
            self._ev("arm refused: calibrating")
            return True, ACK_REFUSED
        self.faults &= ~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT) & 0xFF
        if self.mode not in (M_BALANCE, M_WHEELS_TEST):
            self.mode = M_BALANCE
        was_armed = self.armed
        self.armed = True
        if self.state == S_ESTOP:
            self.state = S_IDLE
        lying_rest = self.state in (S_RESTING, S_FALLEN) or \
            (self.state == S_IDLE and (self.lying() or self.parked()))
        if self.mode == M_BALANCE and c["getup_enable"] >= 0.5 and lying_rest:
            self.start_getup()
            return True, ACK_OK
        if self.state == S_LOWERING:
            if not was_armed:
                self._ev("armed: getting up once resting")
            return True, ACK_OK
        self.apply_mode_state()
        self._ev("armed")
        return True, ACK_OK

    def do_mode(self, now, src, m):
        if m > M_CALIBRATE:
            return True, ACK_BAD_PAYLOAD
        if self.owner not in (0, src):
            return True, ACK_NOT_OWNER
        if self.state in (S_GETTING_UP, S_LOWERING):
            self._ev("mode refused: skill running")
            return True, ACK_REFUSED
        if m == M_CALIBRATE:
            if self.state in (S_BALANCING, S_ESTOP):
                self._ev("calibrate refused: disarm first")
                return True, ACK_REFUSED
            self.mode = m
            self.armed = False
            self.enter(S_CALIBRATING)
            self._ev("calibrating IMU: keep the robot still")
            return True, ACK_OK
        if self.state == S_CALIBRATING:
            return True, ACK_REFUSED
        if m == M_WHEELS_TEST and self.state in (S_BALANCING, S_FALLEN, S_RESTING):
            self._ev("wheels test refused while balancing: disarm first")
            return True, ACK_REFUSED
        self.mode = m
        if m == M_IDLE:
            self.armed = False
        self.apply_mode_state()
        return True, ACK_OK

    def _owner_ok(self, now, src):
        """STAND / SKILL: owner only; with no owner yet the sender becomes it (like ARM)."""
        if self.owner == src:
            return True
        if self.owner == 0 and self.claim_allowed(now, src, False):
            self.owner = src
            return True
        return False

    def do_stand(self, now, src, payload):
        if len(payload) not in (3, 4):
            return True, ACK_BAD_PAYLOAD
        m, ang = struct.unpack("<Bh", payload[:3])
        which = payload[3] if len(payload) == 4 else STAND_REAR
        if m > STAND_AUTO or which > STAND_BOTH or not (ang == 0 or 100 <= ang <= 6000):
            return True, ACK_BAD_PAYLOAD
        if not self._owner_ok(now, src):
            return True, ACK_NOT_OWNER
        if self.state == S_ESTOP:
            return True, ACK_REFUSED
        front = bool(self.front_fn())
        if which == STAND_FRONT and not front:
            self._ev("stand refused: no front stand")
            return True, ACK_REFUSED
        if m == STAND_STOW and self.state in (S_RESTING, S_LOWERING, S_GETTING_UP):
            self._ev("stand stow refused: the robot is resting on it")
            return True, ACK_REFUSED
        if which != STAND_FRONT:
            self.stand_override, self.stand_rest_override = m, ang / 100.0
        if which != STAND_REAR and front:
            self.front_override, self.front_rest_override = m, ang / 100.0
        self._ev(("front stand: " if which == STAND_FRONT else "stand: ") + ("stow", "deploy", "auto")[m])
        return True, ACK_OK

    def do_skill(self, now, src, payload):
        if len(payload) != 4:
            return True, ACK_BAD_PAYLOAD
        sid, action, arg = struct.unpack("<BBh", payload)
        if not self._owner_ok(now, src):
            return True, ACK_NOT_OWNER
        if sid == SK_CATCH or not self.skill_known(sid):
            return True, ACK_UNKNOWN_SKILL
        if action == 0:
            if self.skill_req == sid and self.state == S_BALANCING:
                self.skill_req = SK_NONE
                self._ev(f"skill {sid} stopped")
            elif self.state == S_GETTING_UP and sid == SK_GET_UP:
                return self.do_arm(now, src, 0)
            elif self.state == S_LOWERING:
                return True, ACK_REFUSED
            return True, ACK_OK
        if action != 1:
            return True, ACK_BAD_PAYLOAD
        if sid == SK_BALANCE:
            return self.do_arm(now, src, 1)
        if sid == SK_GET_UP:
            if self.state == S_BALANCING or self.state == S_GETTING_UP:
                return True, ACK_OK
            if self.state in (S_ESTOP, S_CALIBRATING) or self.faults & (F_IMU | F_MOTOR | F_LOW_BATT):
                return True, ACK_REFUSED
            if self.state in (S_RESTING, S_FALLEN) or self.lying() or (self.state == S_IDLE and self.parked()):
                self.armed = True
                self.mode = M_BALANCE
                self.start_getup()
                return True, ACK_OK
            return True, ACK_REFUSED
        if self.state != S_BALANCING:
            return True, ACK_REFUSED
        if sid == SK_REST_DOWN:
            self.armed = False
            self.start_lowering(SK_REST_DOWN, "resting down on the stand")
            return True, ACK_OK
        self.request_skill(sid, arg)
        self.target_v = self.target_w = 0.0
        self.drive_active = False
        self._ev(f"skill {sid} started")
        return True, ACK_OK

    def on_frame(self, now, src, typ, payload: bytes) -> Tuple[bool, int]:
        if typ == P.ESTOP:
            self.armed = False
            self.enter(S_ESTOP)
            self._ev("ESTOP")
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
            if (v or w) and self.state == S_BALANCING and self.skill_req >= SK_TURN_LEFT:
                self.skill_req = SK_NONE          # the operator takes over from a motion skill
                self._ev("skill cancelled by DRIVE")
            return False, ACK_OK
        if typ == P.STAND:
            return self.do_stand(now, src, payload)
        if typ == P.SKILL:
            return self.do_skill(now, src, payload)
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
                self._ev("claim refused: phone has priority (use force)")
                return True, ACK_REFUSED
            self.owner = src
            self.target_v = self.target_w = 0.0
            self.drive_active = False
            self._ev("ownership transferred")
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
            self._ev("IMU calibration done")
        else:
            self._ev("IMU calibration failed: robot moved", 2)

    def skill_finished(self, sid, ok):
        """The runtime finished the requested skill `sid` (ok = success)."""
        if sid != self.skill_req or sid == SK_NONE:
            return
        c = self.cfg()
        if sid == SK_GET_UP and self.state == S_GETTING_UP:
            if ok:
                self.armed = True
                self.faults &= ~F_TILT & 0xFF
                self.enter(S_BALANCING, keep_controller=True)
                self._ev("got up: balancing")
                return
            self.getup_tries += 1
            if self.getup_tries < int(c["getup_max_tries"]):
                self.skill_epoch += 1               # same skill again
                self._ev(f"get-up attempt {self.getup_tries} failed: retrying", 2)
            else:
                self.armed = False
                self.faults |= F_TILT
                self.enter(S_FALLEN)
                self._ev(f"get-up failed after {self.getup_tries} tries: help me up", 2)
            return
        if sid in (SK_REST_DOWN, SK_CATCH) and self.state == S_LOWERING:
            if ok:
                if self.armed and c["getup_enable"] >= 0.5:
                    self.start_getup()
                else:
                    self.armed = False
                    self.enter(S_RESTING)
                    self._ev("resting on the stand")
            elif sid == SK_REST_DOWN:
                self.request_skill(SK_CATCH)
                self._ev("rest-down lost the body: catching", 2)
            else:
                self.armed = False
                self.faults |= F_TILT
                self.enter(S_FALLEN)
                self._ev("fallen: not on the stand", 2)
            return
        if self.state == S_BALANCING:
            self.skill_req = SK_NONE
            self._ev(f"skill {sid} {'done' if ok else 'failed'}")

    def tick(self, now, dt, pitch, vbat_mv, imu_ok=True):
        if self.state == S_BOOT:
            return
        c = self.cfg()
        self.pitch = pitch
        dt = dt if 0 < dt < 0.1 else 0.005
        if vbat_mv >= VBAT_PRESENT_MV:
            if vbat_mv < c["vbat_low_mv"]:
                self.high_timing = False
                if not self.low_timing:
                    self.low_timing, self.low_since = True, now
                if not (self.faults & F_LOW_BATT) and now - self.low_since >= LOW_BATT_HOLD_MS:
                    self.faults |= F_LOW_BATT
                    self._ev("low battery", 2)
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
                self._ev("command timeout: setpoint 0")
            self.faults |= F_CMD_TIMEOUT
        upright = imu_ok and abs(pitch - c["pitch_trim_deg"]) < UPRIGHT_DEG
        if self.state == S_ARMED_WAIT and c["getup_enable"] >= 0.5 and self.lying():
            self.start_getup()                    # armed while held but it fell back over: get up by itself
        elif self.state == S_ARMED_WAIT:
            # within reach of the balance loop: start now, it rights the body itself (firmware 0.9.3)
            if imu_ok and abs(pitch - c["pitch_trim_deg"]) <= min(ARM_SELF_START_DEG, c["fall_angle_deg"]):
                self.enter(S_BALANCING)
                self._ev("balancing")
        elif self.state == S_BALANCING:
            if abs(pitch) > c["fall_angle_deg"]:
                self.faults |= F_TILT
                if c["stand_auto"] >= 0.5:
                    self.armed = False
                    self.start_lowering(SK_CATCH, "fallen: catching on the stand")
                else:
                    self.enter(S_FALLEN)
                    self._ev("fallen: motors off")
        elif self.state == S_FALLEN:
            if self.armed and upright:
                if not self.upright_timing:
                    self.upright_timing, self.upright_since = True, now
                if now - self.upright_since >= REARM_UPRIGHT_MS:
                    self.faults &= ~F_TILT & 0xFF
                    self.enter(S_BALANCING)
                    self._ev("recovered: balancing")
            else:
                self.upright_timing = False
        tv = tw = 0.0
        active = self.state in (S_BALANCING, S_WHEELS_TEST)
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
        # static world geoms (floor, terrain, obstacles): MuJoCo takes the max friction of the two surfaces, so a
        # randomised tyre friction only bites if the ground follows it (scaled from the as-loaded values)
        self._world_geoms = [g for g in range(m.ngeom) if m.geom_bodyid[g] == 0 and
                             (m.geom_contype[g] or m.geom_conaffinity[g])]
        self._world_fric0 = m.geom_friction[self._world_geoms, 0].copy()
        jnames = [m.joint(i).name for i in range(m.njnt)]
        anames = [m.actuator(i).name for i in range(m.nu)]
        self.has_stand = "stand_joint" in jnames and "stand_servo" in anames
        if self.has_stand:          # A1's kickstand (docs/FLAMY_SKILLS_PLAN.md §3.1)
            self._sj = m.joint("stand_joint")
            self._sa_id = m.actuator("stand_servo").id
            self._sq = int(self._sj.qposadr[0])
            self._sdof = int(self._sj.dofadr[0])
            rng = m.jnt_range[self._sj.id]
            self._stand_max = math.degrees(float(rng[1])) if m.jnt_limited[self._sj.id] else SR.STAND_MAX_DEG
            self.geom = self._stand_geometry(self._sj, side=-1.0)
        else:
            self._stand_max = 0.0
            self.geom = SR.StandGeometry()
        # front kickstand (optional, mirrored: front_stand_joint 0 = stowed, + = leg swings forward/down)
        self.has_front_stand = "front_stand_joint" in jnames and "front_stand_servo" in anames
        if self.has_front_stand:
            self._fj = m.joint("front_stand_joint")
            self._fa_id = m.actuator("front_stand_servo").id
            self._fq = int(self._fj.qposadr[0])
            frng = m.jnt_range[self._fj.id]
            self._front_max = math.degrees(float(frng[1])) if m.jnt_limited[self._fj.id] else SR.FRONT_STAND_MAX_DEG
            self.fgeom = self._stand_geometry(self._fj, side=1.0)
        else:
            self._front_max = 0.0
            self.fgeom = self.geom.mirrored()      # unused (Obs.has_front stays False)
        self.runtime = SR.SkillRuntime(self.geom, SKILLS_DIR, log=lambda t: self._log(2, t), front_geom=self.fgeom)
        self.neck_deg = [0.0, 0.0]          # phone head pan / tilt estimate (params 35-37 are the command; the model is rigid)
        self._key = 0 if m.nkey > 0 else None
        self._m0 = float(m.body_mass[self._bid])
        self._ipos0 = m.body_ipos[self._bid].copy()
        self._I0 = self._full_inertia(m.body_inertia[self._bid], m.body_iquat[self._bid])
        names = [m.site(i).name for i in range(m.nsite)]
        self._phone_pos = np.array([0.004, 0, 0.26])
        if "phone" in names:       # in the base_link frame (the phone rides the neck_tilt body when the model has a neck)
            d0 = mujoco.MjData(m)
            mujoco.mj_forward(m, d0)
            Rb = d0.xmat[self._bid].reshape(3, 3)
            self._phone_pos = Rb.T @ (d0.site_xpos[m.site("phone").id] - d0.xpos[self._bid])
        # a shove acts at the CoM of the whole upper body (base + head), as it did when the head was part of base_link
        self._push_point = self._upper_body_com()
        # neck (phone head): two position servos that follow self.neck_deg (the slewed params 35-36)
        self.has_neck = "neck_pan_servo" in anames and "neck_tilt_servo" in anames
        if self.has_neck:
            self._npa, self._nta = m.actuator("neck_pan_servo").id, m.actuator("neck_tilt_servo").id
        self.phone_mass_g = NOMINAL_PHONE_G
        self.viewer = None
        if realtime_render:
            try:
                from mujoco import viewer as _mjviewer
                self.viewer = _mjviewer.launch_passive(self.m, self.d)
            except Exception:
                self.viewer = None
        self.saved_params = dict(self.params)
        self._logs: List[Tuple[int, str]] = []
        self.reset()

    def _log(self, level: int, text: str) -> None:
        self._logs.append((level, text))
        del self._logs[:-32]

    def drain_logs(self) -> List[Tuple[int, str]]:
        """LOG frames the virtual firmware wants broadcast (supervisor events, skill loader)."""
        out, self._logs = self._logs, []
        return out

    def _park_pitch(self) -> float:
        """safety Config.park_pitch_deg: the park lean of a tail (getup_enable + a fitted tail), else 0."""
        if self.has_stand and self.geom.kind == SR.TAIL:
            return self.geom.park_pitch_deg()
        return 0.0

    def _stand_geometry(self, jnt, side: float = -1.0) -> "SR.StandGeometry":
        """Fit the 2-D stand model (skill_runtime.StandGeometry) of the leg on `jnt` (stand_joint: side -1,
        front_stand_joint: side +1) to the MJCF by forward kinematics."""
        m = self.m
        d = mujoco.MjData(m)
        bid = jnt.bodyid
        qadr = int(jnt.qposadr[0])
        foot = None
        for i in range(m.nsite):
            if m.site_bodyid[i] == bid and "foot" in m.site(i).name:
                foot = ("site", i)
        geoms = [i for i in range(m.ngeom) if m.geom_bodyid[i] == bid]
        if foot is None and geoms:  # farthest geom from the joint = foot
            foot = ("geom", max(geoms, key=lambda i: float(np.linalg.norm(m.geom_pos[i]))))
        foot_r = 0.0
        round_geoms = (int(mujoco.mjtGeom.mjGEOM_SPHERE), int(mujoco.mjtGeom.mjGEOM_CAPSULE))
        if foot and foot[0] == "geom" and int(m.geom_type[foot[1]]) in round_geoms:
            foot_r = float(m.geom_size[foot[1], 0])
        elif foot and foot[0] == "site":
            for i in geoms:
                if int(m.geom_type[i]) in round_geoms and m.geom_contype[i] | m.geom_conaffinity[i] and \
                        np.linalg.norm(m.geom_pos[i] - m.site_pos[foot[1]]) < 1e-3:
                    foot_r = float(m.geom_size[i, 0])

        def foot_in_base(q):
            d.qpos[:] = 0
            d.qpos[3] = 1.0
            d.qpos[qadr] = q
            mujoco.mj_kinematics(m, d)
            R = d.xmat[self._bid].reshape(3, 3)
            w = d.site_xpos[foot[1]] if foot[0] == "site" else d.geom_xpos[foot[1]]
            return R.T @ (w - d.xpos[self._bid])

        d.qpos[:] = 0
        d.qpos[3] = 1.0
        mujoco.mj_kinematics(m, d)
        R = d.xmat[self._bid].reshape(3, 3)
        piv = R.T @ (d.xanchor[jnt.id] - d.xpos[self._bid])
        f0, f1 = foot_in_base(0.0), foot_in_base(0.5)
        wheel_r = float(m.geom_size[self._tire_geoms[0], 0])
        axis = R.T @ d.xaxis[jnt.id]
        if abs(axis[0]) > 0.9:      # parking tail: turns about the body x axis on the back face (skill_runtime TAIL)
            v0, v1 = f0 - piv, f1 - piv
            a0, a1 = math.atan2(v0[1], -v0[2]), math.atan2(v1[1], -v1[2])       # leg angle from straight down
            s = 1.0 if wrap180(math.degrees(a1 - a0)) > 0 else -1.0
            q_down = (-a0 * s) % (2.0 * math.pi)
            rng = m.jnt_range[jnt.id]
            top = float(rng[1]) if m.jnt_limited[jnt.id] else math.pi
            if q_down > top + 0.02:
                raise ValueError(f"{jnt.name}: the tail never points down inside its joint range")
            return SR.StandGeometry(pivot_x=float(f0[0]), pivot_z=float(piv[2]), leg=float(math.hypot(v0[1], v0[2])),
                                    foot_r=foot_r, wheel_r=wheel_r, side=side, kind=SR.TAIL,
                                    q_down=min(q_down, top), max_deg=math.degrees(top))
        v0 = f0 - piv
        L = float(math.hypot(v0[0], v0[2]))
        nid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_NUMERIC, "stand_park_only")
        if side < 0 and nid >= 0 and float(m.numeric_data[m.numeric_adr[nid]]) >= 0.5 and m.jnt_limited[jnt.id]:
            # Parking leg on the usual y axis (MJCF <custom><numeric name="stand_park_only" data="1"/>): a weak
            # servo swings it down against a hard stop = the top of the joint range, and the stop carries the
            # body. The skills treat it like a tail (skill_runtime TAIL): stowed or fully down, one park lean,
            # no push, no catch of a fast fall. TAIL numbers = the foot at the stop.
            top = float(m.jnt_range[jnt.id][1])
            fd = foot_in_base(top)
            return SR.StandGeometry(pivot_x=float(fd[0]), pivot_z=float(fd[2]) + L, leg=L, foot_r=foot_r,
                                    wheel_r=wheel_r, side=side, kind=SR.TAIL, q_down=top, max_deg=math.degrees(top))
        phi0 = math.atan2(side * v0[0], v0[2])
        v1 = f1 - piv
        phi1 = math.atan2(side * v1[0], v1[2])
        if wrap180(math.degrees(phi1 - phi0)) < 0:
            raise ValueError(f"{jnt.name}: positive angle must swing the leg {'forward' if side > 0 else 'back'} "
                             "(PLAN §3.1)")
        return SR.StandGeometry(pivot_x=float(piv[0]), pivot_z=float(piv[2]), leg=L, phi0=phi0, foot_r=foot_r,
                                wheel_r=wheel_r, side=side)

    def front_available(self) -> bool:
        """Front kickstand fitted (model has front_stand_joint + front_stand_servo) and param front_stand_enable."""
        return self.has_front_stand and self.p("front_stand_enable") >= 0.5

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

    def _upper_body_com(self):
        """CoM of base_link plus the head bodies (neck_pan, neck_tilt) at the home pose, in the base_link frame."""
        m = self.m
        d0 = mujoco.MjData(m)
        mujoco.mj_forward(m, d0)
        ids = [self._bid] + [m.body(n).id for n in ("neck_pan", "neck_tilt")
                             if n in [m.body(i).name for i in range(m.nbody)]]
        M = sum(float(m.body_mass[i]) for i in ids)
        c = sum(float(m.body_mass[i]) * d0.xipos[i] for i in ids) / M
        return d0.xmat[self._bid].reshape(3, 3).T @ (c - d0.xpos[self._bid])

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
        f = self.sim_cfg["friction"]
        for g in self._tire_geoms:
            m.geom_friction[g, 0] = f
        m.geom_friction[self._world_geoms, 0] = self._world_fric0 * f   # floor 1.0 -> f: the contact really is f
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
        self.sup = Supervisor(self._cfg, front_fn=self.front_available, park_fn=self._park_pitch)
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
        # kickstand servo + skills
        self.sup.skill_known = self.runtime.known
        self.runtime.stop()
        self.stand_mgr = SR.StandManager(self.geom, self.fgeom)
        self.stand_cmd = 0.0                # deg, firmware's slewed command (= estimate on hardware)
        self._servo_pos = 0.0               # deg, servo's own internal position (speed-limited)
        self.front_cmd = 0.0                # deg, front stand command
        self._front_servo_pos = 0.0
        self._run_req = (SK_NONE, 0)
        self.phase = SR.PH_NONE
        self.thrust = [0.0, 0.0]
        self.duty = [0.0, 0.0]
        self._prev_cmd = [0.0, 0.0]
        self._direct_v = 0.0
        self.acc_g = np.array([0.0, 0.0, 1.0])
        self.gyro_dps = np.zeros(3)
        self._ev_seen = 0
        if self.has_stand:
            d.qpos[self._sq] = 0.0
        if self.has_front_stand:
            d.qpos[self._fq] = 0.0
        if self.has_stand or self.has_front_stand:
            mujoco.mj_forward(m, d)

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
        balancing = self.sup.state in (S_BALANCING, S_GETTING_UP, S_LOWERING)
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

    # The two motor-model steps are separate methods so a robot on the same firmware but other motors can swap the
    # plant (robots/flamy_dc/sim/flamy_dc_sim.py: DC gear motors driven by duty, with gear backlash).
    def _wheel_motors(self, h):
        """Wheel actuation for one physics step: step generator -> rotor speed -> velocity-servo command."""
        d = self.d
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

    def _wheel_torque_limits(self):
        """Stepper pull-out torque falling with speed (the velocity servos' force range)."""
        m, d = self.m, self.d
        T0, wz = self.sim_cfg["stall_torque_nm"], self.sim_cfg["torque_zero_speed_rad_s"]
        for act, jnt in ((self._la, self._lw), (self._ra, self._rw)):
            om = abs(float(d.qvel[jnt.dofadr[0]]))
            T = T0 * max(self.sim_cfg["torque_floor"], 1.0 - om / wz)
            m.actuator_forcerange[act] = (-T, T)

    def _physics_step(self, h):
        m, d = self.m, self.d
        while self._lat and self._lat[0][0] <= self.time + 1e-9:
            self._gen_target = self._lat.popleft()[1]
        self._wheel_motors(h)
        if self.has_neck:
            d.ctrl[self._npa], d.ctrl[self._nta] = math.radians(self.neck_deg[0]), math.radians(self.neck_deg[1])
        if self.has_stand:   # hobby servo: tracks (command + horn trim) at its own speed
            tgt = clampf(self.stand_cmd + self.p("stand_trim_deg"), 0.0, self._stand_max)
            self._servo_pos = approach(self._servo_pos, tgt, self.sim_cfg["servo_speed_dps"] * h)
            d.ctrl[self._sa_id] = math.radians(self._servo_pos)
        if self.has_front_stand:   # second servo, own horn trim (param 34)
            tgt = clampf(self.front_cmd + self.p("front_stand_trim_deg"), 0.0, self._front_max)
            self._front_servo_pos = approach(self._front_servo_pos, tgt, self.sim_cfg["servo_speed_dps"] * h)
            d.ctrl[self._fa_id] = math.radians(self._front_servo_pos)
        self._wheel_torque_limits()
        d.xfrc_applied[self._bid] = 0
        if self.time < self._push_until:     # horizontal shove at the body CoM (xfrc acts at xipos)
            R = d.xmat[self._bid].reshape(3, 3)
            fwd = np.array([R[0, 0], R[1, 0], 0.0])
            fwd /= np.linalg.norm(fwd) + 1e-9
            F = self._push_f * fwd
            d.xfrc_applied[self._bid, :3] = F
            d.xfrc_applied[self._bid, 3:] = np.cross(d.xpos[self._bid] + R @ self._push_point - d.xipos[self._bid], F)
        if self._held:
            d.qpos[:7] = self._hold_pose
            d.qvel[:6] = 0
        mujoco.mj_step(m, d)
        self.time += h

    def _control(self, dt):
        """One pass of control_task() (src/control.cpp)."""
        now = self._now_ms()
        cfg = self._cfg()
        if "v_full_mm_s" in self.sim_cfg:      # DC plant (robots/flamy_dc/sim): lets bal_mode = 1 run the direct law
            cfg["v_full_mm_s"] = self.sim_cfg["v_full_mm_s"]
        # 1. IMU + filter (accel in g, gyro deg/s, bias removed)
        acc, gyr = self._read_imu_true()
        acc = acc + self.rng.normal(0, self.sim_cfg["accel_noise"], 3)
        raw_dps = np.degrees(gyr) + self.rng.normal(0, self.sim_cfg["gyro_noise_dps"], 3) + self.sim_cfg["gyro_bias_dps"]
        body_g = raw_dps - self._gyro_bias
        a_g = acc / G
        self.acc_g, self.gyro_dps = a_g, body_g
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
        # 4. skills (lib/skills runtime) + drive
        vl_meas, vr_meas = float(self._gen[0]), float(self._gen[1])
        obs = self._obs(cfg, a_g, dt)
        act = None
        req = (self.sup.skill_req, self.sup.skill_epoch)
        if req != self._run_req:
            self._run_req = req
            if req[0] in (SK_NONE, SK_BALANCE):
                self.runtime.stop()
            else:
                obs.arg = float(self.sup.skill_arg)
                self.runtime.start(req[0], obs)
        if self.runtime.active is not None:
            obs.arg = float(self.sup.skill_arg)
            act = self.runtime.step(obs)
            if act.status != SR.RUNNING:
                self.sup.skill_finished(req[0], act.status == SR.DONE)
                state = self.sup.state
        self.phase = act.phase if act is not None else (SR.PH_BALANCE if state == S_BALANCING else SR.PH_NONE)
        cmds = (0.0, 0.0)
        if state in (S_BALANCING, S_GETTING_UP, S_LOWERING):
            self._held = False
        if state == S_BALANCING or (state in (S_GETTING_UP, S_LOWERING) and act is not None
                                    and act.wheels == SR.W_BALANCE):
            if reset_req:
                self.ctrl.reset(0.0)
            elif act is not None and act.reset_balance:   # wheels just took over: start from their speed
                self.ctrl.reset(0.5 * (vl_meas + vr_meas))
            g = cfg
            gains = self.runtime.balance_gains() if state == S_BALANCING else {}
            if gains or (act is not None and (act.trim or act.speed_limit)):
                g = dict(cfg, **gains)
                g["pitch_trim_deg"] = cfg["pitch_trim_deg"] + (act.trim if act is not None else 0.0)
                if act is not None and act.speed_limit:
                    g["max_speed_mm_s"] = max(cfg["max_speed_mm_s"], act.speed_limit)
            cv, cw = cmd_v, cmd_w
            if act is not None and state == S_BALANCING:      # motion skill drives the setpoint
                cv, cw = act.cmd_v, act.cmd_w
            elif act is not None:
                cv, cw = 0.0, act.cmd_w
            vl, vr = self.ctrl.step(g, self.pitch, self.pitch_rate, self.yaw_rate, 0.5 * (vl_meas + vr_meas),
                                    cv, cw, dt)
            self.a_cmd = self.ctrl.a_cmd
            self._enable_and_set(vl, vr)
            cmds = (vl, vr)
        elif state in (S_GETTING_UP, S_LOWERING) and act is not None and act.wheels in (SR.W_HOLD, SR.W_ACCEL,
                                                                                         SR.W_SPEED):
            vlim = act.speed_limit or cfg["max_speed_mm_s"]
            if act.wheels == SR.W_HOLD:
                self._direct_v = 0.0
            elif act.wheels == SR.W_ACCEL:
                self._direct_v = clampf(self._direct_v + act.accel * 1000.0 * dt, -vlim, vlim)
            else:
                self._direct_v = clampf(act.speed, -vlim, vlim)
            dv = act.cmd_w * 0.001 * cfg["track_mm"] * 0.5
            cmds = (self._direct_v - dv, self._direct_v + dv)
            self._enable_and_set(*cmds)
            self.ctrl.reset(0.0)
            self.a_cmd = act.accel if act.wheels == SR.W_ACCEL else 0.0
        elif state == S_WHEELS_TEST:
            dv = cmd_w * 0.001 * cfg["track_mm"] * 0.5
            cmds = (cmd_v - dv, cmd_v + dv)
            self._enable_and_set(*cmds)
            self.ctrl.reset(0.0)
            self.a_cmd = 0.0
        else:
            if self._motor_on:
                self._set_motor(False)
            self.ctrl.reset(0.0)
            self.a_cmd = 0.0
            self._direct_v = 0.0
        if not (act is not None and act.wheels in (SR.W_ACCEL, SR.W_SPEED, SR.W_HOLD)):
            self._direct_v = 0.0
        for i in range(2):   # ACTUATORS: per-wheel accel command and normalised command
            self.thrust[i] = (cmds[i] - self._prev_cmd[i]) / dt / 1000.0 if self._motor_on else 0.0
            self.duty[i] = clampf(cmds[i] / cfg["max_speed_mm_s"], -1.0, 1.0) if self._motor_on else 0.0
        self._prev_cmd = list(cmds) if self._motor_on else [0.0, 0.0]
        # 4b. kickstand servo command (slew-limited, firmware src/stand_servo.cpp)
        if self.has_stand:
            if act is not None and act.stand is not None:
                tgt, rate = act.stand, (act.stand_rate or cfg["stand_speed_dps"])
            else:
                tgt = self.stand_mgr.target(state, self.sup.stand_override, self.sup.stand_rest_override, obs,
                                            self.stand_cmd)
                rate = SR.STAND_FAST_DPS if state == S_ESTOP else cfg["stand_speed_dps"]
            tgt = clampf(tgt, 0.0, min(self._stand_max, self.geom.max_deg))
            self.stand_cmd = approach(self.stand_cmd, tgt, rate * dt)
        if self.has_front_stand:   # front kickstand (stowed when front_stand_enable = 0)
            if obs.has_front and act is not None and act.front is not None:
                tgt, rate = act.front, (act.front_rate or cfg["stand_speed_dps"])
            else:
                tgt = self.stand_mgr.front_target(state, self.sup.front_override, self.sup.front_rest_override, obs,
                                                  self.front_cmd)
                rate = SR.STAND_FAST_DPS if state == S_ESTOP else cfg["stand_speed_dps"]
            tgt = clampf(tgt, 0.0, min(self._front_max, SR.STAND_MAX_DEG))
            self.front_cmd = approach(self.front_cmd, tgt, rate * dt)
        # supervisor events -> LOG frames
        for lvl, text in self.sup.events:
            self._log(lvl, text)
        self.sup.events.clear()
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
        # neck (control.cpp 4c): follow params 35-37; head straight while down or on the way down / up
        tuck = self.sup.state in (S_FALLEN, S_ESTOP, S_GETTING_UP, S_LOWERING)
        nrate = (600.0 if tuck else cfg["neck_speed_dps"]) * dt
        self.neck_deg[0] = approach(self.neck_deg[0], 0.0 if tuck else cfg["neck_pan_deg"], nrate)
        self.neck_deg[1] = approach(self.neck_deg[1], 0.0 if tuck else cfg["neck_tilt_deg"], nrate)

    def stand_deg(self) -> float:
        """Measured stand joint angle (deg, 0 = stowed); the firmware reports its slewed command instead."""
        return math.degrees(float(self.d.qpos[self._sq])) if self.has_stand else 0.0

    def front_stand_deg(self) -> float:
        """Measured front stand joint angle (deg, 0 = stowed); 0 on a model without the front stand."""
        return math.degrees(float(self.d.qpos[self._fq])) if self.has_front_stand else 0.0

    def _obs(self, cfg, a_g, dt) -> "SR.Obs":
        return SR.Obs(pitch=self.pitch, pitch_rate=self.pitch_rate, yaw_rate=self.yaw_rate,
                      v_wheel=0.5 * float(self._gen[0] + self._gen[1]), stand=self.stand_deg(),
                      stand_cmd=self.stand_cmd, rest_deg=cfg["stand_rest_deg"], pitch_trim=cfg["pitch_trim_deg"],
                      fall_angle=cfg["fall_angle_deg"], stand_speed=cfg["stand_speed_dps"], accel_x=float(a_g[0]),
                      accel_z=float(a_g[2]), dt=dt, has_front=self.front_available(), front=self.front_stand_deg(),
                      front_cmd=self.front_cmd, front_rest_deg=cfg["front_rest_deg"])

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

    def imu(self) -> "protocol.Imu":
        a, g = self.acc_g, self.gyro_dps
        return P.Imu(t_ms=self._now_ms() & 0xFFFFFFFF, ax=float(a[0]), ay=float(a[1]), az=float(a[2]),
                     gx=float(g[0]), gy=float(g[1]), gz=float(g[2]), pitch=self.pitch,
                     roll=math.degrees(math.atan2(float(a[1]), float(a[2]))), accel_trust=self.filt.trust)

    def actuators(self) -> "protocol.Actuators":
        rt = self.runtime
        return P.Actuators(t_ms=self._now_ms() & 0xFFFFFFFF, thrust_l=self.thrust[0], thrust_r=self.thrust[1],
                           duty_l=self.duty[0], duty_r=self.duty[1], stand_deg=self.stand_deg(),
                           stand_cmd_deg=self.stand_cmd, phase=self.phase, skill_id=rt.active_id,
                           skill_t_ms=min(65535, int(rt.t * 1000)),
                           front_stand_deg=self.front_stand_deg() if self.has_front_stand else None,
                           front_stand_cmd_deg=self.front_cmd if self.has_front_stand else None)

    def joints(self) -> List[float]:
        """Manifest `joints: [stand_joint, front_stand_joint]` (rad, 0 = stowed): [stand] on a model with the rear
        stand only, [] on a model without stands."""
        if self.has_front_stand:
            rear = float(self.d.qpos[self._sq]) if self.has_stand else 0.0
            return [rear, float(self.d.qpos[self._fq])]
        return [float(self.d.qpos[self._sq])] if self.has_stand else []

    def skills(self) -> List[dict]:
        return self.runtime.listing()

    def place_resting(self, rest_deg: Optional[float] = None, front: bool = False) -> None:
        """Test/scenario helper: put the robot on its deployed stand (motors off, RESTING). front=True: leaning
        forward on the front stand at front_rest_deg."""
        if not (self.has_front_stand if front else self.has_stand):
            raise RuntimeError("model has no front_stand_joint" if front else "model has no stand_joint")
        if front:
            rest = self.p("front_rest_deg") if rest_deg is None else rest_deg
            pitch = SR.front_rest_pitch_deg(rest)
            q = self.fgeom.q_touch_deg(pitch)
        else:
            rest = self.p("stand_rest_deg") if rest_deg is None else rest_deg
            pitch = self.geom.rest_pitch(rest)
            q = self.geom.q_touch_deg(pitch)
        d = self.d
        th = math.radians(pitch)
        d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        d.qpos[2] = self.geom.wheel_r + 0.001
        d.qpos[self._fq if front else self._sq] = math.radians(q)
        d.qvel[:] = 0
        mujoco.mj_forward(self.m, d)
        if front:
            self.front_cmd = self._front_servo_pos = q
        else:
            self.stand_cmd = self._servo_pos = q
        self._held = False
        self.filt.pitch, self.filt.initialised = pitch, True
        self.pitch = pitch
        self.sup.pitch = pitch
        self.sup.armed = False
        self.sup.enter(S_RESTING)
        self.runtime.stop()
        self._set_motor(False)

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
