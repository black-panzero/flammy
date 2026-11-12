"""Flamy skill runtime — Python twin of robots/flamy/firmware/lib/skills (keep the two in sync line by line).

Runs one skill at a time at the 200 Hz control rate. A skill turns an observation (pitch, rates, wheel speed,
stand angle, time) into an Action: what the wheels do (off / hold / balance with a trim / direct accel / direct
speed), where the kickstand goes, which phase it is in, and whether it finished. The control loop
(flamy_sim._control, firmware src/control.cpp) applies the action.

Skills come from two places:
  * built-in hand-written controllers (always present): get_up, rest_down, catch, turn_left, turn_right,
    spin_in_place, drive_straight;
  * robot-package skills robots/flamy/skills/<name>/{skill.yaml, policy.json} listed in skills/index.yaml
    (docs/FLAMY_SKILLS_PLAN.md §3.4). A package with the same id replaces the built-in. Kinds: mlp, linear,
    sequence, gains. `policy_header()` renders policy.json as the C header the firmware compiles in.

Observation vector for learned policies (names usable in skill.yaml `obs:`; SI units):
  pitch [rad], pitch_rate [rad/s], yaw_rate [rad/s], v_wheel [m/s], stand [rad], stand_cmd [rad], t [s],
  rest_pitch [rad] (body pitch when resting), sin_pitch, cos_pitch, target (SKILL arg as sent: cdeg / mm),
  progress [rad turned or m driven], accel_x, accel_z [g]
Action names usable in `act:`:
  wheel_accel [m/s²] (direct common wheel acceleration), wheel_speed [m/s] (direct), balance_trim [deg]
  (run the PD balance loop with this target offset), yaw_rate [rad/s] (differential, any wheel mode),
  stand [rad] (absolute stand target), stand_rate [rad/s] (slew limit), done (> 0.5 finishes the skill),
  cmd_v [m/s] (speed setpoint of the balance loop: wheels balance, like drive_straight)
A `kind: gains` package on any skill but balance overrides the built-in's tuning constants (TUNABLE) by name.

Two kickstands: the rear one (`geom`, always modelled) and an optional front one (`fgeom`, side +1; Obs.has_front
says it is fitted and enabled). With has_front False every skill behaves exactly as with the rear stand alone.
Front observations (front, front_cmd, front_rest_deg) and Action.front / front_rate mirror the rear ones.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional

# ------------------------------------------------------------------ ids (protocol.py SKILLS / PHASES)
SK_NONE, SK_BALANCE, SK_GET_UP, SK_REST_DOWN, SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN, SK_DRIVE_STRAIGHT, SK_CATCH = range(9)
PH_NONE, PH_DETECT, PH_STAND_PUSH, PH_SWING_UP, PH_CATCH, PH_BALANCE, PH_LOWER, PH_SETTLE = range(8)
W_OFF, W_HOLD, W_BALANCE, W_ACCEL, W_SPEED = range(5)   # wheel modes
RUNNING, DONE, FAILED = 0, 1, 2
SKILL_NAMES = {SK_BALANCE: "balance", SK_GET_UP: "get_up", SK_REST_DOWN: "rest_down", SK_TURN_LEFT: "turn_left",
               SK_TURN_RIGHT: "turn_right", SK_SPIN: "spin_in_place", SK_DRIVE_STRAIGHT: "drive_straight",
               SK_CATCH: "catch"}

# ------------------------------------------------------------------ tuning (firmware lib/skills/src/skills.h)
GETUP_RESEAT_DEG = 75.0        # get-up from flatter than this on the back ...
GETUP_RESEAT_STAND_DEG = 5.0   # ... with the leg further out than this: fold the leg in before pushing
SWING, TAIL = 0, 1             # StandGeometry.kind
TAIL_CLEAR_DEG = 1.5           # tail: swing it down only while the body leans back less than the park lean + this
TAIL_HANDOVER_DEG = 3.0        # tail get-up: hand over to the balance loop from the park lean + this
TAIL_STOW_DEG = 3.0            # tail get-up: stow once the body is within this of upright
TAIL_LEAN_FRAC = 0.30          # tail rest-down: wheels go free once the body leans this share of REST_LEAN_DEG
TAIL_BRAKE_S = 0.8             # tail rest-down: wheels held this long after touchdown (a rebound cannot roll away)
TAIL_OK_DEG = 2.5              # tail rest / catch: on the tail = within this of the park lean
TAIL_LEAN_RATE_DPS = 2.0       # tail rest-down: ... and it is tipping back at least this fast
TAIL_RETRY_DEG = 1.0           # tail rest-down: wheels free but the body came forward past upright by this: lean again
STAND_MAX_DEG = 125.0          # mechanical travel used by the skills (model range is checked at load)
STAND_FAST_DPS = 400.0         # catch / stow slew: close to the servo's own speed (an MG90S does ~600 °/s unloaded)
GETUP_TIMEOUT_S = 9.0
GETUP_SETTLE_S = 0.25          # detect: body still for this long
GETUP_SETTLE_MAX_S = 1.5
GETUP_SETTLE_RATE_DPS = 25.0
GETUP_HANDOVER_DEG = 7.0       # stand_push -> balance once |pitch - trim| < this
GETUP_PUSH_STALL_S = 1.2       # stand at full travel but body not up -> fail
GETUP_OK_DEG = 4.0             # balance phase: success window ...
GETUP_OK_RATE_DPS = 40.0
GETUP_OK_S = 0.4               # ... held this long with the stand stowed
GETUP_STOWED_DEG = 8.0
SWING_ACCEL = 20.0             # m/s², face-down get-up: forward wheel throw (cad/stand_feasibility.py fwdgetup)
SWING_CATCH_DEG = 15.0         # ... until the tilt is below this, then the balance loop catches it
SWING_MAX_DEG = 65.0           # nose + guard (wheels off the floor, ~79-100°): unrecoverable, wait for a human
SWING_TIMEOUT_S = 1.2
SWING_SPEED_LIMIT = 1400.0     # mm/s wheel speed allowed during the throw (max_speed_mm_s is a driving limit)
SWING_BALANCE_SPEED_LIMIT = 2000.0  # mm/s while the balance loop catches the thrown body (stepper torque ~0 at 3.1 m/s)
CATCH_FAST_MAX_ALPHA = 45.0    # catch: full servo speed only up to the alpha-45 stand angle ...
CATCH_SLOW_DPS = 40.0          # ... then slew to the rest angle (a high stand would throw the body)
REST_TOUCH_DEG = 8.0           # rest_down: lean-back angle at which the stand foot first touches
REST_LEAN_DEG = 4.0            # balance trim used to start the lean back
REST_LEAN_S = 0.6
REST_TIMEOUT_S = 9.0
REST_OK_DEG = 6.0              # settled within this of the rest pitch
REST_OK_RATE_DPS = 12.0
REST_OK_S = 0.3
CATCH_TIMEOUT_S = 4.0
CATCH_HOLD_S = 0.6             # wheels held (stepper torque) while the stand swings out
CATCH_OK_DEG = 14.0
RESTING_TRIM_DPS = 6.0         # RESTING: stand closed-loop on pitch (deg of stand per deg error per s)
RESTING_TRIM_MAX_DEG = 20.0
TURN_RATE = 1.6                # rad/s
TURN_GAIN = 3.0                # 1/s near the end
DRIVE_SPEED = 0.25             # m/s
DRIVE_GAIN = 2.0
# front kickstand
FRONT_STAND_MAX_DEG = 125.0    # push travel of the front leg (face-down get-up)
FRONT_HANDOVER_DEG = 7.0       # front push -> balance once the tilt is below this
FRONT_STALL_SWING = 1.0        # 1: a stalled front push with the wheels down finishes with the wheel throw
FRONT_REST_MIN_DEG = 30.0      # front rest angle from the ground: below this the phone nears the floor


def clampf(x, lo, hi):
    return lo if x < lo else (hi if x > hi else x)


def approach(x, target, step):
    if x < target:
        return min(target, x + step)
    if x > target:
        return max(target, x - step)
    return x


# ------------------------------------------------------------------ stand geometry
@dataclass
class StandGeometry:
    """2-D kickstand kinematics in the body x-z plane (axle = origin, x forward, z up).

    The leg pivots at (pivot_x, pivot_z); at joint angle q its foot centre is
    pivot + L*(side*sin(phi0+q), cos(phi0+q)), i.e. phi0 = leg angle at q = 0 measured from +z towards the side the
    leg swings to: side -1 = rear stand (swings back), +1 = front stand (swings forward). A foot of radius foot_r
    touches the floor when its centre height is foot_r. Body pitch p (+ forward) rotates the body about +y."""
    pivot_x: float = -0.040
    pivot_z: float = 0.020
    leg: float = 0.120
    phi0: float = 0.0
    foot_r: float = 0.008
    wheel_r: float = 0.045
    side: float = -1.0
    # kind TAIL (every Flamy whose stand is an MG90S: Flamy 1, 2 and 3): a parking leg. The servo cannot lift the
    # body, so the leg is only ever stowed (0) or fully down (q_down, never past max_deg), the body parks at ONE
    # lean (park_pitch_deg), and the leg cannot push the body up or catch a fall. Down, the floor force runs
    # through or just ahead of the servo axis (into a hard stop), so there is next to no holding torque.
    # The model only needs the foot with the leg down: pivot_x = the foot's x there, pivot_z - leg = its z
    # (for a leg that turns about the body x axis that is also the servo axis height and the leg length).
    kind: int = 0
    q_down: float = math.pi
    max_deg: float = STAND_MAX_DEG      # travel the skills may command (TAIL: the joint range)

    def foot_height(self, q_rad: float, pitch_rad: float) -> float:
        if self.kind == TAIL:
            fx, fz = self.pivot_x, self.pivot_z - self.leg * math.cos(self.q_down - q_rad)
        else:
            phi = self.phi0 + q_rad
            fx, fz = self.pivot_x + self.side * self.leg * math.sin(phi), self.pivot_z + self.leg * math.cos(phi)
        return self.wheel_r - fx * math.sin(pitch_rad) + fz * math.cos(pitch_rad) - self.foot_r

    def park_pitch_deg(self) -> float:
        """TAIL: the body pitch (<= 0) resting on the tail pointing straight down; 0 for a swing leg."""
        if self.kind != TAIL:
            return 0.0
        fx, fz = self.pivot_x, self.pivot_z - self.leg       # fx sin p - fz cos p = wheel_r - foot_r
        r = math.hypot(fx, fz)
        if r < 1e-6:
            return 0.0
        p = math.atan2(fz, fx) + math.pi - math.asin(clampf((self.wheel_r - self.foot_r) / r, -1.0, 1.0))
        p = math.degrees(math.atan2(math.sin(p), math.cos(p)))
        return clampf(p, -45.0, 0.0)

    def rest_pitch(self, rest_deg: float) -> float:
        """Body pitch resting on this (rear) stand: the stand_rest_deg angle for a swing leg, fixed for a tail."""
        return self.park_pitch_deg() if self.kind == TAIL else rest_pitch_deg(rest_deg)

    def tail_clear(self, pitch_deg: float) -> bool:
        """TAIL: the foot can swing down without hitting the floor (the body leans back no more than the park lean)."""
        return pitch_deg > self.park_pitch_deg() - TAIL_CLEAR_DEG

    def q_touch_deg(self, pitch_deg: float) -> float:
        """Stand angle whose foot just touches the floor with the body at pitch_deg (clamped to travel)."""
        if self.kind == TAIL:
            return math.degrees(self.q_down)
        p = math.radians(pitch_deg)
        c = (self.foot_r - self.wheel_r + self.pivot_x * math.sin(p) - self.pivot_z * math.cos(p)) / self.leg
        c = clampf(c, -1.0, 1.0)
        q = -self.side * p + math.acos(c) - self.phi0     # leg * cos(phi + side * p) = c * leg
        return clampf(math.degrees(q), 0.0, STAND_MAX_DEG)

    def mirrored(self) -> "StandGeometry":
        """The same leg mounted mirrored on the other side of the axle (the default front stand)."""
        return StandGeometry(pivot_x=-self.pivot_x, pivot_z=self.pivot_z, leg=self.leg, phi0=self.phi0,
                             foot_r=self.foot_r, wheel_r=self.wheel_r, side=-self.side, kind=self.kind,
                             q_down=self.q_down, max_deg=self.max_deg)

    def pitch_on_stand_deg(self, q_deg: float) -> float:
        """Body pitch at which a stand held at q_deg carries the body: rear leaning back (<= 0), front leaning
        forward (>= 0); +-90 if the foot never reaches the floor."""
        q = math.radians(q_deg)
        far, near = (math.pi / 2) * (1 if self.side > 0 else -1), math.radians(10.0) * (-1 if self.side > 0 else 1)
        if self.foot_height(q, far) > 0:     # foot never reaches the floor
            return math.degrees(far)
        for _ in range(40):
            mid = 0.5 * (far + near)
            if self.foot_height(q, mid) > 0:
                near = mid
            else:
                far = mid
        return math.degrees(0.5 * (far + near))


def rest_pitch_deg(rest_deg: float) -> float:
    """stand_rest_deg is measured between the body axis and the ground: 90 = upright -> pitch 0."""
    return -(90.0 - clampf(rest_deg, 1.0, 60.0))


def front_rest_pitch_deg(rest_deg: float) -> float:
    """front_rest_deg (from the ground, leaning forward onto the front stand) -> body pitch >= 0, 30..60 deg."""
    return 90.0 - clampf(rest_deg, FRONT_REST_MIN_DEG, 60.0)


# ------------------------------------------------------------------ IO
@dataclass
class Obs:
    t: float = 0.0              # s since the skill started
    pitch: float = 0.0          # deg (+ forward)
    pitch_rate: float = 0.0     # deg/s
    yaw_rate: float = 0.0       # deg/s
    v_wheel: float = 0.0        # mm/s measured mean wheel speed
    stand: float = 0.0          # deg measured / estimated
    stand_cmd: float = 0.0      # deg currently commanded
    rest_deg: float = 45.0      # param stand_rest_deg
    pitch_trim: float = 0.0     # param pitch_trim_deg
    fall_angle: float = 40.0    # param fall_angle_deg
    stand_speed: float = 120.0  # param stand_speed_dps
    accel_x: float = 0.0        # g
    accel_z: float = 1.0        # g
    arg: float = 0.0            # skill argument (cdeg for turns, mm for drive_straight)
    dt: float = 0.005
    has_front: bool = False     # front kickstand fitted and enabled (param front_stand_enable)
    front: float = 0.0          # deg measured / estimated front stand angle
    front_cmd: float = 0.0      # deg currently commanded
    front_rest_deg: float = 50.0  # param front_rest_deg


@dataclass
class Action:
    wheels: int = W_OFF
    trim: float = 0.0           # deg, W_BALANCE target offset
    accel: float = 0.0          # m/s², W_ACCEL
    speed: float = 0.0          # mm/s, W_SPEED
    speed_limit: float = 0.0    # mm/s cap for W_ACCEL / W_SPEED (0 = param max_speed_mm_s)
    cmd_v: float = 0.0          # mm/s, W_BALANCE speed setpoint (motion skills)
    cmd_w: float = 0.0          # mrad/s, yaw setpoint (any wheel mode with a differential)
    stand: Optional[float] = None    # deg target, None = leave to the stand manager
    stand_rate: float = 0.0     # deg/s slew (0 = param stand_speed_dps)
    front: Optional[float] = None    # deg front stand target, None = leave to the stand manager
    front_rate: float = 0.0     # deg/s slew (0 = param stand_speed_dps)
    reset_balance: bool = False # reset the balance controller this tick (wheels just took over)
    phase: int = PH_NONE
    status: int = RUNNING


# ------------------------------------------------------------------ built-in controllers
# Tuning constants a `kind: gains` package may override for the built-in with its id (firmware skills::Tuning).
TUNABLE = ("STAND_FAST_DPS", "GETUP_TIMEOUT_S", "GETUP_SETTLE_S", "GETUP_SETTLE_MAX_S", "GETUP_SETTLE_RATE_DPS", "GETUP_HANDOVER_DEG", "GETUP_PUSH_STALL_S", "GETUP_OK_DEG", "GETUP_OK_RATE_DPS", "GETUP_OK_S", "GETUP_STOWED_DEG", "SWING_ACCEL", "SWING_CATCH_DEG", "SWING_MAX_DEG", "SWING_TIMEOUT_S", "SWING_SPEED_LIMIT", "SWING_BALANCE_SPEED_LIMIT", "CATCH_FAST_MAX_ALPHA", "CATCH_SLOW_DPS", "REST_TOUCH_DEG", "REST_LEAN_DEG", "REST_LEAN_S", "REST_TIMEOUT_S", "REST_OK_DEG", "REST_OK_RATE_DPS", "REST_OK_S", "CATCH_TIMEOUT_S", "CATCH_HOLD_S", "CATCH_OK_DEG", "TURN_RATE", "TURN_GAIN", "DRIVE_SPEED", "DRIVE_GAIN", "STAND_MAX_DEG", "FRONT_STAND_MAX_DEG", "FRONT_HANDOVER_DEG", "FRONT_STALL_SWING")


class Skill:
    skill_id = SK_NONE
    name = "none"
    source = "builtin"

    def __init__(self, geom: StandGeometry, fgeom: Optional[StandGeometry] = None):
        self.geom = geom
        self.fgeom = fgeom if fgeom is not None else geom.mirrored()   # front stand (used when Obs.has_front)
        self.overrides: Dict[str, float] = {}

    def k(self, name: str) -> float:
        """Tuning constant: the package override, else the module value (training may patch the module)."""
        v = self.overrides.get(name)
        return globals()[name] if v is None else v

    def tune(self, values: Dict[str, float]) -> None:
        bad = [n for n in values if n not in TUNABLE]
        if bad:
            raise ValueError(f"unknown tuning constants {bad} (see skill_runtime.TUNABLE)")
        self.overrides = {str(n): float(v) for n, v in values.items()}

    def start(self, o: Obs) -> None:
        pass

    def step(self, o: Obs) -> Action:
        return Action(status=DONE)


class GetUp(Skill):
    """detect (stand to the floor, wait still) -> stand_push (stand lifts the body, wheels free) -> balance
    (PD loop takes over, stand stows fast) -> done.  Face down on the nose bumper (~47°): swing_up = forward
    wheel throw at SWING_ACCEL until the tilt is < SWING_CATCH_DEG, then balance; nose + guard (> SWING_MAX_DEG,
    wheels in the air) fails at once so the supervisor ends in FALLEN and waits for a human.
    With a front stand (Obs.has_front) face down is stand_push with the front leg instead (wheels free) up to
    FRONT_HANDOVER_DEG, then balance; a stalled push with the wheels on the floor finishes with the wheel throw."""
    skill_id, name = SK_GET_UP, "get_up"

    def start(self, o: Obs) -> None:
        self.phase = PH_DETECT
        self.still_t = 0.0
        self.phase_t = 0.0
        self.ok_t = 0.0
        self.stall_t = 0.0
        self.q = o.stand
        self.face_down = o.pitch - o.pitch_trim > o.fall_angle * 0.5
        self.front = self.face_down and o.has_front and self.fgeom is not None
        self.thrown = False
        self.stow = False
        # flat on its back with the leg already out (a fall that went over it): fold it first, then push from zero
        self.reseat = (not self.face_down) and self.geom.kind != TAIL and o.pitch < -GETUP_RESEAT_DEG and \
            o.stand_cmd > GETUP_RESEAT_STAND_DEG

    def _goto(self, ph):
        self.phase, self.phase_t = ph, 0.0

    def step(self, o: Obs) -> Action:
        a = Action(phase=self.phase)
        self.phase_t += o.dt
        tilt = o.pitch - o.pitch_trim
        if o.t > self.k("GETUP_TIMEOUT_S"):
            a.status = FAILED
            return a
        tail = self.geom.kind == TAIL
        if self.phase == PH_DETECT:
            a.wheels = W_OFF
            if self.face_down:
                a.stand = 0.0
            elif tail:  # tail: down if its path is clear (parked or upright), else leave it where it is
                a.stand = self.geom.q_touch_deg(0.0) if self.geom.tail_clear(o.pitch) else o.stand_cmd
            else:  # stand at least down to the floor at the current lean (props the body, no lift yet)
                a.stand = max(o.stand_cmd, self.geom.q_touch_deg(min(o.pitch, 0.0)))
            if self.front:  # front leg down to the floor at the current lean (props the nose, no lift yet)
                a.front = max(o.front_cmd, self.fgeom.q_touch_deg(max(o.pitch, 0.0)))
            if self.reseat:
                a.stand, a.stand_rate = 0.0, self.k("STAND_FAST_DPS")
                if o.stand < GETUP_RESEAT_STAND_DEG:
                    self.reseat = False
                    self.phase_t = 0.0
                a.phase = self.phase
                return a
            self.still_t = self.still_t + o.dt if abs(o.pitch_rate) < self.k("GETUP_SETTLE_RATE_DPS") else 0.0
            parked = tail and -(TAIL_HANDOVER_DEG - self.geom.park_pitch_deg()) < tilt <= 0.0
            if abs(tilt) < self.k("GETUP_HANDOVER_DEG") or parked:   # already (held) upright, or parked on the tail
                self._goto(PH_BALANCE)
                a.reset_balance = True
            elif tail and not self.face_down and \
                    (self.still_t >= self.k("GETUP_SETTLE_S") or self.phase_t > self.k("GETUP_SETTLE_MAX_S")):
                a.status = FAILED                                 # on its back: a tail cannot push the body up
            elif self.still_t >= self.k("GETUP_SETTLE_S") or self.phase_t > self.k("GETUP_SETTLE_MAX_S"):
                self._goto(PH_STAND_PUSH if (self.front or not self.face_down) else PH_SWING_UP)
                if self.phase == PH_SWING_UP:
                    self.thrown = True
        elif self.phase == PH_STAND_PUSH and self.front:      # face down: the front leg levers the body up
            a.wheels, a.stand, a.front = W_OFF, 0.0, self.k("FRONT_STAND_MAX_DEG")
            if tilt < self.k("FRONT_HANDOVER_DEG"):
                self._goto(PH_BALANCE)
                a.reset_balance = True
            elif o.front >= self.k("FRONT_STAND_MAX_DEG") - 3.0:
                self.stall_t += o.dt
                if self.stall_t > self.k("GETUP_PUSH_STALL_S"):
                    if self.k("FRONT_STALL_SWING") > 0.5 and tilt < self.k("SWING_MAX_DEG"):   # wheels down: throw
                        self._goto(PH_SWING_UP)
                        self.thrown = True
                    else:
                        a.status = FAILED
            else:
                self.stall_t = 0.0
        elif self.phase == PH_STAND_PUSH:
            a.wheels = W_OFF
            a.stand = self.k("STAND_MAX_DEG")
            if tilt > -self.k("GETUP_HANDOVER_DEG"):
                self._goto(PH_BALANCE)
                a.reset_balance = True
            elif o.stand >= self.k("STAND_MAX_DEG") - 3.0:
                self.stall_t += o.dt
                if self.stall_t > self.k("GETUP_PUSH_STALL_S"):
                    a.status = FAILED
            else:
                self.stall_t = 0.0
        elif self.phase == PH_SWING_UP:
            a.stand = 0.0
            a.wheels, a.accel, a.speed_limit = W_ACCEL, self.k("SWING_ACCEL"), self.k("SWING_SPEED_LIMIT")
            if self.front:   # fold the front leg away while the wheels throw the body up
                a.front, a.front_rate = 0.0, self.k("STAND_FAST_DPS")
            if tilt > self.k("SWING_MAX_DEG"):
                a.wheels, a.accel = W_OFF, 0.0
                a.status = FAILED
            elif tilt < self.k("SWING_CATCH_DEG"):
                self._goto(PH_BALANCE)
                a.reset_balance = True
            elif self.phase_t > self.k("SWING_TIMEOUT_S"):
                a.status = FAILED
        if self.phase == PH_BALANCE:
            a.wheels = W_BALANCE
            a.speed_limit = self.k("SWING_BALANCE_SPEED_LIMIT") if self.thrown else 0.0  # throw hands over at speed
            a.stand = 0.0
            a.stand_rate = self.k("STAND_FAST_DPS")
            if tail and not self.stow:      # the tail stays down until the body is nearly upright (it catches a
                self.stow = tilt > -TAIL_STOW_DEG or not self.geom.tail_clear(o.pitch)   # failed start again)
                if not self.stow:
                    a.stand = self.geom.q_touch_deg(0.0)
            if o.has_front:
                a.front, a.front_rate = 0.0, self.k("STAND_FAST_DPS")
            if abs(tilt) > o.fall_angle and self.phase_t > 0.05:
                a.status = FAILED
            ok = abs(tilt) < self.k("GETUP_OK_DEG") and abs(o.pitch_rate) < self.k("GETUP_OK_RATE_DPS") and \
                o.stand < self.k("GETUP_STOWED_DEG") and (not o.has_front or o.front < self.k("GETUP_STOWED_DEG"))
            self.ok_t = self.ok_t + o.dt if ok else 0.0
            if self.ok_t >= self.k("GETUP_OK_S"):
                a.status = DONE
        a.phase = self.phase
        return a


class RestDown(Skill):
    """lower: stand to the touch angle while balancing, then lean back (trim) until the foot carries the body,
    wheels held -> settle: wheels free, stand lowers the body to the rest angle at stand_speed -> done."""
    skill_id, name = SK_REST_DOWN, "rest_down"

    def start(self, o: Obs) -> None:
        self.stage = 0
        self.stage_t = 0.0
        self.ok_t = 0.0
        self.tail = self.geom.kind == TAIL
        self.touch = -self.geom.park_pitch_deg() if self.tail else self.k("REST_TOUCH_DEG")
        self.q_touch = self.geom.q_touch_deg(-self.touch)

    def step(self, o: Obs) -> Action:
        a = Action()
        self.stage_t += o.dt
        tilt = o.pitch - o.pitch_trim
        target = self.geom.rest_pitch(o.rest_deg)
        ok_deg = TAIL_OK_DEG if self.tail else self.k("REST_OK_DEG")
        if tilt > o.fall_angle:          # fell forward: let the supervisor catch / report it
            a.status = FAILED
            return a
        if o.t > self.k("REST_TIMEOUT_S"):
            a.status = DONE if abs(o.pitch - target) < 3 * ok_deg else FAILED
            return a
        if self.stage == 0:                                   # stand out to the touch angle, keep balancing
            a.phase, a.wheels, a.stand = PH_LOWER, W_BALANCE, self.q_touch
            if o.stand >= self.q_touch - 2.0:
                self.stage, self.stage_t = 1, 0.0
        elif self.stage == 1:                                 # lean back on the balance loop
            a.phase, a.wheels, a.stand = PH_LOWER, W_BALANCE, self.q_touch
            a.trim = -self.k("REST_LEAN_DEG") * min(1.0, self.stage_t / self.k("REST_LEAN_S"))
            # tail: hand over early in the lean, while the base has barely moved (later the loop swings back upright)
            # ... and only while the body is really tipping back: let go leaning back but swinging forward and it
            # comes upright again and falls on its face
            lean = tilt < -(TAIL_LEAN_FRAC if self.tail else 0.6) * self.k("REST_LEAN_DEG")
            if (lean and (not self.tail or o.pitch_rate < -TAIL_LEAN_RATE_DPS)) or \
                    self.stage_t > 2 * self.k("REST_LEAN_S"):
                self.stage, self.stage_t = 2, 0.0
        elif self.stage == 2:                                 # wheels hold: body tips back onto the foot
            # swing leg: wheels hold. tail: wheels free, so the body settles onto the foot instead of being thrown at it
            a.phase, a.wheels, a.stand = PH_LOWER, (W_OFF if self.tail else W_HOLD), self.q_touch
            if tilt < -(self.touch - 1.5) or self.stage_t > 1.5:
                self.stage, self.stage_t = 3, 0.0
            elif self.tail and tilt > TAIL_RETRY_DEG:         # it came back up instead: balance again and lean once more
                self.stage, self.stage_t = 1, 0.0
                a.wheels, a.reset_balance = W_BALANCE, True
        else:                                                 # settle: lower to the rest angle, wheels free
            a.phase, a.wheels = PH_SETTLE, W_OFF
            a.stand = self.geom.q_touch_deg(target)
            braking = self.tail and self.stage_t < TAIL_BRAKE_S   # tail: wheels held while the body settles on the foot
            if braking:
                a.wheels = W_HOLD
            ok = abs(o.pitch - target) < ok_deg and abs(o.pitch_rate) < self.k("REST_OK_RATE_DPS") \
                and abs(o.stand - a.stand) < 2.0 and not braking
            self.ok_t = self.ok_t + o.dt if ok else 0.0
            if self.ok_t >= self.k("REST_OK_S"):
                a.status = DONE
        return a


class Catch(Skill):
    """Started by the supervisor on a fall: stand out at full speed to the rest angle, wheels held for a moment,
    then free; done once the body rests on the stand, failed if it ended up elsewhere (face down).
    A forward fall with a front stand (Obs.has_front) is caught by the front leg, mirrored."""
    skill_id, name = SK_CATCH, "catch"

    def start(self, o: Obs) -> None:
        self.ok_t = 0.0
        self.back = o.pitch < 0
        self.front = (not self.back) and o.has_front and self.fgeom is not None

    def _tail_step(self, o: Obs) -> Action:
        """Tail: it only helps if it gets down before the body passes the park lean (a slow tip back, an aborted
        get-up). Past that the foot would sweep into the floor, so it stays where it is and the catch fails."""
        target = self.geom.park_pitch_deg()
        q_down = self.geom.q_touch_deg(0.0)
        a = Action(phase=PH_CATCH, stand_rate=self.k("STAND_FAST_DPS"))
        if not self.back:
            a.stand = 0.0
        elif self.geom.tail_clear(o.pitch):
            a.stand = q_down
        else:
            a.stand = o.stand_cmd
        a.wheels = W_HOLD if (o.t < self.k("CATCH_HOLD_S") and self.back) else W_OFF
        if o.t > self.k("CATCH_HOLD_S"):
            a.phase = PH_SETTLE
        on_stand = o.pitch < 0 and abs(o.pitch - target) < TAIL_OK_DEG and o.stand > q_down - 5.0
        still = abs(o.pitch_rate) < self.k("REST_OK_RATE_DPS")
        self.ok_t = self.ok_t + o.dt if (still and o.t > 0.2) else 0.0
        if self.ok_t >= self.k("REST_OK_S") or o.t > self.k("CATCH_TIMEOUT_S"):
            a.status = DONE if on_stand else FAILED
        return a

    def step(self, o: Obs) -> Action:
        if self.geom.kind == TAIL:
            return self._tail_step(o)
        target = rest_pitch_deg(o.rest_deg)
        q_target = self.geom.q_touch_deg(target)
        q_cap = min(q_target, self.geom.q_touch_deg(rest_pitch_deg(self.k("CATCH_FAST_MAX_ALPHA"))))
        if not self.back:                  # forward fall: the rear stand can't help and would lever the nose up
            a = Action(phase=PH_CATCH, stand=0.0, stand_rate=self.k("STAND_FAST_DPS"))
        elif o.stand_cmd < q_cap - 0.5:    # fast out to the capped angle, then slowly to the rest angle
            a = Action(phase=PH_CATCH, stand=q_cap, stand_rate=self.k("STAND_FAST_DPS"))
        else:
            a = Action(phase=PH_CATCH, stand=q_target, stand_rate=self.k("CATCH_SLOW_DPS"))
        ftarget = 0.0
        if self.front:     # forward fall: the front stand catches it (fast to the alpha-45 angle, then slowly)
            ftarget = front_rest_pitch_deg(o.front_rest_deg)
            qf = self.fgeom.q_touch_deg(ftarget)
            qf_cap = min(qf, self.fgeom.q_touch_deg(front_rest_pitch_deg(self.k("CATCH_FAST_MAX_ALPHA"))))
            if o.front_cmd < qf_cap - 0.5:
                a.front, a.front_rate = qf_cap, self.k("STAND_FAST_DPS")
            else:
                a.front, a.front_rate = qf, self.k("CATCH_SLOW_DPS")
        elif o.has_front:  # backward (or no front catch): the front leg stays folded
            a.front, a.front_rate = 0.0, self.k("STAND_FAST_DPS")
        a.wheels = W_HOLD if (o.t < self.k("CATCH_HOLD_S") and (self.back or self.front)) else W_OFF
        if o.t > self.k("CATCH_HOLD_S"):
            a.phase = PH_SETTLE
        on_stand = (o.pitch < 0 and abs(o.pitch - target) < self.k("CATCH_OK_DEG")) or \
            (self.front and o.pitch > 0 and abs(o.pitch - ftarget) < self.k("CATCH_OK_DEG"))
        still = abs(o.pitch_rate) < self.k("REST_OK_RATE_DPS")
        self.ok_t = self.ok_t + o.dt if (still and o.t > 0.2) else 0.0
        if self.ok_t >= self.k("REST_OK_S"):
            a.status = DONE if on_stand else FAILED
        elif o.t > self.k("CATCH_TIMEOUT_S"):
            a.status = DONE if on_stand else FAILED
        return a


class Turn(Skill):
    """Turn in place by `arg` cdeg (turn_left +, turn_right -, spin 360° by default) while balancing."""

    def __init__(self, geom, skill_id, fgeom=None):
        super().__init__(geom, fgeom)
        self.skill_id = skill_id
        self.name = SKILL_NAMES[skill_id]
        self.sign = -1.0 if skill_id == SK_TURN_RIGHT else 1.0

    def start(self, o: Obs) -> None:
        deg = abs(o.arg) / 100.0 if o.arg else (360.0 if self.skill_id == SK_SPIN else 90.0)
        self.goal = math.radians(deg)
        self.sign = -1.0 if self.skill_id == SK_TURN_RIGHT else 1.0
        if self.skill_id == SK_SPIN and o.arg < 0:
            self.sign = -1.0
        self.done = 0.0

    def step(self, o: Obs) -> Action:
        self.done += self.sign * math.radians(o.yaw_rate) * o.dt
        err = self.goal - self.done
        w = clampf(self.k("TURN_GAIN") * err, -self.k("TURN_RATE"), self.k("TURN_RATE"))
        a = Action(wheels=W_BALANCE, cmd_w=self.sign * w * 1000.0, phase=PH_BALANCE)
        if err < math.radians(2.0) or o.t > 3.0 + self.goal / self.k("TURN_RATE") * 2:
            a.status, a.cmd_w = DONE, 0.0
        return a


class DriveStraight(Skill):
    """Drive `arg` mm (default 500, negative = backwards) holding the heading, while balancing."""
    skill_id, name = SK_DRIVE_STRAIGHT, "drive_straight"

    def start(self, o: Obs) -> None:
        self.goal = (o.arg if o.arg else 500.0) / 1000.0
        self.dist = 0.0
        self.yaw = 0.0

    def step(self, o: Obs) -> Action:
        self.dist += o.v_wheel / 1000.0 * o.dt
        self.yaw += math.radians(o.yaw_rate) * o.dt
        err = self.goal - self.dist
        v = clampf(self.k("DRIVE_GAIN") * err, -self.k("DRIVE_SPEED"), self.k("DRIVE_SPEED"))
        a = Action(wheels=W_BALANCE, cmd_v=v * 1000.0, cmd_w=-3.0 * self.yaw * 1000.0, phase=PH_BALANCE)
        if abs(err) < 0.01 or o.t > 2.0 + abs(self.goal) / self.k("DRIVE_SPEED") * 3:
            a.status, a.cmd_v, a.cmd_w = DONE, 0.0, 0.0
        return a


# ------------------------------------------------------------------ learned / package skills
OBS_NAMES = ("pitch", "pitch_rate", "yaw_rate", "v_wheel", "stand", "stand_cmd", "t", "rest_pitch", "sin_pitch",
             "cos_pitch", "target", "progress", "accel_x", "accel_z")
ACT_NAMES = ("wheel_accel", "wheel_speed", "balance_trim", "yaw_rate", "stand", "stand_rate", "done", "cmd_v")


def obs_vector(o: Obs, names, progress: float = 0.0) -> List[float]:
    p = math.radians(o.pitch)
    val = {"pitch": p, "pitch_rate": math.radians(o.pitch_rate), "yaw_rate": math.radians(o.yaw_rate),
           "v_wheel": o.v_wheel / 1000.0, "stand": math.radians(o.stand), "stand_cmd": math.radians(o.stand_cmd),
           "t": o.t, "rest_pitch": math.radians(rest_pitch_deg(o.rest_deg)), "sin_pitch": math.sin(p),
           "cos_pitch": math.cos(p), "target": o.arg, "progress": progress, "accel_x": o.accel_x,
           "accel_z": o.accel_z}
    return [float(val[n]) for n in names]


def _act(x: str) -> Callable[[float], float]:
    return {"tanh": math.tanh, "relu": lambda v: v if v > 0 else 0.0, "linear": lambda v: v,
            "none": lambda v: v}[x]


class PolicyNet:
    """mlp / linear: y = act_offset + act_scale * f_n(...f_1((x - mean) / std))."""

    def __init__(self, pj: dict):
        self.mean = [float(v) for v in pj.get("obs_mean") or [0.0] * len(pj["obs"])]
        self.std = [float(v) if float(v) > 1e-9 else 1.0 for v in pj.get("obs_std") or [1.0] * len(pj["obs"])]
        if pj["kind"] == "linear":
            layers = [{"W": pj["W"], "b": pj["b"], "act": pj.get("out_act", "linear")}]
        else:
            layers = pj["layers"]
        self.layers = [([[float(w) for w in row] for row in L["W"]], [float(b) for b in L["b"]], _act(L.get("act", "tanh")))
                       for L in layers]
        n_act = len(pj["act"])
        self.scale = [float(v) for v in pj.get("act_scale") or [1.0] * n_act]
        self.offset = [float(v) for v in pj.get("act_offset") or [0.0] * n_act]
        n_in = len(pj["obs"])
        for W, b, _ in self.layers:              # shape check: W is [out][in]
            if any(len(row) != n_in for row in W) or len(b) != len(W):
                raise ValueError("policy layer shape mismatch")
            n_in = len(W)
        if n_in != n_act:
            raise ValueError("policy output size != len(act)")

    def __call__(self, x: List[float]) -> List[float]:
        h = [(v - m) / s for v, m, s in zip(x, self.mean, self.std)]
        for W, b, f in self.layers:
            h = [f(sum(w * v for w, v in zip(row, h)) + bb) for row, bb in zip(W, b)]
        return [o + s * v for v, s, o in zip(h, self.scale, self.offset)]


class Sequence:
    """sequence: keyframes [{t, v: [...]}] over `act`, linear (or step) interpolation, holds the last frame."""

    def __init__(self, pj: dict):
        self.frames = sorted(((float(k["t"]), [float(v) for v in k["v"]]) for k in pj["keyframes"]), key=lambda f: f[0])
        self.step_interp = pj.get("interp", "linear") == "step"
        if any(len(v) != len(pj["act"]) for _, v in self.frames) or not self.frames:
            raise ValueError("sequence keyframe size != len(act)")

    def __call__(self, t: float) -> List[float]:
        fr = self.frames
        if t <= fr[0][0]:
            return list(fr[0][1])
        for (t0, v0), (t1, v1) in zip(fr, fr[1:]):
            if t < t1:
                if self.step_interp or t1 <= t0:
                    return list(v0)
                u = (t - t0) / (t1 - t0)
                return [a + (b - a) * u for a, b in zip(v0, v1)]
        return list(fr[-1][1])


def builtin_for(skill_id: int, geom: StandGeometry, fgeom: Optional[StandGeometry] = None) -> Optional[Skill]:
    """A fresh built-in controller for skill_id (None if there is none)."""
    if skill_id == SK_GET_UP:
        return GetUp(geom, fgeom)
    if skill_id == SK_REST_DOWN:
        return RestDown(geom, fgeom)
    if skill_id == SK_CATCH:
        return Catch(geom, fgeom)
    if skill_id in (SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN):
        return Turn(geom, skill_id, fgeom)
    if skill_id == SK_DRIVE_STRAIGHT:
        return DriveStraight(geom, fgeom)
    return None


class PackageSkill(Skill):
    """A skill from robots/<id>/skills/<name>/. Termination is shared with the built-in of the same id:
    get_up succeeds like GetUp's balance phase, rest_down like RestDown's settle, motion skills on `done`
    or their timeout; any skill ends at skill.yaml `timeout_s` (default 8 s)."""
    source = "package"

    def __init__(self, geom, meta: dict, pj: dict, fgeom: Optional[StandGeometry] = None):
        super().__init__(geom, fgeom)
        self.skill_id = int(meta["id"])
        self.name = str(meta.get("name", f"skill{self.skill_id}"))
        self.version = str(meta.get("version", "0"))
        self.kind = pj.get("kind", meta.get("kind"))
        self.obs_names = list(pj.get("obs") or meta.get("obs") or [])
        self.act_names = list(pj.get("act") or meta.get("act") or [])
        self.timeout = float(meta.get("timeout_s", pj.get("timeout_s", 8.0)))
        bad = [n for n in self.obs_names if n not in OBS_NAMES] + [n for n in self.act_names if n not in ACT_NAMES]
        if bad:
            raise ValueError(f"unknown obs/act names {bad}")
        self.gains: Dict[str, float] = {}
        if self.kind in ("mlp", "linear"):
            self.net = PolicyNet(pj)
        elif self.kind == "sequence":
            self.seq = Sequence(pj)
        elif self.kind == "gains":
            self.gains = {str(k): float(v) for k, v in pj["gains"].items()}
        else:
            raise ValueError(f"unknown policy kind {self.kind!r}")
        self.inner: Optional[Skill] = None
        if self.kind == "gains" and self.skill_id != SK_BALANCE:   # tuned built-in
            self.inner = builtin_for(self.skill_id, geom, self.fgeom)
            if self.inner is None:
                raise ValueError(f"kind gains: no built-in controller for skill id {self.skill_id}")
            self.inner.tune(self.gains)

    def start(self, o: Obs) -> None:
        self.ok_t = 0.0
        self.progress = 0.0
        if self.inner is not None:
            self.inner.start(o)

    def step(self, o: Obs) -> Action:
        if self.inner is not None:
            return self.inner.step(o)
        a = Action(phase=PH_BALANCE)
        if self.kind == "gains":       # balance gains: applied by the control loop while BALANCING
            a.wheels, a.status = W_BALANCE, DONE
            return a
        if self.skill_id in (SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN):
            self.progress += math.radians(o.yaw_rate) * o.dt
        elif self.skill_id == SK_DRIVE_STRAIGHT:
            self.progress += o.v_wheel / 1000.0 * o.dt
        y = self.net(obs_vector(o, self.obs_names, self.progress)) if self.kind != "sequence" else self.seq(o.t)
        act = dict(zip(self.act_names, y))
        if "wheel_accel" in act:
            a.wheels, a.accel = W_ACCEL, act["wheel_accel"]
        elif "wheel_speed" in act:
            a.wheels, a.speed = W_SPEED, act["wheel_speed"] * 1000.0
        elif "balance_trim" in act or "cmd_v" in act:
            a.wheels, a.trim = W_BALANCE, act.get("balance_trim", 0.0)
            a.cmd_v = act.get("cmd_v", 0.0) * 1000.0
        else:
            a.wheels = W_OFF
        if "yaw_rate" in act:
            a.cmd_w = act["yaw_rate"] * 1000.0
        if "stand" in act:
            a.stand = clampf(math.degrees(act["stand"]), 0.0, STAND_MAX_DEG)
        if "stand_rate" in act:
            a.stand_rate = max(1.0, math.degrees(abs(act["stand_rate"])))
        tilt = o.pitch - o.pitch_trim
        a.phase = PH_STAND_PUSH if abs(tilt) > 15 else PH_BALANCE
        if self.skill_id == SK_GET_UP:
            ok = abs(tilt) < GETUP_OK_DEG and abs(o.pitch_rate) < GETUP_OK_RATE_DPS and o.stand < GETUP_STOWED_DEG \
                and (not o.has_front or o.front < GETUP_STOWED_DEG)
            self.ok_t = self.ok_t + o.dt if ok else 0.0
            if self.ok_t >= GETUP_OK_S:
                a.status = DONE
        elif self.skill_id == SK_REST_DOWN:
            a.phase = PH_LOWER if tilt > -REST_TOUCH_DEG else PH_SETTLE
            ok = abs(o.pitch - rest_pitch_deg(o.rest_deg)) < REST_OK_DEG and abs(o.pitch_rate) < REST_OK_RATE_DPS
            self.ok_t = self.ok_t + o.dt if ok else 0.0
            if self.ok_t >= REST_OK_S:
                a.status = DONE
        if act.get("done", 0.0) > 0.5:
            a.status = DONE
        if o.t > self.timeout and a.status == RUNNING:
            a.status = FAILED if self.skill_id in (SK_GET_UP, SK_REST_DOWN, SK_CATCH) else DONE
        return a


def load_package_skills(skills_dir: str, geom: StandGeometry, log: Optional[Callable[[str], None]] = None,
                        fgeom: Optional[StandGeometry] = None) -> Dict[int, PackageSkill]:
    """Promoted skills from <skills_dir>/index.yaml (or every <name>/skill.yaml with status: promoted)."""
    out: Dict[int, PackageSkill] = {}
    if not skills_dir or not os.path.isdir(skills_dir):
        return out
    try:
        import yaml  # type: ignore
    except ImportError:
        return out
    names: List[str] = []
    idx = os.path.join(skills_dir, "index.yaml")
    if os.path.isfile(idx):
        data = yaml.safe_load(open(idx)) or {}
        for e in data.get("skills") or []:
            names.append(e["name"] if isinstance(e, dict) else str(e))
    else:
        names = sorted(n for n in os.listdir(skills_dir) if os.path.isfile(os.path.join(skills_dir, n, "skill.yaml")))
    for n in names:
        d = os.path.join(skills_dir, n)
        try:
            meta = yaml.safe_load(open(os.path.join(d, "skill.yaml"))) or {}
            if not os.path.isfile(idx) and meta.get("status", "promoted") != "promoted":
                continue
            pj = json.load(open(os.path.join(d, "policy.json")))
            sk = PackageSkill(geom, meta, pj, fgeom)
            out[sk.skill_id] = sk
        except Exception as e:  # a broken package must never take the robot down: built-in stays
            if log:
                log(f"skill {n}: not loaded ({type(e).__name__}: {e})")
    return out


# ------------------------------------------------------------------ runtime
class SkillRuntime:
    """Owns the active skill. The control loop calls start()/stop() when the supervisor's requested skill
    changes, step() every tick, and reads `status` / `action`."""

    def __init__(self, geom: Optional[StandGeometry] = None, skills_dir: Optional[str] = None,
                 log: Optional[Callable[[str], None]] = None, front_geom: Optional[StandGeometry] = None):
        self.geom = geom or StandGeometry()
        self.fgeom = front_geom or self.geom.mirrored()   # front stand; used when Obs.has_front
        g, f = self.geom, self.fgeom
        self.builtin: Dict[int, Skill] = {
            SK_GET_UP: GetUp(g, f), SK_REST_DOWN: RestDown(g, f), SK_CATCH: Catch(g, f),
            SK_TURN_LEFT: Turn(g, SK_TURN_LEFT, f), SK_TURN_RIGHT: Turn(g, SK_TURN_RIGHT, f),
            SK_SPIN: Turn(g, SK_SPIN, f), SK_DRIVE_STRAIGHT: DriveStraight(g, f)}
        self.packages = load_package_skills(skills_dir, self.geom, log, self.fgeom) if skills_dir else {}
        self.active: Optional[Skill] = None
        self.active_id = SK_NONE
        self.t = 0.0
        self.action = Action()
        self.status = RUNNING

    def known(self, skill_id: int) -> bool:
        return skill_id in self.builtin or skill_id in self.packages or skill_id == SK_BALANCE

    def skill(self, skill_id: int) -> Optional[Skill]:
        return self.packages.get(skill_id) or self.builtin.get(skill_id)

    def balance_gains(self) -> Dict[str, float]:
        """Gains of a promoted `balance` package (kind gains), applied while BALANCING."""
        sk = self.packages.get(SK_BALANCE)
        return dict(sk.gains) if sk is not None else {}

    def start(self, skill_id: int, o: Obs) -> bool:
        sk = self.skill(skill_id)
        if sk is None:
            self.stop()
            return False
        self.active, self.active_id, self.t, self.status = sk, skill_id, 0.0, RUNNING
        o.t = 0.0
        sk.start(o)
        return True

    def stop(self) -> None:
        self.active, self.active_id, self.t, self.status = None, SK_NONE, 0.0, RUNNING
        self.action = Action()

    def step(self, o: Obs) -> Action:
        if self.active is None:
            self.action = Action()
            return self.action
        o.t = self.t
        self.action = self.active.step(o)
        self.status = self.action.status
        self.t += o.dt
        return self.action

    def listing(self) -> List[dict]:
        out = []
        for sid in sorted(set(self.builtin) | set(self.packages) | {SK_BALANCE}):
            sk = self.skill(sid)
            out.append({"id": sid, "name": SKILL_NAMES.get(sid, getattr(sk, "name", f"skill{sid}")),
                        "source": getattr(sk, "source", "builtin") if sk else "builtin",
                        "version": getattr(sk, "version", None)})
        return out


class StandManager:
    """Where the kickstands go when no skill drives them (firmware lib/skills StandManager)."""

    def __init__(self, geom: StandGeometry, front_geom: Optional[StandGeometry] = None):
        self.geom = geom
        self.fgeom = front_geom
        self.trim = 0.0      # RESTING closed-loop correction, deg
        self.ftrim = 0.0     # ... of the front stand

    def target(self, state: int, override: int, override_rest: float, o: Obs, prev: float) -> float:
        """Rear stand. state: supervisor state; override: STAND mode (0 stow, 1 deploy, 2 auto). Returns deg."""
        if self.geom.kind == TAIL:
            # Tail: down when resting / ESTOP / asked to deploy, but only while its path is clear; stowed while
            # balancing; otherwise it stays where it is (never driven into the floor under a lying robot).
            self.trim = 0.0
            q_down = self.geom.q_touch_deg(0.0)
            clear = self.geom.tail_clear(o.pitch)
            if state in (5, 10):
                return q_down if clear else prev
            if override == 0:
                return 0.0
            if override == 1:
                return q_down if clear else prev
            if state in (2, 3, 6):
                return 0.0
            return prev
        rest = override_rest if override_rest > 0 else o.rest_deg
        q_rest = self.geom.q_touch_deg(rest_pitch_deg(rest))
        tilt = o.pitch - o.pitch_trim
        if state == 5:                                    # ESTOP: deployed is the safe state
            if o.has_front and tilt > o.fall_angle:       # face down: the front stand props it, rear stays out
                return prev
            return max(prev, q_rest) if prev > q_rest else q_rest
        if state == 10 and o.has_front and o.pitch > 0:   # resting on the front stand
            self.trim = 0.0
            return 0.0
        if state == 10:                                   # RESTING: hold the rest angle on the IMU
            err = rest_pitch_deg(rest) - o.pitch           # body too low -> push more
            if abs(err) > 1.0:
                self.trim = clampf(self.trim + RESTING_TRIM_DPS * err * o.dt, -RESTING_TRIM_MAX_DEG,
                                   RESTING_TRIM_MAX_DEG)
            return clampf(q_rest + self.trim, 0.0, STAND_MAX_DEG)
        self.trim = 0.0
        if o.pitch - o.pitch_trim > o.fall_angle:          # face down: the rear stand would lever the nose up
            return 0.0
        if override == 0:
            return 0.0
        if override == 1:
            return q_rest
        if state in (4,):                                  # FALLEN (on its back): prop / stay out
            return q_rest
        if state == 1:                                    # IDLE: deploy when lying back, else leave it alone
            return q_rest if o.pitch - o.pitch_trim < -o.fall_angle else prev
        if state in (2, 3, 6):                            # ARMED_WAIT, BALANCING, WHEELS_TEST: stowed
            return 0.0
        return prev

    def front_target(self, state: int, override: int, override_rest: float, o: Obs, prev: float) -> float:
        """Front stand (mirror of target): deployed is the safe state face down (props the nose, phone off the
        floor), stowed while balancing, out of the way lying on the back. 0 without a front stand."""
        if self.fgeom is None or not o.has_front:
            self.ftrim = 0.0
            return 0.0
        rest = override_rest if override_rest > 0 else o.front_rest_deg
        fp = front_rest_pitch_deg(rest)
        q_rest = self.fgeom.q_touch_deg(fp)
        tilt = o.pitch - o.pitch_trim
        if state == 5:                                    # ESTOP
            if tilt < -o.fall_angle:                      # on its back: the rear stand props it
                return prev
            return max(prev, q_rest)
        if state == 10:                                   # RESTING
            if o.pitch <= 0:                              # ... on the rear stand
                self.ftrim = 0.0
                return 0.0
            err = o.pitch - fp                            # nose too low -> push further out
            if abs(err) > 1.0:
                self.ftrim = clampf(self.ftrim + RESTING_TRIM_DPS * err * o.dt, -RESTING_TRIM_MAX_DEG,
                                    RESTING_TRIM_MAX_DEG)
            return clampf(q_rest + self.ftrim, 0.0, STAND_MAX_DEG)
        self.ftrim = 0.0
        if tilt < -o.fall_angle:                          # on its back: the front leg would lever the rear down
            return 0.0
        if override == 0:
            return 0.0
        if override == 1:
            return q_rest
        if state in (1, 4) and tilt > o.fall_angle:       # IDLE / FALLEN face down: prop the nose
            return q_rest
        if state in (2, 3, 6):
            return 0.0
        return prev


# ------------------------------------------------------------------ firmware export
def policy_header(meta: dict, pj: dict, guard: Optional[str] = None) -> str:
    """Render one skill package as the C header lib/skills compiles in (float arrays, no heap)."""
    name = str(meta.get("name", "skill"))
    ident = "".join(c if c.isalnum() else "_" for c in name)
    g = guard or f"FLAMY_SKILL_{ident.upper()}_H"
    kind = pj.get("kind", meta.get("kind"))
    obs, act = list(pj.get("obs") or []), list(pj.get("act") or [])

    def cf(v):
        v = float(v)
        if math.isnan(v):
            return "NAN"
        t = f"{v:.9g}"
        return (t if any(c in t for c in ".e") else t + ".0") + "f"

    def arr(n, vals):
        body = ", ".join(cf(v) for v in vals)
        return f"static const float {ident}_{n}[] = {{{body}}};\n"

    def idx(names, table):
        return ", ".join(str(table.index(x)) for x in names)

    out = [f"// GENERATED from robots/flamy/skills/{name}/policy.json by skill_runtime.policy_header(). Do not edit.\n",
           f"#pragma once\n#include <math.h>\n#include \"skill_policy.h\"\n\n"]
    kinds = {"mlp": "POLICY_MLP", "linear": "POLICY_MLP", "sequence": "POLICY_SEQUENCE", "gains": "POLICY_GAINS"}
    if kind in ("mlp", "linear"):
        layers = ([{"W": pj["W"], "b": pj["b"], "act": pj.get("out_act", "linear")}] if kind == "linear"
                  else pj["layers"])
        acts = {"tanh": "ACT_TANH", "relu": "ACT_RELU", "linear": "ACT_LINEAR", "none": "ACT_LINEAR"}
        n_in = len(obs)
        sizes = []
        for i, L in enumerate(layers):
            flat = [w for row in L["W"] for w in row]
            out.append(arr(f"W{i}", flat))
            out.append(arr(f"b{i}", L["b"]))
            sizes.append((i, n_in, len(L["W"]), acts[L.get("act", "tanh")]))
            n_in = len(L["W"])
        out.append(arr("mean", pj.get("obs_mean") or [0.0] * len(obs)))
        out.append(arr("std", pj.get("obs_std") or [1.0] * len(obs)))
        out.append(arr("scale", pj.get("act_scale") or [1.0] * len(act)))
        out.append(arr("offset", pj.get("act_offset") or [0.0] * len(act)))
        out.append(f"static const skills::Layer {ident}_layers[] = {{\n" + "".join(
            f"  {{{ident}_W{i}, {ident}_b{i}, {ni}, {no}, skills::{a}}},\n" for i, ni, no, a in sizes) + "};\n")
    elif kind == "sequence":
        frames = sorted(pj["keyframes"], key=lambda k: float(k["t"]))
        out.append(arr("kf_t", [k["t"] for k in frames]))
        out.append(arr("kf_v", [v for k in frames for v in k["v"]]))
    elif kind == "gains":
        pass
    else:
        raise ValueError(f"unknown policy kind {kind!r}")
    out.append(f"static const uint8_t {ident}_obs[] = {{{idx(obs, OBS_NAMES) or '0'}}};\n")
    out.append(f"static const uint8_t {ident}_act[] = {{{idx(act, ACT_NAMES) or '0'}}};\n")
    gains = pj.get("gains") or {}
    gnames = ("kp_pitch", "ki_pitch", "kd_pitch", "kp_speed", "ki_speed")
    tuned = kind == "gains" and int(meta["id"]) != SK_BALANCE      # built-in tuning-constant overrides
    out.append(arr("gains", [float("nan")] * len(gnames) if tuned else [gains.get(k, float("nan")) for k in gnames]))
    if tuned:
        bad = [n for n in gains if n not in TUNABLE]
        if bad:
            raise ValueError(f"unknown tuning constants {bad} (see skill_runtime.TUNABLE)")
        names = sorted(gains)
        out.append(f"static const char* const {ident}_tune_names[] = {{" + ", ".join(f'"{n}"' for n in names) + "};\n")
        out.append(arr("tune_values", [gains[n] for n in names]))
    n_layers = len(pj.get("layers") or ([1] if kind == "linear" else []))
    n_frames = len(pj.get("keyframes") or [])
    lay = f"{ident}_layers" if kind in ("mlp", "linear") else "nullptr"
    mean = f"{ident}_mean" if kind in ("mlp", "linear") else "nullptr"
    std = f"{ident}_std" if kind in ("mlp", "linear") else "nullptr"
    scale = f"{ident}_scale" if kind in ("mlp", "linear") else "nullptr"
    off = f"{ident}_offset" if kind in ("mlp", "linear") else "nullptr"
    kft = f"{ident}_kf_t" if kind == "sequence" else "nullptr"
    kfv = f"{ident}_kf_v" if kind == "sequence" else "nullptr"
    out.append(
        f"static const skills::Policy {ident}_policy = {{\n"
        f"  {int(meta['id'])}, \"{name}\", skills::{kinds[kind]}, {cf(meta.get('timeout_s', 8.0))},\n"
        f"  {len(obs)}, {ident}_obs, {len(act)}, {ident}_act,\n"
        f"  {lay}, {n_layers if kind in ('mlp', 'linear') else 0}, {mean}, {std}, {scale}, {off},\n"
        f"  {kft}, {kfv}, {n_frames}, {1 if pj.get('interp') == 'step' else 0},\n"
        f"  {ident}_gains,\n"
        + (f"  {ident}_tune_names, {ident}_tune_values, {len(gains)},\n" if tuned else "  nullptr, nullptr, 0,\n")
        + "};\n")
    return "".join(out)
