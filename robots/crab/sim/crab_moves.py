"""Crab moves: short expressive motions ("emotes") the crab plays on command (SKILL ids 32-51).

Pure Python + math (no numpy, no MuJoCo) so it ports line by line to
robots/crab/firmware/lib/crab_moves (the C++ test replays reference vectors generated from this file).

A move is either
  * a POSE move: a body pose (x, y, z mm; roll, pitch, yaw deg) and per-leg foot offsets (mm, ground frame)
    as a function of time.  The planted feet stay where they are, the body moves over them; offset feet lift
    and gesture.  Every pose move is zero at t = 0 and at t = duration, so it starts and ends on the stance.
  * a GAIT move: a body twist (vx, vy m/s, w rad/s) fed to the walking gait (spin, side shuffle).

The robot plays moves only while standing (ACTIVE).  Frames: base_link, x forward, y left, z up;
roll + = right side down, pitch + = nose down, yaw + = turn left (CCW from above).

MoveRunner is the motion-layer part shared by the sim (crab_sim.CrabSim) and the firmware (crab::Motion):
  idle -> settle (gait stops, feet planted) -> run -> idle
  stop / DRIVE / a new move while a pose move runs -> return (0.4 s blend back to the stance) -> idle
  (a new move queued during return starts right after).  Gait moves stop at once (the gait finishes the step).
Events (for LOG lines): "move <name> start", "move <name> done", "move <name> stopped: <why>".
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

MOVE_FIRST, MOVE_LAST = 32, 51          # SKILL ids of the crab moves (robot.yaml `moves:`)
RETURN_S = 0.4                          # blend back to the stance after a stop
SETTLE_TIMEOUT_S = 3.0                  # gait must be standing still within this (else the move starts anyway)
LIN_ACCEL = 0.4                         # m/s^2, gait-move twist ramps (= the supervisor's LIN_ACCEL_MM_S2)
ANG_ACCEL = 3.0                         # rad/s^2
SPIN_DEFAULT_DEG = 360.0
SHUFFLE_V = 0.06                        # m/s
SHUFFLE_SEGS = ((SHUFFLE_V, 1.2), (-SHUFFLE_V, 2.4), (SHUFFLE_V, 1.2), (0.0, 0.6))

# id: (name, kind, duration_s)  kind "pose" | "gait".  Gait move durations are the nominal length.
MOVES = {
    32: ("hello", "pose", 3.6),
    33: ("nod_yes", "pose", 2.4),
    34: ("shake_no", "pose", 2.4),
    35: ("bow", "pose", 3.2),
    36: ("sway", "pose", 4.0),
    37: ("bounce", "pose", 3.0),
    38: ("hula", "pose", 4.0),
    39: ("shimmy", "pose", 2.5),
    40: ("scared", "pose", 3.0),
    41: ("stretch", "pose", 3.6),
    42: ("look_around", "pose", 4.4),
    43: ("tap", "pose", 3.2),
    44: ("clap", "pose", 3.6),
    45: ("victory", "pose", 3.0),
    46: ("spin", "gait", 9.0),
    47: ("shuffle", "gait", 5.4),
    48: ("sleepy", "pose", 5.5),
    49: ("shiver", "pose", 2.6),
    50: ("leg_wave", "pose", 4.2),
    51: ("stomp", "pose", 3.2),
}
MOVE_IDS = {v[0]: k for k, v in MOVES.items()}

LEG_ANGLES_DEG = (30.0, 90.0, 150.0, 210.0, 270.0, 330.0)
FL, FR = 0, 5                            # front-left (30 deg) and front-right (330 deg) legs
TAU = 2.0 * math.pi


# ------------------------------------------------------------------ shaping helpers
def smoothstep(s: float) -> float:
    s = 0.0 if s < 0.0 else (1.0 if s > 1.0 else s)
    return s * s * (3.0 - 2.0 * s)


def bump(t: float, t0: float, t1: float, rin: float, rout: Optional[float] = None) -> float:
    """0 -> 1 over [t0, t0 + rin], 1, then 1 -> 0 over [t1 - rout, t1]; 0 outside [t0, t1]."""
    if rout is None:
        rout = rin
    return smoothstep((t - t0) / rin) * smoothstep((t1 - t) / rout)


def pulse(t: float, tc: float, up: float, down: float) -> float:
    """Peak 1 at tc: rises over `up` before it, falls over `down` after it."""
    if t <= tc:
        return smoothstep((t - (tc - up)) / up)
    return 1.0 - smoothstep((t - tc) / down)


def osc(t: float, f: float, ph: float = 0.0) -> float:
    return math.sin(TAU * f * t + ph)


def hump(t: float, f: float) -> float:
    """0 .. 1 .. 0 once per period (starts at 0)."""
    return 0.5 - 0.5 * math.cos(TAU * f * t)


def _zero_lifts() -> List[List[float]]:
    return [[0.0, 0.0, 0.0] for _ in range(6)]


def _radial(lifts, i: int, out_mm: float, up_mm: float) -> None:
    a = math.radians(LEG_ANGLES_DEG[i])
    lifts[i][0] += out_mm * math.cos(a)
    lifts[i][1] += out_mm * math.sin(a)
    lifts[i][2] += up_mm


# ------------------------------------------------------------------ pose moves
def pose(mid: int, t: float) -> Tuple[List[float], List[List[float]]]:
    """Body pose [x, y, z mm, roll, pitch, yaw deg] and foot offsets [6][dx, dy, dz mm] of pose move `mid`
    at time t (s).  Zero outside [0, duration]."""
    T = MOVES[mid][2]
    b = [0.0] * 6
    L = _zero_lifts()
    if t <= 0.0 or t >= T:
        return b, L
    e = bump(t, 0.0, T, 0.4)                       # generic envelope
    name = MOVES[mid][0]
    if name == "hello":                            # lift the front-left leg high and wave it
        lean = bump(t, 0.0, T, 0.5)
        b[0], b[1], b[2] = -18.0 * lean, -10.0 * lean, 4.0 * lean
        lf = bump(t, 0.5, T - 0.3, 0.45)
        _radial(L, FL, 25.0 * lf, 95.0 * lf)
        L[FL][1] += 35.0 * lf * osc(t - 0.5, 1.6)
        b[5] = 6.0 * lean
    elif name == "nod_yes":
        b[4] = 9.0 * e * hump(t - 0.2, 1.4)
        b[2] = -4.0 * e * hump(t - 0.2, 1.4)
    elif name == "shake_no":
        b[5] = 13.0 * e * osc(t - 0.2, 1.5)
        b[1] = 4.0 * e * osc(t - 0.2, 1.5)
    elif name == "bow":
        k = bump(t, 0.2, T - 0.2, 0.8, 0.9)
        b[0], b[2], b[4] = 12.0 * k, -18.0 * k, 15.0 * k
    elif name == "sway":
        s = osc(t, 1.0)
        b[3], b[1] = 8.0 * e * s, -18.0 * e * s
        b[2] = -6.0 * e * hump(t, 2.0)
        b[5] = 4.0 * e * osc(t, 0.5)
    elif name == "bounce":
        b[2] = 15.0 * e * osc(t, 2.2)
        b[4] = -2.0 * e * osc(t, 2.2)
    elif name == "hula":
        c, s = math.cos(TAU * 0.9 * t), math.sin(TAU * 0.9 * t)
        b[0], b[1] = 22.0 * e * c, 22.0 * e * s
        b[4], b[3] = 4.0 * e * c, -4.0 * e * s
    elif name == "shimmy":
        b[1] = 10.0 * e * osc(t, 4.0)
        b[3] = 3.0 * e * osc(t, 4.0)
        b[5] = 4.0 * e * osc(t, 4.0, math.pi / 2.0)
    elif name == "scared":                         # duck fast, tremble, come back slowly
        d = bump(t, 0.0, T, 0.35, 1.0)
        b[0], b[2] = -15.0 * d, -40.0 * d
        b[3] = 2.0 * d * osc(t, 7.0)
        b[5] = 1.5 * d * osc(t, 9.0)
        b[4] = -4.0 * d
    elif name == "stretch":                        # rise tall, look up, settle
        k = bump(t, 0.2, T - 0.3, 0.9, 0.8)
        b[2], b[4] = 38.0 * k, -8.0 * k
        b[0] = -6.0 * k
    elif name == "look_around":
        b[5] = 18.0 * (bump(t, 0.2, 1.9, 0.4) - bump(t, 2.4, 4.1, 0.4))
        b[4] = -6.0 * bump(t, 0.2, 4.2, 0.4)
        b[2] = 6.0 * bump(t, 0.2, 4.2, 0.4)
    elif name == "tap":                            # impatient: front-right foot taps the floor
        lf = bump(t, 0.3, T - 0.3, 0.3)
        b[0], b[1] = -8.0 * lf, 8.0 * lf
        _radial(L, FR, 15.0 * lf, 0.0)
        L[FR][2] += 28.0 * lf * hump(t - 0.3, 2.5)
        b[3] = 1.5 * lf
    elif name == "clap":                           # sit back on the rear legs, front claws clap
        lean = bump(t, 0.0, T, 0.5)
        b[0], b[4] = -40.0 * lean, -6.0 * lean
        lf = bump(t, 0.5, T - 0.4, 0.4)
        pinch = lf * (30.0 + 45.0 * hump(t - 0.5, 1.8))
        for i, sgn in ((FL, -1.0), (FR, 1.0)):
            L[i][0] += 25.0 * lf
            L[i][1] += sgn * pinch
            L[i][2] += 70.0 * lf
    elif name == "victory":                        # both claws up, wiggling
        lean = bump(t, 0.0, T, 0.45)
        b[0], b[4], b[2] = -40.0 * lean, -8.0 * lean, 6.0 * lean
        lf = bump(t, 0.4, T - 0.35, 0.35)
        for i, ph in ((FL, 0.0), (FR, math.pi)):
            _radial(L, i, 20.0 * lf, 100.0 * lf)
            L[i][2] += 15.0 * lf * osc(t, 3.0, ph)
    elif name == "sleepy":                         # sink low, slow breathing, droop, wake up
        d = bump(t, 0.2, T - 0.2, 1.5, 1.2)
        b[2] = -32.0 * d + 4.0 * d * osc(t, 0.4)
        b[4] = 5.0 * d
        b[5] = 3.0 * d * osc(t, 0.25)
    elif name == "shiver":
        b[2] = -10.0 * e
        b[3] = 2.0 * e * osc(t, 9.0)
        b[5] = 1.5 * e * osc(t, 11.0)
    elif name == "leg_wave":                       # each leg lifts in turn around the body (one at a time)
        for i in range(6):
            t0 = 0.3 + 0.6 * i
            li = bump(t, t0, t0 + 0.55, 0.2)
            _radial(L, i, 15.0 * li, 45.0 * li)
            a = math.radians(LEG_ANGLES_DEG[i])
            b[0] -= 15.0 * li * math.cos(a)
            b[1] -= 15.0 * li * math.sin(a)
    elif name == "stomp":                          # alternate front feet stamp the floor
        lean = bump(t, 0.0, T, 0.4)
        b[0] = -15.0 * lean
        b[2] = -5.0 * lean
        for i, tcs in ((FL, (0.75, 1.75, 2.75)), (FR, (1.25, 2.25))):
            p = 0.0
            for tc in tcs:
                p = max(p, pulse(t, tc, 0.3, 0.18))
            L[i][2] += 45.0 * p * lean
            b[4] += 2.5 * p * lean
    return b, L


def _rot(roll: float, pitch: float, yaw: float):
    """R = Rz(yaw) Ry(pitch) Rx(roll) (radians), row-major 3x3."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def compose(base: Sequence[Sequence[float]], b: Sequence[float], lifts) -> List[List[float]]:
    """Foot targets in the body frame: base = planted feet (body frame at the start, m), body pose b (mm / deg),
    lifts (mm, ground frame).  p_body = R^T (p_ground + lift - t)."""
    R = _rot(math.radians(b[3]), math.radians(b[4]), math.radians(b[5]))
    tx, ty, tz = b[0] / 1000.0, b[1] / 1000.0, b[2] / 1000.0
    out = []
    for i in range(6):
        px = base[i][0] + lifts[i][0] / 1000.0 - tx
        py = base[i][1] + lifts[i][1] / 1000.0 - ty
        pz = base[i][2] + lifts[i][2] / 1000.0 - tz
        out.append([R[0][0] * px + R[1][0] * py + R[2][0] * pz,
                    R[0][1] * px + R[1][1] * py + R[2][1] * pz,
                    R[0][2] * px + R[1][2] * py + R[2][2] * pz])
    return out


def _approach(x: float, target: float, step: float) -> float:
    return min(x + step, target) if x < target else max(x - step, target)


# ------------------------------------------------------------------ runner (motion layer)
class MoveRunner:
    """Plays one move at a time on top of the gait engine.  `gait` = crab_sim.GaitEngine (or the C++ twin)."""

    IDLE, SETTLE, RUN, RETURN = 0, 1, 2, 3

    def __init__(self, gait):
        self.gait = gait
        self.reset()

    def reset(self) -> None:
        self.state = self.IDLE
        self.mid = 0
        self.arg = 0
        self.t = 0.0
        self.base = None            # planted feet (body frame, m) for pose moves
        self.last = None            # last output feet
        self.ret_from = None
        self.pending = None         # (mid, arg) queued behind a return
        self.twist = [0.0, 0.0, 0.0]
        self.turned = 0.0
        self.events: List[str] = []

    @property
    def busy(self) -> bool:
        return self.state != self.IDLE

    @property
    def name(self) -> str:
        return MOVES[self.mid][0] if self.mid in MOVES else ""

    def running_id(self) -> int:
        return self.mid if self.state in (self.SETTLE, self.RUN, self.RETURN) else 0

    # commands
    def start(self, mid: int, arg: int = 0) -> None:
        if self.state == self.IDLE:
            self._begin(mid, arg)
        elif self.state == self.RETURN:
            self.pending = (mid, arg)
        else:
            self.pending = (mid, arg)
            self.stop("next move")

    def stop(self, why: str = "stopped") -> None:
        if self.state == self.IDLE:
            self.pending = None
            return
        if self.state == self.RETURN:
            if why != "next move":
                self.pending = None
            return
        self.events.append(f"move {self.name} stopped: {why}")
        if why != "next move":
            self.pending = None
        if self.state == self.RUN and MOVES[self.mid][1] == "pose" and self.last is not None:
            self.state, self.t, self.ret_from = self.RETURN, 0.0, [list(p) for p in self.last]
        else:
            self._finish_idle()

    def abort(self) -> None:
        """Hard stop (limp / fall / ESTOP): no blend, nothing queued."""
        if self.state in (self.SETTLE, self.RUN):
            self.events.append(f"move {self.name} stopped: aborted")
        self.state, self.pending = self.IDLE, None

    def _begin(self, mid: int, arg: int) -> None:
        self.mid, self.arg = mid, int(arg)
        self.state, self.t = self.SETTLE, 0.0
        self.twist = [0.0, 0.0, 0.0]
        self.turned = 0.0
        self.events.append(f"move {self.name} start")

    def _finish_idle(self) -> None:
        self.state = self.IDLE
        if self.pending is not None:
            mid, arg = self.pending
            self.pending = None
            self._begin(mid, arg)

    # one control tick while the robot stands (motion "active" / "stopping")
    def update(self, dt: float, cfg: dict, attitude=(0.0, 0.0), level_gain: float = 0.0):
        """Returns the six foot targets (body frame, m) while busy, else None (the caller runs the gait)."""
        g = self.gait
        if self.state == self.SETTLE:
            feet = g.update(dt, 0.0, 0.0, 0.0, cfg, attitude=attitude, level_gain=0.0)
            self.t += dt
            if g.frozen or self.t >= SETTLE_TIMEOUT_S:
                self.state, self.t = self.RUN, 0.0
                self.base = [list(p) for p in feet]
            self.last = [list(p) for p in feet]
            return self.last
        if self.state == self.RUN:
            kind, T = MOVES[self.mid][1], MOVES[self.mid][2]
            self.t += dt
            if kind == "pose":
                b, L = pose(self.mid, self.t)
                self.last = compose(self.base, b, L)
                if self.t >= T:
                    self.events.append(f"move {self.name} done")
                    self._finish_idle()
                return self.last
            done = self._gait_twist(dt, cfg)
            vx, vy, w = self.twist
            feet = g.update(dt, vx, vy, w, cfg, attitude=attitude, level_gain=level_gain)
            self.turned += g.twist[2] * dt
            self.last = [list(p) for p in feet]
            if done:
                self.events.append(f"move {self.name} done")
                self._finish_idle()
            return self.last
        if self.state == self.RETURN:
            self.t += dt
            s = smoothstep(self.t / RETURN_S)
            self.last = [[a + (c - a) * s for a, c in zip(self.ret_from[i], self.base[i])] for i in range(6)]
            if self.t >= RETURN_S:
                self._finish_idle()
            return self.last
        return None

    def _gait_twist(self, dt: float, cfg: dict) -> bool:
        """Set self.twist for the running gait move; True when it is complete."""
        name = MOVES[self.mid][0]
        tw = self.twist
        if name == "spin":
            ang = math.radians(self.arg if self.arg else SPIN_DEFAULT_DEG)
            wmax = cfg["max_turn_mrad_s"] / 1000.0
            remaining = abs(ang) - abs(self.turned)
            # brake so the ramp-down lands on the target angle
            wt = wmax if remaining > 0.5 * abs(tw[2]) * abs(tw[2]) / ANG_ACCEL + abs(tw[2]) * dt else 0.0
            tw[2] = _approach(tw[2], math.copysign(wt, ang), ANG_ACCEL * dt)
            limit = 3.0 + 2.0 * abs(ang) / max(wmax, 0.1)
            return (remaining <= 0.0 or (wt == 0.0 and tw[2] == 0.0) or self.t >= limit)
        if name == "shuffle":
            t, acc, target = self.t, 0.0, 0.0
            for v, d in SHUFFLE_SEGS:
                if t < acc + d:
                    target = v
                    break
                acc += d
            tw[1] = _approach(tw[1], target, LIN_ACCEL * dt)
            return t >= sum(d for _, d in SHUFFLE_SEGS)
        return True
