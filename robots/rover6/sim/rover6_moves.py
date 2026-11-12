"""Rover 6 expressive moves ("emotes"): SKILL ids 32-41 (robot.yaml `moves:`), played while ACTIVE and parked.

Each move is a function of time that returns a pose request for the controller in rover6_sim.py:
  pitch   deg, body pitch offset (+ = nose down), added to the hips' common mode
  roll    deg, held hip difference (+ = left rocker nose up vs. right); hold = weight 0..1 of that hold
  toe     deg, extra steering on every corner (front + / rear -: toe in-out wiggle)
  wave    deg, steering of the left front corner only (the front-left wheel "waves")
  yaw     rad/s, turn-in-place rate (corners go to the spin angles first)
  yaw_to  rad, turn-in-place to this heading relative to the move start (gyro heading loop), None = off
Mirrors the planned firmware lib (robots/rover6/README.md "Firmware").  Events for LOG lines:
"move <name> start", "move <name> done", "move <name> stopped: <why>" (Studio turns them into `move` status).
"""
from __future__ import annotations

import math
from typing import Dict, List, Optional

MOVE_FIRST, MOVE_LAST = 32, 41
# id: (name, duration s)   (robot.yaml `moves:` has titles, faces and descriptions)
MOVES = {
    32: ("hello", 4.4),
    33: ("nod_yes", 2.4),
    34: ("shake_no", 3.0),
    35: ("bow", 3.0),
    36: ("sway", 4.0),
    37: ("shimmy", 2.6),
    38: ("look_around", 5.0),
    39: ("spin", 0.0),          # duration from the angle
    40: ("sleepy", 5.0),
    41: ("excited", 3.0),
}
MOVE_IDS = {v[0]: k for k, v in MOVES.items()}
SPIN_RATE = 1.2                 # rad/s
BLEND_S = 0.35                  # fade in / out of every pose channel


def smoothstep(s: float) -> float:
    s = max(0.0, min(1.0, s))
    return s * s * (3 - 2 * s)


def env(t: float, T: float, rin: float = BLEND_S, rout: float = BLEND_S) -> float:
    """0 -> 1 over rin, hold, 1 -> 0 over the last rout seconds."""
    return min(smoothstep(t / rin) if rin > 0 else 1.0, smoothstep((T - t) / rout) if rout > 0 else 1.0)


def osc(t: float, f: float, ph: float = 0.0) -> float:
    return math.sin(2 * math.pi * f * t + ph)


ZERO = dict(pitch=0.0, roll=0.0, hold=0.0, toe=0.0, wave=0.0, yaw=0.0, yaw_to=None)


def pose(name: str, t: float, T: float, arg: int = 0) -> Dict[str, float]:
    p = dict(ZERO)
    e = env(t, T)
    if name == "hello":                     # lean back, wave the front-left wheel (steering) three times, a little nod
        p.update(pitch=-8.0 * e + (5.0 * max(0.0, osc(t - 3.3, 1.4)) if t > 3.3 else 0.0), roll=10.0 * e, hold=e,
                 wave=40.0 * osc(t - 0.5, 1.1) * env(t - 0.5, T - 1.4, 0.25, 0.3) if 0.5 < t < T - 0.9 else 0.0)
    elif name == "nod_yes":                 # three nods
        p.update(pitch=9.0 * e * max(0.0, osc(t, 1.25)))
    elif name == "shake_no":                # twist left-right on the spot, three times
        p.update(yaw_to=math.radians(14.0) * env(t, T, 0.4, 0.5) * osc(t - 0.3, 1.0) if t > 0.3 else 0.0)
    elif name == "bow":                     # dip the nose and hold
        p.update(pitch=16.0 * env(t, T, 0.8, 0.9))
    elif name == "sway":                    # slow roll side to side
        p.update(roll=22.0 * e * osc(t, 0.5), hold=e)
    elif name == "shimmy":                  # fast little roll wiggle + toe wiggle
        p.update(roll=8.0 * e * osc(t, 3.0), hold=e, toe=18.0 * e * osc(t, 3.0, math.pi / 2))
    elif name == "look_around":             # look up a little, turn left, then right, then back
        k = math.radians(35.0)
        if t < 0.4:
            yt = 0.0
        elif t < 1.6:
            yt = k * smoothstep((t - 0.4) / 0.8)
        elif t < 3.6:
            yt = k - 2 * k * smoothstep((t - 1.8) / 1.4)
        else:
            yt = -k + k * smoothstep((t - 3.8) / (T - 4.2))
        p.update(pitch=-7.0 * e, yaw_to=yt)
    elif name == "spin":                    # turn in place by arg degrees (default 360)
        ang = math.radians(arg or 360)
        tr = 0.5
        run = abs(ang) / SPIN_RATE
        r = SPIN_RATE * math.copysign(1.0, ang)
        if t < tr:
            p["yaw"] = r * smoothstep(t / tr)
        elif t < tr + run - tr:
            p["yaw"] = r
        else:
            p["yaw"] = r * smoothstep((T - t) / tr)
    elif name == "sleepy":                  # slowly droop the nose, breathe, wake up
        droop = env(t, T, 1.6, 1.0)
        p.update(pitch=14.0 * droop + 2.5 * droop * osc(t, 0.4))
    elif name == "excited":                 # quick bobs + toe wiggle
        p.update(pitch=6.0 * e * osc(t, 2.5), toe=22.0 * e * osc(t, 5.0))
    return p


def duration(mid: int, arg: int = 0) -> float:
    name, T = MOVES[mid]
    if name == "spin":
        return abs(math.radians(arg or 360)) / SPIN_RATE + 0.5
    return T


class MoveRunner:
    def __init__(self):
        self.reset()

    def reset(self) -> None:
        self.mid: Optional[int] = None
        self.t = 0.0
        self.T = 0.0
        self.arg = 0
        self.events: List[str] = []

    @property
    def busy(self) -> bool:
        return self.mid is not None

    @property
    def name(self) -> str:
        return MOVES[self.mid][0] if self.mid in MOVES else ""

    def start(self, mid: int, arg: int = 0) -> None:
        if self.busy:
            self.events.append(f"move {self.name} stopped: replaced by {MOVES[mid][0]}")
        self.mid, self.t, self.arg = mid, 0.0, int(arg)
        self.T = duration(mid, self.arg)
        self.events.append(f"move {self.name} start")

    def stop(self, why: str = "stopped") -> None:
        if self.busy:
            self.events.append(f"move {self.name} stopped: {why}")
        self.mid = None

    def update(self, dt: float) -> Dict[str, float]:
        if not self.busy:
            return dict(ZERO)
        self.t += dt
        if self.t >= self.T:
            self.events.append(f"move {self.name} done")
            self.mid = None
            return dict(ZERO)
        return pose(self.name, self.t, self.T, self.arg)

    def drain(self) -> List[str]:
        ev, self.events = self.events, []
        return ev
