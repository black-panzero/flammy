"""Test doubles: a kinematic stand-in for sim_core.FlamySim (no physics, same interface)."""
from __future__ import annotations

import math
import struct
from typing import List, Tuple

from perceptx_studio import protocol as P


class FakeSim:
    def __init__(self, mjcf_path=None, params=None, seed=0, realtime_render=False) -> None:
        self.params = {n: d for _, (n, d, _, _) in P.PARAMS.items()}
        self.reset()

    def reset(self, randomize: bool = False) -> None:
        self.time = 0.0
        self.x = self.y = self.h = 0.0
        self.v = self.w = 0.0
        self.cmd = (0.0, 0.0)
        self.ttl_until = 0.0
        self.armed = False
        self.mode = 0
        self.st = 1
        self.owner = 0
        self.pushes = 0

    def handle(self, t: int, p: bytes, src: int) -> List[Tuple[int, bytes]]:
        if t == P.HELLO:
            out = [(P.INFO, P.info(255, 0, 0x02, "fake", "Flamy-SIM"))]
            return out + [(P.PARAM, P.param(i, float(self.params[n]))) for i, (n, *_r) in P.PARAMS.items()]
        if t == P.PARAM_GET:
            ids = list(P.PARAMS) if p[0] == 0xFF else [p[0]]
            return [(P.PARAM, P.param(i, float(self.params[P.PARAMS[i][0]]))) for i in ids]
        if t == P.PARAM_SET:
            pid, val = struct.unpack("<Bf", p)
            n, _, lo, hi = P.PARAMS[pid]
            self.params[n] = max(lo, min(hi, val))
            return [(P.PARAM, P.param(pid, self.params[n]))]
        if t == P.ESTOP:
            self.armed, self.st, self.cmd = False, 5, (0.0, 0.0)
        elif t == P.ARM:
            self.armed = bool(p[0])
            self.owner = self.owner or src
            self.st = 2 if self.armed else 1
        elif t == P.MODE:
            self.mode = p[0]
        elif t == P.DRIVE:
            v, w, ttl = struct.unpack("<hhH", p)
            self.cmd = (v / 1000, w / 1000)
            self.ttl_until = self.time + ttl / 1000
        return []

    def step(self, dt: float) -> None:
        self.time += dt
        if self.armed and self.mode == 1:
            self.st = 3
        if self.time > self.ttl_until:
            self.cmd = (0.0, 0.0)
        cv, cw = self.cmd if self.st == 3 else (0.0, 0.0)
        self.v += max(-1.5 * dt, min(1.5 * dt, cv - self.v))
        self.w = cw
        self.h += self.w * dt
        self.x += self.v * math.cos(self.h) * dt
        self.y += self.v * math.sin(self.h) * dt

    def state(self) -> P.State:
        return P.State(t_ms=int(self.time * 1000), x_mm=self.x * 1000, y_mm=self.y * 1000,
                       heading_deg=math.degrees(self.h), v_left=self.v * 1000, v_right=self.v * 1000,
                       yaw_rate_dps=math.degrees(self.w), vbat_mv=12000, state=self.st, owner=self.owner,
                       cmd_v=self.cmd[0] * 1000, cmd_w=self.cmd[1] * 1000)

    def push(self, force_n: float, duration_s: float = 0.2) -> None:
        self.pushes += 1

    def set_phone_mass(self, grams: float) -> None:
        self.phone_g = grams
