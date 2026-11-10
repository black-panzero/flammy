"""Test doubles: kinematic stand-ins for FlamySim and the rover/crab sims (no physics, same interface)."""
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
        self.stand_cmds: List[Tuple[int, int]] = []     # STAND (mode, angle_cdeg) received
        self.skill_cmds: List[Tuple[int, int, int]] = []  # SKILL (id, action, arg) received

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
        elif t == P.STAND:
            self.stand_cmds.append(struct.unpack("<Bh", p))
            return [(P.ACK, P.ack(t, 0, 0))]
        elif t == P.SKILL:
            self.skill_cmds.append(struct.unpack("<BBh", p))
            return [(P.ACK, P.ack(t, 0, 0 if p[0] < 32 else P.ACK_UNKNOWN_SKILL))]
        return []

    def imu(self) -> P.Imu:
        return P.Imu(t_ms=int(self.time * 1000), az=1.0, gy=1.5, pitch=-2.0, accel_trust=1.0)

    def actuators(self) -> P.Actuators:
        return P.Actuators(t_ms=int(self.time * 1000), thrust_l=0.5, thrust_r=0.5, stand_deg=12.5, phase=5)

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


class FakeWalkerSim:
    """Kinematic stand-in for a rover/crab sim (SIM_INTERFACE.md): manifest params (ids 32+), IDLE → ARM →
    ACTIVE, DRIVE and DRIVE3 (strafe only when holonomic), JOINTS that move with the body, terrains."""

    def __init__(self, robot_id: str, schema, n_joints: int, holonomic: bool) -> None:
        self.robot_id = robot_id
        self.schema = {p["id"]: p for p in schema}
        self.params = {pid: float(p["default"]) for pid, p in self.schema.items()}
        self.n_joints, self.holonomic = n_joints, holonomic
        self.terrain = "flat"
        self.rx_types: List[int] = []
        self.reset()

    def reset(self, randomize: bool = False) -> None:
        self.time = 0.0
        self.x = self.y = self.h = 0.0
        self.cmd = (0.0, 0.0, 0.0)
        self.ttl_until = 0.0
        self.st, self.owner = 1, 0
        self.pushes = 0

    def handle(self, t: int, p: bytes, src: int, seq: int = 0) -> List[Tuple[int, bytes]]:
        self.rx_types.append(t)
        if t == P.HELLO:
            motor = 2 if self.holonomic else 3
            out = [(P.INFO, P.info(255, motor, 0x02, "fake", f"{self.robot_id}-SIM"))]
            return out + [(P.PARAM, P.param(i, v)) for i, v in sorted(self.params.items())]
        if t == P.PARAM_GET:
            if p[0] == 0xFF:
                return [(P.PARAM, P.param(i, v)) for i, v in sorted(self.params.items())]
            if p[0] not in self.params:
                return [(P.ACK, P.ack(t, seq, 2))]
            return [(P.PARAM, P.param(p[0], self.params[p[0]]))]
        if t == P.PARAM_SET:
            pid, val = struct.unpack("<Bf", p)
            if pid not in self.schema:
                return [(P.ACK, P.ack(t, seq, 2))]
            s = self.schema[pid]
            self.params[pid] = max(s["min"], min(s["max"], val))
            return [(P.PARAM, P.param(pid, self.params[pid]))]
        if t == P.ESTOP:
            self.st, self.cmd = 5, (0.0, 0.0, 0.0)
        elif t == P.ARM:
            self.owner = self.owner or src
            self.st = 8 if p[0] else 1
        elif t in (P.DRIVE, P.DRIVE3):
            if t == P.DRIVE:
                vx, w, ttl = struct.unpack("<hhH", p)
                vy = 0
            else:
                vx, vy, w, ttl = struct.unpack("<hhhH", p)
            self.cmd = (vx / 1000, (vy / 1000) if self.holonomic else 0.0, w / 1000)
            self.ttl_until = self.time + ttl / 1000
        return []

    def step(self, dt: float) -> None:
        self.time += dt
        if self.time > self.ttl_until:
            self.cmd = (0.0, 0.0, 0.0)
        vx, vy, w = self.cmd if self.st == 8 else (0.0, 0.0, 0.0)
        self.h += w * dt
        self.x += (vx * math.cos(self.h) - vy * math.sin(self.h)) * dt
        self.y += (vx * math.sin(self.h) + vy * math.cos(self.h)) * dt

    def state(self) -> P.State:
        v = self.cmd[0] * 1000 if self.st == 8 else 0.0
        return P.State(t_ms=int(self.time * 1000), x_mm=self.x * 1000, y_mm=self.y * 1000,
                       heading_deg=math.degrees(self.h), v_left=v, v_right=v, vbat_mv=8000, state=self.st,
                       owner=self.owner, cmd_v=v, cmd_w=self.cmd[2] * 1000)

    def joints(self) -> List[float]:
        return [round(0.1 * math.sin(self.x * 5 + i), 3) for i in range(self.n_joints)]

    def push(self, force_n: float, duration_s: float = 0.2) -> None:
        self.pushes += 1

    def set_terrain(self, name: str) -> None:
        self.terrain = name


def walker_factory(robot_id: str, repo_root):
    """Factory for FakeWalkerSim built from the real manifest (params, joints, drive interface)."""
    from perceptx_studio import registry
    robot = next(r for r in registry.load_robots(repo_root / "robots") if r["id"] == robot_id)
    schema = registry.params_schema(robot)
    holo = (robot.get("drive") or {}).get("interface") == "holonomic"
    return lambda: FakeWalkerSim(robot_id, schema, len(robot.get("joints") or []), holo)
