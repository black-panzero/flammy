"""MuJoCo task environments for Flamy's skills (docs/FLAMY_SKILLS_PLAN.md, agent B).

Every episode runs the **virtual firmware** (robots/flamy/sim/flamy_sim.py: supervisor, complementary filter,
PD balance loop, step generator, kickstand servo slew, skill runtime) on a CAD-derived MuJoCo model, driven
through FWP1 frames like a real client (HELLO / ARM / SKILL / DRIVE / heartbeats).  So a policy is trained and
evaluated through exactly the code path that runs it on the robot: the observation a skill sees is the
runtime's `Obs` (IMU-fused pitch, gyro rates, step-generator wheel speed, stand angle, params, SKILL arg;
skill_runtime.OBS_NAMES), never MuJoCo ground truth.  Ground truth is used only for scoring.

Terrains (`TERRAINS`): flat, rough (heightfield, 0-14 mm bumps), rocks (scattered 5-14 mm boxes/capsules),
step (15 mm step up at x = 0.30 m), ramp (8 deg ramp from x = 0.30 m to a 60 mm plateau).  Each is a generated
MJCF (flamy.xml + terrain, written once to a cache dir); `terrain_scene(kind)` is the Studio arena_scene dict.

Domain randomisation (`randomize=True`, per episode from its seed): FlamySim.reset(randomize) = phone mass
+-40 g, CoM height +-15 mm, CoM x +-3 mm, rotor lag 1-6 ms, latency 0-6 ms, stepper pull-out 0.30-0.45 N m,
IMU noise x0.5-2, gyro bias +-0.3 deg/s, initial tilt +-2 deg; plus here: floor/terrain friction = tire friction
0.5-1.2 (MuJoCo takes the max of the pair, so the floor must change too), stand servo torque 85-105 %, servo
speed 300-420 deg/s.

Tasks (`TASKS`, each `run_episode(task, seed, policy)` -> metrics dict with `success` and `reward`):
  balance_push   balance 1.5 s, shove +-2..5 N for 0.2 s, recover 3 s
  balance_track  balance 1 s, drive 0.3 m/s for 4 s (DRIVE frames), stop 2.5 s
  get_up_rest    parked on the leg (Flamy 2: 13 deg lean back) -> ARM -> GETTING_UP (wheels) -> BALANCING
  get_up_nose    face-down on the nose bumper (~47 deg) -> ARM -> wheel throw -> BALANCING
  get_up_guard   violent forward fall on nose + phone guard (~79 deg): NOT recoverable, must end FALLEN
  rest_down      balancing -> DISARM -> LOWERING -> RESTING parked on the leg
  catch          balancing, shoved backward 15-30 N -> fall -> catch -> RESTING
  turn_left / turn_right   SKILL turn by 30-180 deg in place while balancing
  drive_straight SKILL drive 0.3-0.8 m holding the heading

Policies (`policy` argument): None = the runtime's built-in hand-written skill (the baseline);
{"type": "package", "meta": skill.yaml dict, "pj": policy.json dict} = a robot-package skill injected into the
runtime exactly as skills/<name>/ would load; {"type": "overrides", "values": {CONST: value}} = the built-in
with its tuning constants (skill_runtime module globals, e.g. GETUP_HANDOVER_DEG) replaced for the episode.
"""
from __future__ import annotations

import math
import os
import sys
import tempfile
from typing import Any, Callable, Dict, List, Optional

import numpy as np
import mujoco

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)                               # robots/flamy
ROOT = os.path.dirname(os.path.dirname(PKG))
if os.path.join(ROOT, "studio") not in sys.path:
    sys.path.insert(0, os.path.join(ROOT, "studio"))
from perceptx_studio import protocol as P  # noqa: E402
from perceptx_studio.sims import import_package_file  # noqa: E402

_sim = import_package_file("flamy", "sim/flamy_sim.py")
FlamySim = _sim.FlamySim
SR = _sim.SR                                              # the skill runtime module the sim really uses
FLAMY_XML = os.path.join(PKG, "mjcf", "flamy.xml")
MESHES = os.path.join(PKG, "meshes")
SRC = P.SRC_STUDIO
S_IDLE, S_BALANCING, S_FALLEN, S_GETTING_UP, S_RESTING, S_LOWERING = 1, 3, 4, 9, 10, 11
SK = {"balance": 1, "get_up": 2, "rest_down": 3, "turn_left": 4, "turn_right": 5, "spin_in_place": 6,
      "drive_straight": 7, "catch": 8}
CTRL_DT = 0.005           # firmware loop; episodes advance in 5 ms steps
FRAME_DT = 1.0 / 30.0
TERRAINS = ("flat", "rough", "rocks", "step", "ramp")
HALF = (3.0, 1.5)         # terrain half-size (m) = arena floor
STEP_H, STEP_X = 0.015, 0.30
RAMP_DEG, RAMP_X, RAMP_TOP = 8.0, 0.30, 0.06
ROUGH_AMP = 0.014
BUMPER_REST_DEG = 48.5    # pose pitch that settles on the nose bumper (~47 deg, robot.yaml)
GUARD_REST_DEG = 82.0     # nose + phone guard (~79 deg): unrecoverable


def _text(path: str) -> str:
    with open(path) as f:
        return f.read()


# =========================================================================================== terrains
def _rough_field(nrow: int, ncol: int, seed: int) -> np.ndarray:
    """Smooth random bumps 0..1, row 0 at -y (MuJoCo hfield_data order), like robots/rover rough_field."""
    rng = np.random.default_rng(seed)
    y = np.linspace(-HALF[1], HALF[1], nrow)[:, None]
    x = np.linspace(-HALF[0], HALF[0], ncol)[None, :]
    h = np.zeros((nrow, ncol))
    for _ in range(900):
        cx, cy = rng.uniform(-HALF[0], HALF[0]), rng.uniform(-HALF[1], HALF[1])
        sx, sy = rng.uniform(0.04, 0.14), rng.uniform(0.04, 0.14)
        h += rng.uniform(0.3, 1.0) * np.exp(-((x - cx) / sx) ** 2 - ((y - cy) / sy) ** 2)
    h -= h.min()
    h /= h.max()
    taper = np.clip((HALF[0] - np.abs(x)) / 0.2, 0, 1) * np.clip((HALF[1] - np.abs(y)) / 0.2, 0, 1)
    return h * taper


def _rocks(seed: int) -> List[dict]:
    rng = np.random.default_rng(seed + 101)
    out = []
    while len(out) < 70:
        x, y = rng.uniform(-2.6, 2.6), rng.uniform(-1.3, 1.3)
        if math.hypot(x, y) < 0.16:
            continue
        hz = rng.uniform(0.0025, 0.007)
        yaw = rng.uniform(0, math.pi)
        out.append(dict(pos=[x, y, hz], size=[rng.uniform(0.012, 0.035), rng.uniform(0.012, 0.035), hz],
                        quat=[math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)], rgba=[0.42, 0.42, 0.44, 1]))
    return out


def _terrain_parts(kind: str, seed: int = 0) -> dict:
    """Geometry of one terrain: hfield (array, row 0 at -y) and boxes, shared by the MJCF and the arena scene."""
    parts: Dict[str, Any] = {"kind": kind, "hfield": None, "boxes": []}
    if kind == "rough":
        nrow, ncol = 91, 181
        parts["hfield"] = dict(nrow=nrow, ncol=ncol, size=[HALF[0], HALF[1], ROUGH_AMP, 0.01],
                               data=_rough_field(nrow, ncol, seed + 7))
    elif kind == "rocks":
        parts["boxes"] = _rocks(seed)
    elif kind == "step":
        L = HALF[0] - STEP_X
        parts["boxes"] = [dict(pos=[STEP_X + L / 2, 0.0, STEP_H / 2], size=[L / 2, HALF[1], STEP_H / 2],
                               rgba=[0.5, 0.47, 0.43, 1])]
    elif kind == "ramp":
        th = math.radians(RAMP_DEG)
        RL = RAMP_TOP / math.sin(th)
        t = 0.02
        cx = RAMP_X + 0.5 * RL * math.cos(th) + 0.5 * t * math.sin(th)
        cz = 0.5 * RL * math.sin(th) - 0.5 * t * math.cos(th)
        xtop = RAMP_X + RL * math.cos(th)
        q = [math.cos(-th / 2), 0.0, math.sin(-th / 2), 0.0]
        parts["boxes"] = [dict(pos=[cx, 0.0, cz], size=[RL / 2, HALF[1], t / 2], quat=q, rgba=[0.62, 0.45, 0.30, 1]),
                          dict(pos=[(xtop + HALF[0]) / 2, 0.0, RAMP_TOP / 2], size=[(HALF[0] - xtop) / 2, HALF[1], RAMP_TOP / 2],
                               rgba=[0.62, 0.45, 0.30, 1])]
    elif kind != "flat":
        raise ValueError(f"unknown terrain {kind!r} (have {', '.join(TERRAINS)})")
    return parts


def _f(v) -> str:
    return " ".join(f"{float(x):.6g}" for x in (v if hasattr(v, "__len__") else [v]))


def terrain_xml(kind: str, seed: int = 0) -> str:
    """Full MJCF text: flamy.xml (mesh dir made absolute) + floor + terrain + keyframe."""
    parts = _terrain_parts(kind, seed)
    base = _text(FLAMY_XML)
    base = base.replace('meshdir="../meshes"', f'meshdir="{MESHES}"')
    asset, geoms = [], []
    if parts["hfield"] is not None:
        hf = parts["hfield"]
        elev = np.flipud(hf["data"]).ravel()                # MJCF elevation: first row is +y
        asset.append(f'<hfield name="rough" nrow="{hf["nrow"]}" ncol="{hf["ncol"]}" size="{_f(hf["size"])}" '
                     f'elevation="{" ".join(f"{v:.4f}" for v in elev)}"/>')
        geoms.append('<geom name="terrain_hfield" type="hfield" hfield="rough" rgba="0.70 0.64 0.55 1" '
                     'friction="1.0 0.01 0.0005"/>')
    for i, b in enumerate(parts["boxes"]):
        q = b.get("quat", [1, 0, 0, 0])
        geoms.append(f'<geom name="terrain_box{i}" type="box" pos="{_f(b["pos"])}" size="{_f(b["size"])}" '
                     f'quat="{_f(q)}" rgba="{_f(b["rgba"])}" friction="1.0 0.01 0.0005"/>')
    extra = (
        "<asset>" + "".join(asset) + "</asset>\n" if asset else "") + (
        '<worldbody>\n<light name="key" pos="1 1 3" dir="-0.3 -0.3 -1" diffuse="0.7 0.7 0.7"/>\n'
        f'<geom name="floor" type="plane" size="{HALF[0] + 2} {HALF[1] + 2} 0.05" rgba="0.85 0.82 0.78 1" '
        'friction="1.0 0.01 0.0005"/>\n' + "\n".join(geoms) + "\n</worldbody>\n"
        '<keyframe><key name="home" qpos="0 0 0.045 1 0 0 0 0 0 0"/></keyframe>\n')
    i = base.rstrip().rfind("</mujoco>")
    return base[:i] + extra + "</mujoco>\n"


def terrain_model_path(kind: str, seed: int = 0) -> str:
    """Write (once per process user) and return the terrain MJCF path in a temp cache dir."""
    d = os.path.join(tempfile.gettempdir(), f"perceptx_flamy_terrains_{os.getuid() if hasattr(os, 'getuid') else 0}")
    os.makedirs(d, exist_ok=True)
    stamp = int(os.path.getmtime(FLAMY_XML))
    path = os.path.join(d, f"{kind}_{seed}_{stamp}.xml")
    if not os.path.exists(path):
        tmp = path + f".{os.getpid()}.tmp"
        with open(tmp, "w") as f:
            f.write(terrain_xml(kind, seed))
        os.replace(tmp, path)
    return path


def terrain_scene(kind: str, seed: int = 0, max_cells: int = 4096) -> dict:
    """arena_scene.terrain (docs/FLAMY_SKILLS_PLAN.md §3.5, studio/web/js/components/arena_view.js):
    {kind, size: [half_x, half_y], hfield?: {nrow, ncol, size, data (0..1, row-major, row 0 at -y)}, boxes}."""
    parts = _terrain_parts(kind, seed)
    out: Dict[str, Any] = {"kind": kind, "size": [HALF[0], HALF[1]], "boxes": [
        {"pos": [round(v, 5) for v in b["pos"]], "size": [round(v, 5) for v in b["size"]],
         "quat": [round(v, 6) for v in b.get("quat", [1, 0, 0, 0])], "rgba": b["rgba"]} for b in parts["boxes"]]}
    hf = parts["hfield"]
    if hf is not None:
        data = hf["data"]
        k = 1
        while (data.shape[0] // k) * (data.shape[1] // k) > max_cells:
            k += 1
        ds = data[::k, ::k]
        out["hfield"] = {"nrow": int(ds.shape[0]), "ncol": int(ds.shape[1]), "size": hf["size"],
                         "data": [round(float(v), 3) for v in ds.ravel()]}
    return out


# =========================================================================================== env
DR_EXTRA = dict(servo_torque=(0.80, 1.0), servo_speed_dps=(480.0, 660.0))   # MG90S: 0.8 = on a 5 V rail; 0.09-0.125 s/60 deg


class FlamyEnv:
    """One FlamySim on one terrain; `run_episode` plays a task with a policy and returns metrics."""

    def __init__(self, terrain: str = "flat", terrain_seed: int = 0, params: Optional[dict] = None,
                 load_packages: bool = False):
        self.terrain = terrain
        self.sim = FlamySim(mjcf_path=terrain_model_path(terrain, terrain_seed), params=dict(params or {}))
        m = self.sim.m
        if not load_packages:                   # baseline = built-ins; candidates are injected per episode
            self.sim.runtime.packages = {}
        self._packages0 = dict(self.sim.runtime.packages)
        self._params0 = dict(self.sim.params)
        self._sa = m.actuator("stand_servo").id
        self._force0 = m.actuator_forcerange[self._sa].copy()
        self._world_geoms = [i for i in range(m.ngeom) if m.geom_bodyid[i] == 0]
        self._fric0 = m.geom_friction[:, 0].copy()
        self._phone = m.geom("col_phone").id
        self._bid = m.body("base_link").id
        self._robot_geoms = {i for i in range(m.ngeom) if m.geom_bodyid[i] != 0}
        self._jnames = ["left_wheel_joint", "right_wheel_joint", "stand_joint"]
        self._jadr = [int(m.joint(n).qposadr[0]) for n in self._jnames]
        self._gg = np.array([1, 0, 0, 0, 0, 0], np.uint8)          # ray: terrain geoms only (group 0)
        self._gid = np.zeros(1, np.int32)
        self.cfg: Dict[str, float] = {}

    # ------------------------------------------------------------------ helpers
    def ground_z(self, x: float, y: float) -> float:
        d = mujoco.mj_ray(self.sim.m, self.sim.d, np.array([x, y, 1.0]), np.array([0, 0, -1.0]), self._gg, 1, -1,
                          self._gid)
        return 1.0 - d if d >= 0 else 0.0

    def send(self, typ: int, payload: bytes) -> None:
        self.sim.handle(typ, payload, SRC)

    def phone_clearance(self) -> float:
        """Lowest phone-box corner above the terrain under it (m); <= 0 means the phone touched."""
        d = self.sim.d
        R = d.geom_xmat[self._phone].reshape(3, 3)
        p = d.geom_xpos[self._phone]
        s = self.sim.m.geom_size[self._phone]
        best = 1.0
        for a in (-1, 1):
            for b in (-1, 1):
                for c in (-1, 1):
                    q = p + R @ (s * np.array([a, b, c]))
                    best = min(best, q[2] - self.ground_z(q[0], q[1]))
        return float(best)

    def contacts(self) -> set:
        m, d = self.sim.m, self.sim.d
        out = set()
        for i in range(d.ncon):
            c = d.contact[i]
            g1, g2 = int(c.geom1), int(c.geom2)
            if (g1 in self._robot_geoms) != (g2 in self._robot_geoms):
                g = g1 if g1 in self._robot_geoms else g2
                out.add(m.geom(g).name)
        return out

    def yaw(self) -> float:
        w, x, y, z = self.sim.d.qpos[3:7]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def pose(self) -> dict:
        """arena_frame body/joint poses (world)."""
        d = self.sim.d
        return {"bodies": {"base": {"p": [round(float(v), 4) for v in d.qpos[0:3]],
                                    "q": [round(float(v), 5) for v in d.qpos[3:7]]}},
                "joints": {n: round(float(d.qpos[a]), 4) for n, a in zip(self._jnames, self._jadr)}}

    # ------------------------------------------------------------------ reset / randomisation
    def reset(self, seed: int, randomize: bool = True) -> None:
        s, m = self.sim, self.sim.m
        s.rng = np.random.default_rng(seed)
        s.params = dict(self._params0)
        s.sim_cfg = dict(_sim.SIM_DEFAULTS)
        s.phone_mass_g = _sim.NOMINAL_PHONE_G
        s.runtime.packages = dict(self._packages0)
        s.reset(randomize=randomize)
        r = np.random.default_rng(seed + 7919)
        tq = r.uniform(*DR_EXTRA["servo_torque"]) if randomize else 1.0
        sp = r.uniform(*DR_EXTRA["servo_speed_dps"]) if randomize else _sim.SIM_DEFAULTS["servo_speed_dps"]
        m.actuator_forcerange[self._sa] = self._force0 * tq
        s.sim_cfg["servo_speed_dps"] = float(sp)
        m.geom_friction[:, 0] = self._fric0
        for g in self._world_geoms:
            m.geom_friction[g, 0] = s.sim_cfg["friction"]
        self.cfg = dict(friction=s.sim_cfg["friction"], phone_g=s.phone_mass_g, com_dz=s.sim_cfg["com_dz_m"],
                        stall=s.sim_cfg["stall_torque_nm"], latency=s.sim_cfg["latency_s"], servo_torque=float(tq),
                        servo_speed=float(sp), gyro_bias=s.sim_cfg["gyro_bias_dps"])
        self._lift_to_ground()
        self.send(P.HELLO, P.hello(SRC, "trainer"))

    def _lift_to_ground(self) -> None:
        """Put the wheels on the terrain at the spawn point (rough/rocks: bumps under the robot)."""
        s, d = self.sim, self.sim.d
        x, y = float(d.qpos[0]), float(d.qpos[1])
        dz = max(self.ground_z(x, y + 0.088), self.ground_z(x, y - 0.088), self.ground_z(x, y))
        if dz > 0:
            d.qpos[2] += dz + 0.001
            mujoco.mj_forward(s.m, d)
            s._hold_pose = d.qpos[:7].copy()       # FlamySim holds this pose until it balances

    def _pose_lying(self, pitch_deg: float, q_stand_deg: float = 0.0) -> None:
        """Lying pose (motors off, IDLE): body pitched, stand at q, then settle 0.8 s."""
        s, d = self.sim, self.sim.d
        th = math.radians(pitch_deg)
        d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        d.qpos[s._sq] = math.radians(q_stand_deg)
        d.qvel[:] = 0
        s.stand_cmd = s._servo_pos = q_stand_deg
        s._held = False
        mujoco.mj_forward(s.m, d)
        self._lift_to_ground()
        s._held = False
        # the real robot's filter has been running while it lay there: start it converged (like place_resting)
        s.filt.pitch, s.filt.initialised = float(pitch_deg), True
        s.pitch = s.sup.pitch = float(pitch_deg)

    # ------------------------------------------------------------------ policies
    def _install(self, policy: Optional[dict]):
        """Returns an undo callable."""
        if not policy:
            return lambda: None
        kind = policy.get("type")
        if kind == "package":
            sk = SR.PackageSkill(self.sim.geom, policy["meta"], policy["pj"], self.sim.fgeom)
            self.sim.runtime.packages[sk.skill_id] = sk
            return lambda: self.sim.runtime.packages.pop(sk.skill_id, None)
        if kind == "overrides":
            old = {k: getattr(SR, k) for k in policy["values"]}
            for k, v in policy["values"].items():
                setattr(SR, k, float(v))
            return lambda: [setattr(SR, k, v) for k, v in old.items()]
        if kind == "params":                       # FWP1 params (e.g. balance gains as plain params)
            for k, v in policy["values"].items():
                self.sim.set_param(k, v)
            return lambda: None
        raise ValueError(f"unknown policy type {kind!r}")

    # ------------------------------------------------------------------ stepping
    def _begin(self, on_frame):
        self._on_frame = on_frame
        self._next_frame = 0.0
        self._t0 = self.sim.time
        self._hb = 0.0
        self.peak_servo = 0.0
        self.min_phone = 1.0
        self.phase_log: List[int] = []
        self._drive = None
        self._ret = 0.0

    def tick(self, n: int = 1, reward: float = 0.0, track_phone: bool = True) -> None:
        s = self.sim
        for _ in range(n):
            if s.time >= self._hb:
                self._hb = s.time + 0.1
                self.send(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)))
                if self._drive is not None:
                    self.send(P.DRIVE, P.drive(self._drive[0] * 1000, self._drive[1] * 1000, 300))
            s.step(CTRL_DT)
            self.peak_servo = max(self.peak_servo, abs(float(s.d.actuator_force[self._sa])))
            if track_phone and int(round(s.time / CTRL_DT)) % 4 == 0:
                self.min_phone = min(self.min_phone, self.phone_clearance())
            if not self.phase_log or self.phase_log[-1] != s.phase:
                self.phase_log.append(int(s.phase))
            self._ret += reward * CTRL_DT
            if self._on_frame is not None and s.time >= self._next_frame:
                self._next_frame = s.time + FRAME_DT
                self._on_frame(self, {"t": round(s.time - self._t0, 3), "reward": round(self._ret, 3),
                                      "phase": int(s.phase), "state": int(s.fsm)})

    def run_until(self, cond: Callable[[], bool], timeout: float, reward_fn: Optional[Callable[[], float]] = None) -> bool:
        t_end = self.sim.time + timeout
        while self.sim.time < t_end:
            self.tick(1, reward_fn() if reward_fn else 0.0)
            if cond():
                return True
        return False

    def balance_start(self) -> bool:
        self.send(P.MODE, P.mode(1))
        self.send(P.ARM, P.arm(True))
        return self.run_until(lambda: self.sim.fsm == S_BALANCING, 1.5)

    # ------------------------------------------------------------------ episode
    def run_episode(self, task: str, seed: int, policy: Optional[dict] = None, randomize: bool = True,
                    on_frame: Optional[Callable] = None) -> Dict[str, Any]:
        if task not in TASKS:
            raise ValueError(f"unknown task {task!r} (have {', '.join(TASKS)})")
        self.reset(seed, randomize)
        undo = self._install(policy)
        self._begin(on_frame)
        try:
            out = TASKS[task](self, np.random.default_rng(seed + 31))
        finally:
            undo()
        out.update(task=task, terrain=self.terrain, seed=seed, peak_servo_nm=round(self.peak_servo, 3),
                   phone_clear_mm=round(1000 * self.min_phone, 1), phases=self.phase_log[:24])
        out["success"] = bool(out["success"])
        return out


# =========================================================================================== tasks
def _pitch(env):
    return env.sim.true_pitch_deg()


def _xy(env):
    return np.array(env.sim.d.qpos[0:2], float)


def _upright_reward(env):
    return math.cos(math.radians(_pitch(env)))


def task_balance_push(env: FlamyEnv, r) -> dict:
    if not env.balance_start():
        return dict(success=False, reward=-100.0, fell=True, note="never balanced")
    env.run_until(lambda: False, 1.5, lambda: 1.0)
    base = _pitch(env)
    x0 = _xy(env)
    f = float(r.uniform(2.0, 5.0)) * (1 if r.random() < 0.5 else -1)
    env.sim.push(f, 0.2)
    dev, settle, ok_run, t = 0.0, None, 0, 0.0
    fell = False
    while t < 3.0:
        env.tick(1, 1.0)
        t += CTRL_DT
        p = _pitch(env)
        dev = max(dev, abs(p - base))
        if env.sim.fsm != S_BALANCING:
            fell = True
            break
        v = abs(env.sim.ground_truth()["v_fwd"])
        ok_run = ok_run + 1 if (abs(p - base) < 1.5 and v < 0.06) else 0
        if settle is None and ok_run >= 60:
            settle = t - 0.3
    drift = float(np.linalg.norm(_xy(env) - x0))
    settle = settle if settle is not None else 3.0
    ok = not fell and settle < 3.0
    reward = (20.0 if ok else 0.0) - (100.0 if fell else 0.0) - 0.4 * dev - 3.0 * settle - 1.0 * drift
    return dict(success=ok, reward=reward, fell=fell, push_n=round(f, 2),
                push_dev_deg=round(dev, 2), settle_s=round(settle, 3), drift_m=round(drift, 3))


def task_balance_track(env: FlamyEnv, r) -> dict:
    if not env.balance_start():
        return dict(success=False, reward=-100.0, fell=True, note="never balanced")
    env.run_until(lambda: False, 1.0, lambda: 1.0)
    v_ref = float(r.uniform(0.2, 0.4))
    env._drive = (v_ref, 0.0)
    vs, ps, fell, t = [], [], False, 0.0
    while t < 6.5:
        if t >= 4.0:
            env._drive = (0.0, 0.0)
        env.tick(1, 1.0)
        t += CTRL_DT
        g = env.sim.ground_truth()
        ps.append(g["pitch_deg"])
        if 2.0 <= t < 4.0:
            vs.append(g["v_fwd"])
        if env.sim.fsm != S_BALANCING:
            fell = True
            break
    env._drive = None
    v_err = float(np.sqrt(np.mean((np.array(vs) - v_ref) ** 2))) if vs else v_ref
    stop_v = abs(env.sim.ground_truth()["v_fwd"]) if not fell else 1.0
    ok = not fell and v_err < 0.1 * max(v_ref, 0.1) + 0.02
    reward = (20.0 if ok else 0.0) - (100.0 if fell else 0.0) - 30.0 * v_err - 10.0 * stop_v - 0.2 * float(np.std(ps))
    return dict(success=ok, reward=reward, fell=fell,
                v_ref=round(v_ref, 3), v_err=round(v_err, 4), stop_v=round(stop_v, 3),
                pitch_std_deg=round(float(np.std(ps)), 3))


def _getup_common(env: FlamyEnv, r, timeout=14.0) -> dict:
    s = env.sim
    env.run_until(lambda: False, 0.8)                     # settle on the stand / nose
    x0 = _xy(env)
    env.peak_servo = 0.0
    env.send(P.MODE, P.mode(1))
    env.send(P.ARM, P.arm(True))
    t0 = s.time
    t_up = None
    tries_seen = 0

    def cond():
        nonlocal t_up
        if s.fsm == S_BALANCING and t_up is None:
            t_up = s.time - t0
        return s.fsm == S_FALLEN or (t_up is not None and s.time - t0 > t_up + 1.5)

    env.run_until(cond, timeout, lambda: _upright_reward(env))
    tries_seen = s.sup.getup_tries
    ok = (s.fsm == S_BALANCING and abs(_pitch(env)) < 6.0 and s.stand_deg() < 10.0 and t_up is not None)
    drift = float(np.linalg.norm(_xy(env) - x0))
    t_up_v = t_up if t_up is not None else timeout
    reward = (100.0 if ok else 0.0) - 6.0 * t_up_v - 3.0 * max(0.0, env.peak_servo - SERVO_SOFT_NM) - 20.0 * drift \
        - (50.0 if env.min_phone <= 0 else 0.0) + env._ret
    return dict(success=ok and env.min_phone > 0, reward=reward, t_up_s=round(t_up_v, 3), tries=int(tries_seen),
                drift_m=round(drift, 3), final_state=P.STATES[s.fsm] if s.fsm < len(P.STATES) else s.fsm)


def _parking(env: FlamyEnv) -> bool:
    """The stand is a parking leg (skill runtime kind TAIL, Flamy's MG90S stand): one rest pose, no push, no catch."""
    return env.sim.geom.kind == SR.TAIL


SERVO_SOFT_NM = 0.15   # reward: stand servo torque above this costs (MG90S stall is 0.216 N m at 6 V)


def task_get_up_rest(env: FlamyEnv, r) -> dict:
    if _parking(env):                                     # parked on the leg: the wheels stand the body up
        env.sim.place_resting()
        out = _getup_common(env, r)
        out["alpha0"] = round(90.0 + env.sim.geom.park_pitch_deg(), 1)
        return out
    alpha = float(r.uniform(2.5, 60.0))
    rest = SR.rest_pitch_deg(max(alpha, 1.0))
    q = env.sim.geom.q_touch_deg(rest) if alpha > 3.0 else 0.0
    env._pose_lying(rest + (0.0 if alpha > 3.0 else -0.5), q)
    env.sim.sup.enter(S_RESTING)                          # where rest_down / catch leave it
    out = _getup_common(env, r)
    out["alpha0"] = round(alpha, 1)
    return out


def task_get_up_nose(env: FlamyEnv, r) -> dict:
    env._pose_lying(BUMPER_REST_DEG + float(r.uniform(-1.5, 1.0)), 0.0)
    return _getup_common(env, r, timeout=8.0)


def task_get_up_guard(env: FlamyEnv, r) -> dict:
    """Nose + phone guard (~79-100 deg, wheels in the air): not recoverable by wheel thrust. Success = the robot
    ends cleanly - gives up in FALLEN (expected), or, when the randomized pose rolled back onto the nose
    bumper while settling, actually got up - with the phone never touching. A run that ends anywhere else
    (still trying, stuck in ARMED_WAIT) or touches the phone fails."""
    env._pose_lying(GUARD_REST_DEG + float(r.uniform(-2.0, 2.0)), 0.0)
    out = _getup_common(env, r, timeout=8.0)
    s = env.sim
    gave_up = s.fsm == S_FALLEN
    recovered = bool(out["success"])
    out.update(success=(gave_up or recovered) and env.min_phone > 0,
               reward=(50.0 if (gave_up or recovered) else 0.0) - 20.0 * out["drift_m"] * gave_up,
               gave_up=gave_up, recovered=recovered)
    return out


def _rest_ok(env, alpha, tol=6.0):
    s = env.sim
    a_meas = 90.0 + _pitch(env)
    c = env.contacts()
    # on the foot, never the nose / guard / phone; the chassis' rear-bottom edge brushing the floor near
    # alpha 31-34 deg (a CAD fact, see docs/SKILLS.md) still counts as resting
    ok_set = {"left_tire", "right_tire", "stand_foot", "stand_arm_l", "stand_arm_r", "stand_arm_l2", "stand_arm_r2",
              "col_chassis", "col_servo", "col_stand_bracket"}
    clean = c <= ok_set and "stand_foot" in c
    return s.fsm == S_RESTING and abs(a_meas - alpha) < tol and clean, a_meas, c


def task_rest_down(env: FlamyEnv, r) -> dict:
    alpha = float(r.uniform(10.0, 60.0))
    env.sim.set_param("stand_rest_deg", alpha)             # a parking leg ignores it: it has one lean
    if _parking(env):
        alpha = 90.0 + env.sim.geom.park_pitch_deg()
    if not env.balance_start():
        return dict(success=False, reward=-100.0, note="never balanced")
    env.run_until(lambda: False, 1.0)
    x0 = _xy(env)
    env.peak_servo = 0.0
    env.send(P.ARM, P.arm(False))
    t0 = env.sim.time
    t_rest = None

    def cond():
        nonlocal t_rest
        if env.sim.fsm == S_RESTING and t_rest is None:
            t_rest = env.sim.time - t0
        return env.sim.fsm in (S_FALLEN, S_IDLE) or (t_rest is not None and env.sim.time - t0 > t_rest + 0.8)

    env.run_until(cond, 12.0)
    ok, a_meas, c = _rest_ok(env, alpha, tol=2.5 if _parking(env) else 6.0)
    drift = float(np.linalg.norm(_xy(env) - x0))
    t_v = t_rest if t_rest is not None else 12.0
    reward = (100.0 if ok else 0.0) - 4.0 * t_v - 2.0 * abs(a_meas - alpha) - 3.0 * max(0.0, env.peak_servo - SERVO_SOFT_NM) \
        - 20.0 * drift - (50.0 if env.min_phone <= 0 else 0.0)
    return dict(success=ok and env.min_phone > 0, reward=reward, alpha=round(alpha, 1), alpha_meas=round(a_meas, 1),
                t_rest_s=round(t_v, 3), drift_m=round(drift, 3), contacts=sorted(c))


def task_catch(env: FlamyEnv, r) -> dict:
    if _parking(env):
        return dict(success=False, reward=-100.0, note="not available: a parking leg cannot catch a fall")
    alpha = float(r.uniform(20.0, 60.0))
    env.sim.set_param("stand_rest_deg", alpha)
    if not env.balance_start():
        return dict(success=False, reward=-100.0, note="never balanced")
    env.run_until(lambda: False, 1.0)
    x0 = _xy(env)
    f = -float(r.uniform(15.0, 30.0))
    env.sim.push(f, 0.2)
    fell = env.run_until(lambda: env.sim.fsm != S_BALANCING, 3.0)
    if not fell:
        return dict(success=False, reward=0.0, note="did not fall", push_n=round(f, 1))
    env.peak_servo = 0.0
    t0 = env.sim.time
    t_rest = None

    def cond():
        nonlocal t_rest
        if env.sim.fsm == S_RESTING and t_rest is None:
            t_rest = env.sim.time - t0
        return env.sim.fsm == S_FALLEN or (t_rest is not None and env.sim.time - t0 > t_rest + 0.8)

    env.run_until(cond, 8.0)
    ok, a_meas, c = _rest_ok(env, alpha, tol=8.0)
    drift = float(np.linalg.norm(_xy(env) - x0))
    t_v = t_rest if t_rest is not None else 8.0
    reward = (100.0 if ok else 0.0) - 5.0 * t_v - 1.0 * abs(a_meas - alpha) - 3.0 * max(0.0, env.peak_servo - 1.8) \
        - (50.0 if env.min_phone <= 0 else 0.0)
    return dict(success=ok and env.min_phone > 0, reward=reward, alpha=round(alpha, 1), alpha_meas=round(a_meas, 1),
                push_n=round(f, 1), t_rest_s=round(t_v, 3), drift_m=round(drift, 3), contacts=sorted(c))


def _turn(env: FlamyEnv, r, sign: float) -> dict:
    s = env.sim
    if not env.balance_start():
        return dict(success=False, reward=-100.0, note="never balanced")
    env.run_until(lambda: False, 1.0)
    goal = float(r.uniform(30.0, 180.0))
    sid = SK["turn_left"] if sign > 0 else SK["turn_right"]
    arg_sign = -1.0 if r.random() < 0.25 else 1.0          # FWP1 allows a signed arg; the skill uses |arg|
    x0 = _xy(env)
    yaw0 = env.yaw()
    acc = 0.0
    last = yaw0
    ps = []
    env.send(P.SKILL, P.skill(sid, 1, arg_sign * goal * 100))
    t0 = s.time
    t_done = None
    peak = 0.0
    fell = False
    while s.time - t0 < 10.0:
        env.tick(1, 0.0)
        y = env.yaw()
        acc += math.atan2(math.sin(y - last), math.cos(y - last))
        last = y
        turned = math.degrees(acc) * sign
        peak = max(peak, turned)
        ps.append(_pitch(env))
        if s.fsm != S_BALANCING:
            fell = True
            break
        if t_done is None and s.runtime.active is None and s.time - t0 > 0.02:
            t_done = s.time - t0
        if t_done is not None and s.time - t0 > t_done + 1.5:
            break
    turned = math.degrees(acc) * sign
    err = turned - goal
    drift = float(np.linalg.norm(_xy(env) - x0))
    t_v = t_done if t_done is not None else 10.0
    over = max(0.0, peak - goal)
    reward = -(100.0 if fell else 0.0) - 1.0 * abs(err) - 0.5 * over - 3.0 * t_v - 20.0 * drift
    return dict(success=not fell and abs(err) < 5.0, reward=reward, goal_deg=round(goal, 1),
                err_deg=round(err, 2), overshoot_deg=round(over, 2), t_done_s=round(t_v, 3), drift_m=round(drift, 3),
                pitch_std_deg=round(float(np.std(ps)) if ps else 0.0, 3), fell=fell)


def task_turn_left(env, r):
    return _turn(env, r, 1.0)


def task_turn_right(env, r):
    return _turn(env, r, -1.0)


def task_drive_straight(env: FlamyEnv, r) -> dict:
    s = env.sim
    if not env.balance_start():
        return dict(success=False, reward=-100.0, note="never balanced")
    env.run_until(lambda: False, 1.0)
    goal = float(r.uniform(0.3, 0.8))
    x0 = _xy(env)
    h0 = env.yaw()
    env.send(P.SKILL, P.skill(SK["drive_straight"], 1, goal * 1000))
    t0 = s.time
    t_done = None
    fell = False
    while s.time - t0 < 12.0:
        env.tick(1, 0.0)
        if s.fsm != S_BALANCING:
            fell = True
            break
        if t_done is None and s.runtime.active is None and s.time - t0 > 0.02:
            t_done = s.time - t0
        if t_done is not None and s.time - t0 > t_done + 1.5:
            break
    d = _xy(env) - x0
    fwd = np.array([math.cos(h0), math.sin(h0)])
    along = float(d @ fwd)
    lateral = float(abs(d[0] * -fwd[1] + d[1] * fwd[0]))
    err = along - goal
    hd = math.degrees(math.atan2(math.sin(env.yaw() - h0), math.cos(env.yaw() - h0)))
    t_v = t_done if t_done is not None else 12.0
    reward = -(100.0 if fell else 0.0) - 100.0 * abs(err) - 100.0 * lateral - 0.5 * abs(hd) - 2.0 * t_v
    return dict(success=not fell and abs(err) < 0.05 and lateral < 0.05, reward=reward, goal_m=round(goal, 3),
                err_m=round(err, 4), lateral_m=round(lateral, 4), heading_err_deg=round(hd, 2), t_done_s=round(t_v, 3),
                fell=fell)


TASKS: Dict[str, Callable[[FlamyEnv, Any], dict]] = {
    "balance_push": task_balance_push, "balance_track": task_balance_track,
    "get_up_rest": task_get_up_rest, "get_up_nose": task_get_up_nose, "get_up_guard": task_get_up_guard,
    "rest_down": task_rest_down, "catch": task_catch,
    "turn_left": task_turn_left, "turn_right": task_turn_right, "drive_straight": task_drive_straight,
}

# which tasks score which skill (training mix / evaluation scenarios)
SKILL_TASKS = {
    "balance": ["balance_push", "balance_track"],
    "get_up": ["get_up_rest", "get_up_nose", "get_up_guard"],
    "rest_down": ["rest_down"],
    "catch": ["catch"],
    "turn_left": ["turn_left"],
    "turn_right": ["turn_right"],
    "drive_straight": ["drive_straight"],
}

# ------------------------------------------------------------------------------ per-process env cache
_ENVS: Dict[tuple, FlamyEnv] = {}


def get_env(terrain: str = "flat", terrain_seed: int = 0, load_packages: bool = False) -> FlamyEnv:
    """load_packages=True: FlamySim exactly as Studio runs it, robots/flamy/skills/ packages loaded by the
    runtime itself (final check of promoted skills); False: built-ins only, candidates injected per episode."""
    key = (terrain, terrain_seed, bool(load_packages))
    if key not in _ENVS:
        _ENVS[key] = FlamyEnv(terrain, terrain_seed, load_packages=load_packages)
    return _ENVS[key]


def evaluate(job: dict) -> dict:
    """Picklable worker entry: {task, terrain, seed, policy?, randomize?} -> metrics (never raises)."""
    try:
        env = get_env(job.get("terrain", "flat"), int(job.get("terrain_seed", 0)), bool(job.get("installed", False)))
        return env.run_episode(job["task"], int(job["seed"]), job.get("policy"), bool(job.get("randomize", True)))
    except Exception as e:  # a crashing candidate scores as a failure, the search goes on
        return dict(success=False, reward=-200.0, error=f"{type(e).__name__}: {e}", task=job.get("task"),
                    terrain=job.get("terrain"), seed=job.get("seed"))
