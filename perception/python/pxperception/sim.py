"""MuJoCo test room for the perception stack: a rendered phone-height camera on a simulated
ground robot, a noisy IMU (gravity with balance bob, gyro with bias), and ground truth on a
separate channel (SensorFrame.meta["truth"] -> recorder / evaluator, never the engine).

The robot is kinematic (unicycle with command TTL, acceleration limits and contact stop): this
harness is for perception and navigation, not balance. Flamy's balance stays in its own sim and
on the ESP32.
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterator, List, Optional, Tuple

import numpy as np

from .sources import PROC_H, PROC_W, SensorFrame, bgr_to_inputs

os.environ.setdefault("MUJOCO_GL", "egl")


@dataclass
class Box:
    x: float
    y: float
    sx: float      # half sizes
    sy: float
    h: float
    rgba: str
    yaw: float = 0.0


@dataclass
class Cyl:
    x: float
    y: float
    r: float
    h: float
    rgba: str


SCENES: Dict[str, Dict[str, Any]] = {
    # 5 m x 4 m room, furniture along the walls, a free loop around a central table.
    "room01": {
        "size": (5.0, 4.0),
        "start": (-1.6, -1.2, 0.0),
        "boxes": [
            Box(1.6, 1.45, 0.7, 0.35, 0.45, "0.35 0.42 0.55 1"),      # sofa
            Box(-1.9, 1.5, 0.45, 0.3, 0.8, "0.55 0.38 0.25 1"),       # cabinet
            Box(2.1, -1.4, 0.3, 0.45, 0.6, "0.25 0.5 0.35 1"),        # shelf
            Box(0.0, 0.0, 0.5, 0.35, 0.05, "0.6 0.5 0.4 1"),          # low table top (on legs below)
            Box(-0.7, -1.75, 0.25, 0.2, 0.35, "0.7 0.3 0.25 1"),      # box
        ],
        "cyls": [Cyl(x, y, 0.025, 0.4, "0.2 0.2 0.2 1") for x in (-0.45, 0.45) for y in (-0.3, 0.3)]
                + [Cyl(0.8, -0.55, 0.12, 0.7, "0.75 0.75 0.7 1")],   # plant pot
        # A loop around the table for scripted (non-navigating) runs.
        "tour": [(-1.6, -1.2), (1.2, -1.2), (1.3, 0.6), (-1.2, 0.8), (-1.6, -1.0), (-0.2, -1.2)],
    },
    # Empty textured floor: odometry-only sanity scene.
    "floor": {"size": (8.0, 8.0), "start": (0.0, 0.0, 0.0), "boxes": [], "cyls": [],
              "tour": [(0, 0), (1.5, 0), (1.5, 1.0), (0, 1.0), (0, 0.05)]},
}


ASSET_DIR = Path(__file__).resolve().parents[2] / "data" / "sim_assets"


def noise_texture(name: str, seed: int, base: Tuple[float, float, float], contrast: float, size: int = 1024) -> str:
    """Multi-scale value noise (wood / carpet / concrete-like). Cached as a PNG under perception/data."""
    import cv2
    path = ASSET_DIR / f"{name}_{seed}.png"
    if path.exists():
        return str(path)
    ASSET_DIR.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    img = np.zeros((size, size), np.float32)
    for cells, w in ((256, 0.45), (64, 0.35), (16, 0.2)):
        small = rng.random((cells, cells)).astype(np.float32)
        img += w * cv2.resize(small, (size, size), interpolation=cv2.INTER_CUBIC)
    img = (img - img.mean()) / (img.std() + 1e-6)
    rgb = np.stack([np.clip(255 * (b + contrast * img), 0, 255) for b in base[::-1]], -1).astype(np.uint8)  # BGR
    cv2.imwrite(str(path), rgb)
    return str(path)


def build_mjcf(scene: Dict[str, Any], seed: int) -> str:
    floor_png = noise_texture("floor", seed, (0.55, 0.42, 0.3), 0.12)
    wall_png = noise_texture("wall", seed + 1, (0.8, 0.78, 0.74), 0.09)
    poster_png = noise_texture("poster", seed + 2, (0.5, 0.45, 0.4), 0.35, size=256)
    W, H = scene["size"]
    wall_h = 2.5
    geoms = []
    for i, b in enumerate(scene["boxes"]):
        z = b.h if b.h > 0.1 else 0.42  # the table top floats on its legs
        geoms.append(f'<geom name="box{i}" type="box" pos="{b.x} {b.y} {z - b.h / 2 if b.h > 0.1 else z}" '
                     f'size="{b.sx} {b.sy} {b.h / 2 if b.h > 0.1 else b.h}" euler="0 0 {b.yaw}" material="furn{i % 3}" rgba="{b.rgba}"/>')
    for i, c in enumerate(scene["cyls"]):
        geoms.append(f'<geom name="cyl{i}" type="cylinder" pos="{c.x} {c.y} {c.h / 2}" size="{c.r} {c.h / 2}" rgba="{c.rgba}"/>')
    walls = [
        (0, H / 2, W / 2, 0.05), (0, -H / 2, W / 2, 0.05), (W / 2, 0, 0.05, H / 2), (-W / 2, 0, 0.05, H / 2),
    ]
    # posters / picture frames on the walls (real rooms have them; they give features at eye level)
    for i, (x, y, sx, sy) in enumerate([(-1.0, H / 2 - 0.06, 0.4, 0.01), (1.2, H / 2 - 0.06, 0.3, 0.01),
                                        (W / 2 - 0.06, 0.3, 0.01, 0.35), (-W / 2 + 0.06, -0.5, 0.01, 0.45),
                                        (0.3, -H / 2 + 0.06, 0.5, 0.01)]):
        geoms.append(f'<geom name="poster{i}" type="box" pos="{x} {y} 1.45" size="{sx} {sy} 0.3" material="poster" contype="0" conaffinity="0"/>')
    for i, (x, y, sx, sy) in enumerate(walls):
        geoms.append(f'<geom name="wall{i}" type="box" pos="{x} {y} {wall_h / 2}" size="{sx} {sy} {wall_h / 2}" material="wall{i % 2}"/>')
    return f"""
<mujoco model="px_room">
  <visual><global offwidth="{PROC_W * 2}" offheight="{PROC_H * 2}"/><quality shadowsize="1024"/>
    <headlight ambient="0.35 0.35 0.35" diffuse="0.45 0.45 0.45"/></visual>
  <asset>
    <texture name="floor" type="2d" file="{floor_png}"/>
    <material name="floor" texture="floor" texrepeat="0.33 0.33" texuniform="true"/>
    <texture name="wall0" type="cube" file="{wall_png}"/>
    <texture name="wall1" type="cube" file="{wall_png}"/>
    <texture name="poster" type="cube" file="{poster_png}"/>
    <material name="poster" texture="poster"/>
    <material name="wall0" texture="wall0" texrepeat="1 1"/>
    <material name="wall1" texture="wall1" rgba="0.85 0.9 1 1"/>
    <texture name="furn" type="2d" builtin="checker" rgb1="0.5 0.4 0.3" rgb2="0.4 0.32 0.24" width="64" height="64"/>
    <material name="furn0" texture="furn" texrepeat="4 4"/>
    <material name="furn1"/>
    <material name="furn2" texture="furn" texrepeat="2 2"/>
  </asset>
  <worldbody>
    <light pos="0 0 2.6" dir="0 0 -1" diffuse="0.5 0.5 0.5" castshadow="false"/>
    <light pos="1.5 1 2.4" dir="-0.3 -0.2 -1" diffuse="0.25 0.25 0.25" castshadow="false"/>
    <geom name="floor" type="plane" size="{W / 2 + 1} {H / 2 + 1} 0.1" material="floor"/>
    {''.join(geoms)}
    <camera name="phone" pos="0 0 0.3" fovy="58"/>
  </worldbody>
</mujoco>"""


def obstacles_2d(scene: Dict[str, Any]) -> List[Tuple[str, Tuple[float, ...]]]:
    """Footprints of everything a 35 cm tall robot can hit (truth for collisions and map metrics)."""
    W, H = scene["size"]
    out = [("box", (0, H / 2, W / 2, 0.05)), ("box", (0, -H / 2, W / 2, 0.05)),
           ("box", (W / 2, 0, 0.05, H / 2)), ("box", (-W / 2, 0, 0.05, H / 2))]
    for b in scene["boxes"]:
        if b.h > 0.1:
            out.append(("box", (b.x, b.y, b.sx, b.sy)))
    for c in scene["cyls"]:
        out.append(("cyl", (c.x, c.y, c.r)))
    return out


def truth_grid(scene: Dict[str, Any], res: float = 0.05) -> Tuple[np.ndarray, Tuple[float, float]]:
    """Occupancy truth: 1 = obstacle footprint, 0 = free floor inside the room."""
    W, H = scene["size"]
    x0, y0 = -W / 2 - 0.1, -H / 2 - 0.1
    nx, ny = int((W + 0.2) / res), int((H + 0.2) / res)
    xs = x0 + (np.arange(nx) + 0.5) * res
    ys = y0 + (np.arange(ny) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    occ = np.zeros((ny, nx), np.uint8)
    for kind, p in obstacles_2d(scene):
        if kind == "box":
            occ |= ((np.abs(X - p[0]) <= p[2]) & (np.abs(Y - p[1]) <= p[3])).astype(np.uint8)
        else:
            occ |= (np.hypot(X - p[0], Y - p[1]) <= p[2]).astype(np.uint8)
    occ |= ((np.abs(X) > W / 2) | (np.abs(Y) > H / 2)).astype(np.uint8)
    return occ, (x0, y0)


class SimRobotAdapter:
    """Robot capability adapter for the sim: commands expire after their TTL like FWP1 DRIVE."""

    def __init__(self, room: "SimRoom", drive: bool):
        self.room, self.drives = room, drive

    def command(self, cmd: Dict[str, Any]) -> None:
        if self.drives:
            self.room.cmd = (cmd["v"], cmd["w"], time.monotonic() if self.room.realtime else self.room.t,
                             cmd["ttl_ms"] / 1000.0)

    def stop(self) -> None:
        self.room.cmd = (0.0, 0.0, 0.0, 0.0)


class SimRoom:
    camera_height = 0.30
    camera_pitch = math.radians(28)

    def __init__(self, scene: str = "room01", seed: int = 1, realtime: bool = True, fps: float = 15.0,
                 depth: bool = False, max_frames: Optional[int] = None, gyro_bias: float = 0.004,
                 bob_deg: float = 1.5, roll_deg: float = 0.0):
        import mujoco
        self.mj = mujoco
        self.scene_name = scene
        self.scene = SCENES[scene]
        self.model = mujoco.MjModel.from_xml_string(build_mjcf(self.scene, seed))
        self.data = mujoco.MjData(self.model)
        self.renderer = mujoco.Renderer(self.model, PROC_H, PROC_W)
        self.cam_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_CAMERA, "phone")
        self.rng = np.random.default_rng(seed)
        self.realtime, self.fps, self.depth = realtime, fps, depth
        self.max_frames = max_frames
        x, y, yaw = self.scene["start"]
        self.pose = np.array([x, y, yaw], dtype=float)
        self.v = self.w = 0.0
        self.t = 0.0
        self.cmd = (0.0, 0.0, -1.0, 0.0)
        self.mode = "tour"
        self.tour_i = 1
        self.gyro_bias = gyro_bias
        self.bob = math.radians(bob_deg)
        self.roll = math.radians(roll_deg)
        self.collisions = 0
        self.in_collision = False
        self.obstacles = obstacles_2d(self.scene)
        self.sensor_id = f"mujoco:{scene}"
        fovy = math.radians(float(self.model.cam_fovy[self.cam_id]))
        self.fy = (PROC_H / 2) / math.tan(fovy / 2)
        self.fx = self.fy
        self.done = False

    def robot_adapter(self, drive: bool) -> SimRobotAdapter:
        self.mode = "drive" if drive else "tour"
        return SimRobotAdapter(self, drive)

    # ---- motion -------------------------------------------------------------------------------
    def _tour_command(self) -> Tuple[float, float]:
        pts = self.scene["tour"]
        if self.tour_i >= len(pts):
            self.done = True
            return 0.0, 0.0
        tx, ty = pts[self.tour_i]
        x, y, th = self.pose
        d = math.hypot(tx - x, ty - y)
        if d < 0.06:
            self.tour_i += 1
            return 0.0, 0.0
        err = math.atan2(ty - y, tx - x) - th
        err = math.atan2(math.sin(err), math.cos(err))
        if abs(err) > 0.25:
            return 0.0, max(-0.8, min(0.8, 2.0 * err))
        return min(0.18, 0.5 * d + 0.05), 2.0 * err

    def _collides(self, x: float, y: float, r: float = 0.12) -> bool:
        for kind, p in self.obstacles:
            if kind == "box":
                dx, dy = max(abs(x - p[0]) - p[2], 0), max(abs(y - p[1]) - p[3], 0)
                if math.hypot(dx, dy) < r:
                    return True
            elif math.hypot(x - p[0], y - p[1]) < r + p[2]:
                return True
        return False

    def _advance(self, dt: float) -> None:
        if self.mode == "tour":
            v_t, w_t = self._tour_command()
        else:
            v, w, t0, ttl = self.cmd
            now = time.monotonic() if self.realtime else self.t
            v_t, w_t = (v, w) if now - t0 <= ttl else (0.0, 0.0)   # command expiry, like the ESP32
        a, aw = 0.4 * dt, 3.0 * dt
        self.v += max(-a, min(a, v_t - self.v))
        self.w += max(-aw, min(aw, w_t - self.w))
        x, y, th = self.pose
        nx, ny = x + self.v * math.cos(th) * dt, y + self.v * math.sin(th) * dt
        if self._collides(nx, ny):
            if not self.in_collision:
                self.collisions += 1
            self.in_collision = True
            self.v = 0.0
            nx, ny = x, y
        else:
            self.in_collision = False
        self.pose = np.array([nx, ny, math.atan2(math.sin(th + self.w * dt), math.cos(th + self.w * dt))])
        self.t += dt

    # ---- sensors ------------------------------------------------------------------------------
    def frames(self) -> Iterator[SensorFrame]:
        import cv2
        mj = self.mj
        dt = 1.0 / self.fps
        n = 0
        t_wall = time.monotonic()
        while not self.done and (self.max_frames is None or n < self.max_frames):
            self._advance(dt)
            x, y, th = self.pose
            pitch = self.camera_pitch + self.bob * math.sin(2 * math.pi * 0.7 * self.t)  # balancer bob
            f = np.array([math.cos(th) * math.cos(pitch), math.sin(th) * math.cos(pitch), -math.sin(pitch)])
            right = np.array([math.sin(th), -math.cos(th), 0.0])
            up = np.cross(right, f)
            roll = self.roll * math.sin(2 * math.pi * 0.31 * self.t + 1.0)   # carried / handheld sway
            right, up = right * math.cos(roll) + up * math.sin(roll), up * math.cos(roll) - right * math.sin(roll)
            R = np.stack([right, up, -f], axis=1)  # MuJoCo camera: x right, y up, looks along -z
            q = np.zeros(4)
            mj.mju_mat2Quat(q, R.reshape(9))
            self.model.cam_pos[self.cam_id] = [x, y, self.camera_height]
            self.model.cam_quat[self.cam_id] = q
            mj.mj_forward(self.model, self.data)
            self.renderer.update_scene(self.data, camera=self.cam_id)
            rgb = self.renderer.render()
            depth = None
            if self.depth:
                self.renderer.enable_depth_rendering()
                self.renderer.update_scene(self.data, camera=self.cam_id)
                depth = self.renderer.render().astype(np.float32)
                self.renderer.disable_depth_rendering()
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            noise = self.rng.normal(0, 2.0, bgr.shape)
            bgr = np.clip(bgr.astype(np.float32) + noise, 0, 255).astype(np.uint8)
            small, gray, uv = bgr_to_inputs(bgr)
            ok, jp = cv2.imencode(".jpg", small, [cv2.IMWRITE_JPEG_QUALITY, 60])
            # IMU in the camera optical frame (x right, y down, z forward).
            down_w = np.array([0.0, 0.0, -1.0])
            g_true = np.array([down_w @ right, -(down_w @ up), down_w @ f])   # optical: x right, y down, z forward
            g = g_true + self.rng.normal(0, 0.01, 3)
            g /= np.linalg.norm(g)
            yaw_rate = self.w + self.gyro_bias + self.rng.normal(0, 0.01)
            up_cam = -g_true
            gyro = list(up_cam * yaw_rate)
            truth = {"x": float(x), "y": float(y), "yaw": float(th), "collisions": self.collisions,
                     "pitch_deg": math.degrees(math.asin(max(-1, min(1, g_true[2])))),
                     "roll_deg": math.degrees(math.atan2(-g_true[0], g_true[1]))}
            yield SensorFrame(int(self.t * 1e9), gray, self.fx, self.fy, PROC_W / 2, PROC_H / 2, gravity=list(g),
                              gyro=gyro, camera_height=self.camera_height, uv=uv, depth=depth,
                              jpeg=jp.tobytes() if ok else None, bgr=bgr, sensor_id=self.sensor_id,
                              meta={"truth": truth, "hfov_deg": math.degrees(2 * math.atan((PROC_W / 2) / self.fx))})
            n += 1
            if self.realtime:
                t_wall += dt
                time.sleep(max(0.0, t_wall - time.monotonic()))


def render_scan_video(path: str, scene: str = "room01", center=(0.3, 0.1), radius: float = 0.35, height: float = 1.25,
                      frames: int = 300, size=(640, 480), fovy_deg: float = 50.0, tilt_deg: float = 12.0, seed: int = 1):
    """A person in the room turning a full circle with the camera held out in front: the camera
    moves on a circle of `radius` around `center`, looking outward and a little down.
    Writes an mp4 and <path>.truth.json (camera centres, for evaluation only)."""
    import json
    import cv2
    import mujoco
    sc = SCENES[scene]
    xml = build_mjcf(sc, seed).replace('fovy="58"', f'fovy="{fovy_deg}"')
    xml = xml.replace(f'offwidth="{PROC_W * 2}" offheight="{PROC_H * 2}"', f'offwidth="{size[0]}" offheight="{size[1]}"')
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    r = mujoco.Renderer(model, size[1], size[0])
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "phone")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 30, size)
    tilt = math.radians(tilt_deg)
    truth = []
    for i in range(frames + 15):  # a little overlap past 360°
        a = 2 * math.pi * i / frames
        x, y = center[0] + radius * math.cos(a), center[1] + radius * math.sin(a)
        f = np.array([math.cos(a) * math.cos(tilt), math.sin(a) * math.cos(tilt), -math.sin(tilt)])
        right = np.array([math.sin(a), -math.cos(a), 0.0])
        up = np.cross(right, f)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.stack([right, up, -f], axis=1).reshape(9))
        model.cam_pos[cam] = [x, y, height]
        model.cam_quat[cam] = q
        mujoco.mj_forward(model, data)
        r.update_scene(data, camera=cam)
        out.write(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
        truth.append([x, y, height])
    out.release()
    f_px = (size[1] / 2) / math.tan(math.radians(fovy_deg) / 2)
    hfov = math.degrees(2 * math.atan(size[0] / 2 / f_px))
    Path(path + ".truth.json").write_text(json.dumps({"centers": truth, "hfov_deg": hfov, "camera_height": height,
                                                      "scene": scene, "radius": radius}))
    return hfov


def render_walk_video(path: str, scene: str = "room01", frames: int = 420, size=(640, 480), fovy_deg: float = 50.0,
                      height: float = 1.25, height_wobble: float = 0.08, seed: int = 1):
    """A person walking a loop around the room filming with a phone: the path goes around the
    central table, the camera looks partly ahead and partly at the walls, the height bobs by
    +-height_wobble with each step, and the walk ends where it started. Truth in <path>.truth.json."""
    import json
    import cv2
    import mujoco
    sc = SCENES[scene]
    xml = build_mjcf(sc, seed).replace('fovy="58"', f'fovy="{fovy_deg}"')
    xml = xml.replace(f'offwidth="{PROC_W * 2}" offheight="{PROC_H * 2}"', f'offwidth="{size[0]}" offheight="{size[1]}"')
    model = mujoco.MjModel.from_xml_string(xml)
    data = mujoco.MjData(model)
    r = mujoco.Renderer(model, size[1], size[0])
    cam = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, "phone")
    out = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*"mp4v"), 30, size)
    truth = []
    tilt = math.radians(14)
    for i in range(frames + 20):
        s = 2 * math.pi * i / frames
        # an ellipse around the table (table at the origin, 1.0 x 0.7 m)
        x, y = 1.25 * math.cos(s), 0.95 * math.sin(s)
        z = height + height_wobble * math.sin(2 * math.pi * i / 18.0)        # footsteps
        heading = s + math.pi / 2                                             # walking direction
        look = heading - math.radians(55) * (0.6 + 0.4 * math.sin(3 * s))     # look outward-ish at the walls
        f = np.array([math.cos(look) * math.cos(tilt), math.sin(look) * math.cos(tilt), -math.sin(tilt)])
        right = np.array([math.sin(look), -math.cos(look), 0.0])
        up = np.cross(right, f)
        q = np.zeros(4)
        mujoco.mju_mat2Quat(q, np.stack([right, up, -f], axis=1).reshape(9))
        model.cam_pos[cam] = [x, y, z]
        model.cam_quat[cam] = q
        mujoco.mj_forward(model, data)
        r.update_scene(data, camera=cam)
        out.write(cv2.cvtColor(r.render(), cv2.COLOR_RGB2BGR))
        truth.append([x, y, z])
    out.release()
    f_px = (size[1] / 2) / math.tan(math.radians(fovy_deg) / 2)
    hfov = math.degrees(2 * math.atan(size[0] / 2 / f_px))
    Path(path + ".truth.json").write_text(json.dumps({"centers": truth, "hfov_deg": hfov, "camera_height": height,
                                                      "scene": scene, "kind": "walk"}))
    return hfov
