"""Generate the Rover 6 simulation / description models from the CAD mass properties.

    python3 robots/rover6/cad/export_models.py              # after freecadcmd build_rover6.py
    python3 robots/rover6/cad/export_models.py --estimate   # no CAD yet: box-estimate masses (prototyping)

Reads  cad/mass_properties.json  (written by build_rover6.py) and writes:
  urdf/rover6.urdf               flat URDF (Studio's CAD view + ROS), meshes in metres, primitives for collision
  mjcf/rover6.xml                MuJoCo robot: 2 hip servos + 4 steering servos (position actuators with the
                                 STS3215 torque limit), 6 wheel velocity actuators (TT gear motor torque-speed line), IMU
  mjcf/scene.xml + rough.hfield + terrains.json   all terrains side by side in lanes (Rover6Sim.set_terrain)
  robot.yaml                     rewrites the `physical:` and `mass_properties:` sections only
"""
import json
import math
import os
import re
import struct
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROBOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import rover6_geometry as G  # noqa: E402

# terrain lanes (y centre of each lane, m). Robot starts at x = start_x facing +x.
LANES = {
    "flat": dict(y=0.0, start_x=0.0),
    "rough": dict(y=2.0, start_x=-0.45),
    "rocks": dict(y=4.0, start_x=-0.45),
    "step": dict(y=-2.0, start_x=-0.45),
    "ramp": dict(y=-4.0, start_x=-0.45),
}
STEP_H = 0.080            # one wheel diameter, the classic rocker-bogie obstacle
RAMP_DEG = 20.0
KINDS = ("base", "rocker", "bogie", "steer", "wheel")
SERVO_KP = 20.0           # N m / rad: the STS3215 (7.4 V variant, 1.91 N m) reaches its stall torque ~5.5 deg off target
SERVO_KV = 0.25           # N m s / rad


def f(x, n=6):
    return f"{x:.{n}g}"


def v3(a, k=1.0):
    return " ".join(f(c * k) for c in a)


# ----------------------------------------------------------------------------------- estimate mode
def box_inertia(m, sx, sy, sz):
    return dict(ixx=m * (sy * sy + sz * sz) / 12, iyy=m * (sx * sx + sz * sz) / 12, izz=m * (sx * sx + sy * sy) / 12,
                ixy=0.0, ixz=0.0, iyz=0.0)


def estimate_mp():
    """Rough box-based mass properties (LEFT-side link frames) for prototyping before the CAD runs."""
    types = {
        "base": dict(mass_kg=0.80, com_m=[0.01, 0.0, 0.01], inertia_kg_m2=box_inertia(0.80, 0.26, 0.18, 0.16)),
        "rocker": dict(mass_kg=0.125, com_m=[0.08, 0.02, -0.015], inertia_kg_m2=box_inertia(0.125, 0.18, 0.04, 0.04)),
        "bogie": dict(mass_kg=0.115, com_m=[-0.03, 0.02, 0.0], inertia_kg_m2=box_inertia(0.115, 0.15, 0.04, 0.05)),
        "steer": dict(mass_kg=0.027, com_m=[0.0, -0.02, 0.01], inertia_kg_m2=box_inertia(0.027, 0.03, 0.02, 0.06)),
        "wheel": dict(mass_kg=0.045, com_m=[0.0, 0.0, 0.0], inertia_kg_m2=dict(ixx=2.6e-5, iyy=3.6e-5, izz=2.6e-5, ixy=0, ixz=0, iyz=0)),
    }
    return assemble_mp(types, frames=None, parts_g={}, source="estimate")


def mirror_props(t, s):
    c = list(t["com_m"]); I = dict(t["inertia_kg_m2"])
    if s < 0:
        c[1] = -c[1]; I["ixy"] = -I["ixy"]; I["iyz"] = -I["iyz"]
    return dict(mass_kg=t["mass_kg"], com_m=c, inertia_kg_m2=I)


def assemble_mp(types, frames, parts_g, source):
    """Expand per-type (left-side) properties onto all 15 links of the tree."""
    P = G.P
    links = {}
    tot_m = 0.0; tot_c = np.zeros(3)
    for n in G.tree():
        lp = mirror_props(types[n["kind"]], n["side"] if n["side"] else 1)
        lp.update(type=n["kind"], parent=n["parent"], joint=n["joint"], joint_type=n["jtype"],
                  xyz_m=[c / 1000.0 for c in n["xyz"]], axis=list(n["axis"]) if n["axis"] else None,
                  limit_rad=n["range"])
        links[n["name"]] = lp
        tot_m += lp["mass_kg"]
        tot_c += lp["mass_kg"] * (np.array(n["abs"]) / 1000.0 + np.array(lp["com_m"]))
    tot_c /= tot_m
    z0 = P["hip_h"] / 1000.0
    if frames is None:
        t = math.radians(P["phone_tilt"])
        frames = dict(imu_link=dict(xyz_m=[0.0, 0.03, -0.04]),
                      phone_link=dict(xyz_m=[0.092, 0.0, 0.235], rpy=[0, t, 0]),
                      phone_camera_link=dict(xyz_m=[0.098, 0.05, 0.245], rpy=[0, t, 0]),
                      overall_height_mm=P["hip_h"] + 280.0)
    return dict(units="SI (kg, m, kg m^2); inertia about each link's CoM, axes = link axes",
                frame="base_link origin on the centreline at the hip axis; x forward, y left, z up",
                source=source, params=dict(P), link_types=types, links=links,
                total=dict(mass_kg=tot_m, com_m=list(tot_c), com_height_above_ground_m=float(tot_c[2] + z0),
                           base_origin_height_m=z0),
                frames=frames, parts_g=parts_g)


# ----------------------------------------------------------------------------------- collision primitives
def collision(n, P):
    """Collision primitives of one link, in its link frame (mm): list of (type, dict).  Mirrors build_rover6.py:
    arms as capsules, each steering servo (+ collar) as a box above its wheel, the corner bracket leg as a capsule."""
    s = n["side"]; out = []
    R = P["wheel_d"] / 2.0
    horn = R + P["horn_above"]                                 # steering horn face above the wheel centre (build_rover6.HORN_Z)

    def servo_box(c):                                 # STS3215 (45.2 x 24.7 x 35, shaft 10.1 from one end) + its saddle
        sx, sy, sz = c["xyz"]
        sg = 1 if c["abs"][0] > 0 else -1             # the case runs from the steer axis towards the hip
        return ("box", dict(c=(sx - sg * 13.9, sy, sz + horn + 19.8), h=(27.0, 15.3, 17.0)))
    def tt_box(w):                                    # upright TT motor + mount plate, inboard of the wheel at w
        yi = w[1] - s * (P["wheel_w"] / 2 + P["tt_gap"] + 8.0)
        return ("capsule", dict(r=11.3, a=(w[0], yi, w[2] - 5.0), b=(w[0], yi, w[2] + 43.0)))   # round gearbox end
    if n["kind"] in ("rocker", "bogie"):
        kids = [c for c in G.tree() if c["parent"] == n["name"]]
        st = next(c for c in kids if c["kind"] == "steer")
        sx, sy, sz = st["xyz"]
        sg = 1 if sx > 0 else -1
        out.append(("capsule", dict(r=6.0, a=(0, 0, 0), b=(sx - sg * 24.0, 0, sz + horn + 26.7))))    # arm to its saddle pad
        out.append(servo_box(st))
        for c in kids:
            if c["kind"] == "bogie":
                out.append(("capsule", dict(r=7.0, a=(0, 0, 0), b=(c["xyz"][0], 0, c["xyz"][2]))))
            elif c["kind"] == "wheel":                # middle leg + foot
                out.append(("capsule", dict(r=7.0, a=(0, 0, 0), b=(c["xyz"][0], 0, c["xyz"][2] + 2.0))))
                out.append(tt_box(c["xyz"]))
    elif n["kind"] == "steer":
        # C bracket: inner leg down the inside of the wheel (inboard = -y on the left)
        out.append(tt_box((0.0, 0.0, 0.0)))
    return out


# ----------------------------------------------------------------------------------- URDF (flat)
COLORS = dict(warm_grey="0.725 0.702 0.659 1", ember="1.0 0.357 0.122 1", beam_grey="0.66 0.63 0.59 1",
              tyre="0.17 0.165 0.16 1", servo="0.23 0.235 0.25 1")
LINK_MAT = dict(base="warm_grey", rocker="ember", bogie="ember", steer="beam_grey", wheel="tyre")


def mesh_name(n):
    return "base_link" if n["kind"] == "base" else f"{n['kind']}_{'left' if n['side'] > 0 else 'right'}"


def write_urdf(mp, meshes=True):
    P = mp["params"]; L = mp["links"]; fr = mp["frames"]
    s = ['<?xml version="1.0"?>',
         "<!-- GENERATED by robots/rover6/cad/export_models.py from cad/mass_properties.json. Do not edit.",
         "  Rover 6: six-wheel rocker-bogie rover (Curiosity layout), iPhone 13 brain on a mast.",
         f"  base_link origin: centreline at the hip axis, {P['hip_h']:g} mm above flat ground; x forward, y left, z up.",
         "  Joints: left/right_rocker = HIP SERVOS (STS3215, axis -y, + = nose up); left/right_bogie = passive (axis -y,",
         "  + = nose up); <side>_front/rear_steer = STEERING SERVOS (STS3215, axis +z through the wheel centre, + = left);",
         "  <side>_wheel_1..3 = TT gear motors beside the drums (1 front, 2 middle, 3 rear).",
         "  phone_camera_link = iPhone 13 rear wide camera, looking forward (+x) and down by the head tilt. -->",
         '<robot name="rover6">']
    for k, c in COLORS.items():
        s.append(f'  <material name="{k}"><color rgba="{c}"/></material>')
    s.append('  <link name="base_footprint"/>')
    s.append(f'  <joint name="base_footprint_joint" type="fixed"><parent link="base_footprint"/><child link="base_link"/>'
             f'<origin xyz="0 0 {f(P["hip_h"] / 1000)}"/></joint>')

    def inertial(l):
        I = l["inertia_kg_m2"]
        return (f'    <inertial><origin xyz="{v3(l["com_m"])}"/><mass value="{f(l["mass_kg"])}"/>'
                f'<inertia ixx="{f(I["ixx"])}" ixy="{f(I["ixy"])}" ixz="{f(I["ixz"])}" iyy="{f(I["iyy"])}" iyz="{f(I["iyz"])}" izz="{f(I["izz"])}"/></inertial>')

    def capsule_urdf(a, b, r):
        a, b = np.array(a) / 1000, np.array(b) / 1000
        d = b - a; L_ = float(np.linalg.norm(d)); c = (a + b) / 2
        if L_ < 1e-9:
            return ""
        d /= L_
        pitch = math.atan2(math.hypot(d[0], d[1]), d[2]); yaw = math.atan2(d[1], d[0])
        return (f'    <collision><origin xyz="{v3(c)}" rpy="0 {f(pitch)} {f(yaw)}"/>'
                f'<geometry><cylinder radius="{f(r / 1000)}" length="{f(L_)}"/></geometry></collision>')

    for n in G.tree():
        l = L[n["name"]]
        s.append(f'  <link name="{n["name"]}">')
        s.append(inertial(l))
        if meshes:
            s.append(f'    <visual><geometry><mesh filename="package://rover6_description/meshes/{mesh_name(n)}.stl"/></geometry>'
                     f'<material name="{LINK_MAT[n["kind"]]}"/></visual>')
        if n["kind"] == "base":
            hz = (P["body_z0"] + P["body_h"] / 2) / 1000
            s.append(f'    <collision><origin xyz="0 0 {f(hz)}"/><geometry><box size="{f(P["body_l"] / 1000)} {f(P["body_w"] / 1000)} {f(P["body_h"] / 1000)}"/></geometry></collision>')
            pz = fr["phone_link"]["xyz_m"]
            s.append(f'    <collision><origin xyz="{v3(pz)}" rpy="0 {f(math.radians(P["phone_tilt"]))} 0"/>'
                     f'<geometry><box size="0.02 {f(P["phone_h"] / 1000 + 0.008)} {f(P["phone_w"] / 1000 + 0.008)}"/></geometry></collision>')
        elif n["kind"] == "wheel":
            s.append(f'    <collision><origin rpy="{f(math.pi / 2)} 0 0"/><geometry><cylinder radius="{f(P["wheel_d"] / 2000)}" length="{f(P["wheel_w"] / 1000)}"/></geometry></collision>')
        for typ, g in collision(n, P):
            if typ == "capsule":
                s.append(capsule_urdf(g["a"], g["b"], g["r"]))
            else:
                s.append(f'    <collision><origin xyz="{v3(g["c"], 0.001)}"/><geometry><box size="{v3([2 * h for h in g["h"]], 0.001)}"/></geometry></collision>')
        s.append("  </link>")
        if n["parent"]:
            lim = ""
            if n["jtype"] == "revolute":
                eff = P["servo_stall_nm"] if n["actuated"] else 0.0
                lim = f'<limit lower="{f(-n["range"])}" upper="{f(n["range"])}" effort="{f(eff)}" velocity="{f(P["servo_speed_rad_s"])}"/>'
            elif n["jtype"] == "continuous":
                lim = '<limit effort="0.24" velocity="10.5"/>'
            s.append(f'  <joint name="{n["joint"]}" type="{n["jtype"]}"><parent link="{n["parent"]}"/><child link="{n["name"]}"/>'
                     f'<origin xyz="{v3(n["xyz"], 0.001)}"/><axis xyz="{v3(n["axis"])}"/>{lim}</joint>')
    for name, key in (("imu_link", "imu_link"), ("phone_link", "phone_link"), ("phone_camera_link", "phone_camera_link")):
        fx = fr[key]
        s.append(f'  <link name="{name}"/>')
        s.append(f'  <joint name="{name}_joint" type="fixed"><parent link="base_link"/><child link="{name}"/>'
                 f'<origin xyz="{v3(fx["xyz_m"])}" rpy="{v3(fx.get("rpy", [0, 0, 0]))}"/></joint>')
    s.append('  <link name="phone_camera_optical_frame"/>')
    s.append('  <joint name="phone_camera_optical_joint" type="fixed"><parent link="phone_camera_link"/>'
             f'<child link="phone_camera_optical_frame"/><origin rpy="{f(-math.pi / 2)} 0 {f(-math.pi / 2)}"/></joint>')
    s.append("</robot>\n")
    os.makedirs(os.path.join(ROBOT, "urdf"), exist_ok=True)
    open(os.path.join(ROBOT, "urdf", "rover6.urdf"), "w").write("\n".join(s))


# ----------------------------------------------------------------------------------- MJCF robot
def write_mjcf(mp, meshes=True):
    P = mp["params"]; L = mp["links"]; fr = mp["frames"]
    R = P["wheel_d"] / 2000.0; WW = P["wheel_w"] / 1000.0
    z0 = mp["total"]["base_origin_height_m"]
    rotor = P["motor_rotor_reflected"]
    full = lambda I: f"{f(I['ixx'])} {f(I['iyy'])} {f(I['izz'])} {f(I['ixy'])} {f(I['ixz'])} {f(I['iyz'])}"
    tr = G.tree()
    kids = {}
    for n in tr:
        kids.setdefault(n["parent"], []).append(n)
    # TT gear motor at 6 V, at the wheel (rover6_geometry.P motor_*); velocity servo kv = Ts/w0, ctrl = duty x w0
    TS, W0 = P["motor_stall_nm"], P["motor_no_load_rpm"] * 2 * math.pi / 60
    kv = TS / W0
    ST = P["servo_stall_nm"]
    b = L["base_link"]
    pz = fr["phone_link"]["xyz_m"]
    cam = fr["phone_camera_link"]
    tilt = math.radians(P["phone_tilt"])
    hw, hl, hh = P["body_w"] / 2000, P["body_l"] / 2000, P["body_h"] / 2000
    bz = (P["body_z0"] + P["body_h"] / 2) / 1000
    out = [f"""<!-- GENERATED by robots/rover6/cad/export_models.py from cad/mass_properties.json ({mp.get('source', 'cad')}). Do not edit.
     Rover 6: six-wheel rocker-bogie rover.  base_link origin = centreline at the hip axis ({z0 * 1000:.0f} mm above flat
     ground), x forward (mast/camera), y left, z up.
     Hips: 2 STS3215 servos (position actuators, kp {SERVO_KP:g} N m/rad, torque limited to {ST:g} N m) turn the rockers;
     Rover6Sim feeds them a VIRTUAL DIFFERENTIAL (only the common mode is held, the difference is free).
     Bogies: passive hinges.  Steering: 4 STS3215 position actuators about z through the corner wheel centres.
     Wheels: 6 TT gear motor (1:120, 6 V) velocity actuators, kv = Ts/w0 (the DC-motor torque-speed line, ctrl = duty x w0).
     Robot geoms never collide with each other (contype 2 / conaffinity 0); terrain geoms use conaffinity 2. -->
<mujoco model="rover6">
  <compiler angle="radian" meshdir="../meshes" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast"><flag multiccd="enable"/></option>
  <default>
    <default class="r6_visual"><geom contype="0" conaffinity="0" group="1" density="0"/></default>
    <default class="r6_col"><geom contype="2" conaffinity="0" group="3" density="0" rgba="0.8 0.5 0.3 0.25" friction="0.6 0.01 0.0005"/></default>
    <default class="r6_tyre"><geom type="cylinder" contype="2" conaffinity="0" group="3" density="0" size="{f(R)} {f(WW / 2)}"
        zaxis="0 1 0" friction="1.0 0.02 0.0005" condim="3" solref="0.008 1" solimp="0.9 0.97 0.002" rgba="0.15 0.15 0.15 0.5"/></default>
    <default class="hip"><joint type="hinge" damping="0.05" armature="0.004" frictionloss="0.02"/></default>
    <default class="bogie_hinge"><joint type="hinge" damping="0.02" armature="0.0002" frictionloss="0.002"/></default>
    <default class="steer"><joint type="hinge" damping="0.05" armature="0.002" frictionloss="0.02"/></default>
    <default class="wheel_hinge"><joint type="hinge" axis="0 1 0" damping="0.0002" frictionloss="0.0015" armature="{f(rotor)}"/></default>
    <default class="tt"><velocity kv="{f(kv)}" forcerange="-{f(TS)} {f(TS)}" ctrlrange="-{f(1.5 * W0)} {f(1.5 * W0)}"/></default>
    <default class="sts3215"><position kp="{f(SERVO_KP)}" kv="{f(SERVO_KV)}" forcerange="-{f(ST)} {f(ST)}"/></default>
  </default>
  <asset>
"""]
    if meshes:
        for k in KINDS:
            for sd in (("",) if k == "base" else ("_left", "_right")):
                mn = "base_link" if k == "base" else k + sd
                out.append(f'    <mesh name="r6_{mn}" file="{mn}.stl"/>\n')
    out.append("""    <material name="r6_body" rgba="0.725 0.702 0.659 1"/>
    <material name="r6_ember" rgba="1.0 0.357 0.122 1"/>
    <material name="r6_beam" rgba="0.66 0.63 0.59 1"/>
    <material name="r6_tyre" rgba="0.17 0.165 0.16 1"/>
  </asset>
  <worldbody>
""")
    ind = "    "
    out.append(f"""{ind}<body name="base_link" pos="0 0 {f(z0 + 0.004)}">
{ind}  <freejoint name="root"/>
{ind}  <inertial pos="{v3(b['com_m'])}" mass="{f(b['mass_kg'])}" fullinertia="{full(b['inertia_kg_m2'])}"/>
""")
    if meshes:
        out.append(f'{ind}  <geom name="base_visual" class="r6_visual" type="mesh" mesh="r6_base_link" material="r6_body"/>\n')
    out.append(f"""{ind}  <geom name="col_body" class="r6_col" type="box" pos="0 0 {f(bz)}" size="{f(hl)} {f(hw)} {f(hh)}"/>
{ind}  <geom name="col_phone" class="r6_col" type="box" pos="{v3(pz)}" euler="0 {f(tilt)} 0" size="0.01 {f(P['phone_h'] / 2000 + 0.004)} {f(P['phone_w'] / 2000 + 0.004)}"/>
{ind}  <site name="imu" pos="{v3(fr['imu_link']['xyz_m'])}" size="0.006" rgba="0.1 0.6 1 1"/>
{ind}  <site name="phone" pos="{v3(pz)}" size="0.004" rgba="1 1 0 1"/>
{ind}  <camera name="phone_rear" pos="{v3(cam['xyz_m'])}" xyaxes="0 -1 0 {f(math.sin(tilt))} 0 {f(math.cos(tilt))}" fovy="62"/>
{ind}  <camera name="chase" pos="-1.0 -0.7 0.6" xyaxes="0.57 -0.82 0 0.25 0.17 0.95" mode="trackcom"/>
""")
    cls = dict(rocker="hip", bogie="bogie_hinge", steer="steer")
    mat = dict(rocker="r6_ember", bogie="r6_ember", steer="r6_beam", wheel="r6_tyre")

    def emit(n, depth):
        pad = "    " + "  " * depth
        l = L[n["name"]]
        side = "left" if n["side"] > 0 else "right"
        out.append(f'{pad}<body name="{n["name"]}" pos="{v3(n["xyz"], 0.001)}">\n')
        if n["kind"] == "wheel":
            out.append(f'{pad}  <joint name="{n["joint"]}" class="wheel_hinge"/>\n')
        else:
            out.append(f'{pad}  <joint name="{n["joint"]}" class="{cls[n["kind"]]}" axis="{v3(n["axis"])}" range="{f(-n["range"])} {f(n["range"])}"/>\n')
        out.append(f'{pad}  <inertial pos="{v3(l["com_m"])}" mass="{f(l["mass_kg"])}" fullinertia="{full(l["inertia_kg_m2"])}"/>\n')
        if meshes:
            out.append(f'{pad}  <geom class="r6_visual" type="mesh" mesh="r6_{n["kind"]}_{side}" material="{mat[n["kind"]]}"/>\n')
        if n["kind"] == "wheel":
            out.append(f'{pad}  <geom name="{n["name"]}_tyre" class="r6_tyre"/>\n')
        for typ, g in collision(n, mp["params"]):
            if typ == "capsule":
                out.append(f'{pad}  <geom class="r6_col" type="capsule" size="{f(g["r"] / 1000)}" fromto="{v3(g["a"], 0.001)} {v3(g["b"], 0.001)}"/>\n')
            else:
                out.append(f'{pad}  <geom class="r6_col" type="box" pos="{v3(g["c"], 0.001)}" size="{v3(g["h"], 0.001)}"/>\n')
        for c in kids.get(n["name"], []):
            emit(c, depth + 1)
        out.append(f"{pad}</body>\n")

    for c in kids["base_link"]:
        emit(c, 1)
    out.append(f"{ind}</body>\n  </worldbody>\n  <actuator>\n")
    for n in tr:
        if n["kind"] in ("rocker", "steer"):
            out.append(f'    <position name="{n["joint"]}_servo" class="sts3215" joint="{n["joint"]}" ctrlrange="{f(-n["range"])} {f(n["range"])}"/>\n')
    for n in tr:
        if n["kind"] == "wheel":
            out.append(f'    <velocity name="{n["name"]}_motor" class="tt" joint="{n["joint"]}"/>\n')
    out.append("  </actuator>\n  <sensor>\n")
    out.append('    <accelerometer name="imu_accel" site="imu"/>\n    <gyro name="imu_gyro" site="imu"/>\n')
    out.append('    <framequat name="base_quat" objtype="site" objname="imu"/>\n')
    for n in tr:
        if n["kind"] in ("rocker", "bogie", "steer"):
            out.append(f'    <jointpos name="q_{n["joint"]}" joint="{n["joint"]}"/>\n')
    out.append("  </sensor>\n</mujoco>\n")
    os.makedirs(os.path.join(ROBOT, "mjcf"), exist_ok=True)
    open(os.path.join(ROBOT, "mjcf", "rover6.xml"), "w").write("".join(out))
    return kv, TS, W0


# ----------------------------------------------------------------------------------- terrains
def rough_field(nrow=60, ncol=200, seed=7):
    """Smooth random bumps 0..1 (x along columns), tapered to 0 at the borders."""
    rng = np.random.default_rng(seed)
    y = np.linspace(-0.6, 0.6, nrow)[:, None]; x = np.linspace(-2.0, 2.0, ncol)[None, :]
    h = np.zeros((nrow, ncol))
    for _ in range(140):
        cx, cy = rng.uniform(-2.0, 2.0), rng.uniform(-0.6, 0.6)
        sx, sy = rng.uniform(0.05, 0.16), rng.uniform(0.05, 0.16)
        h += rng.uniform(0.3, 1.0) * np.exp(-((x - cx) / sx) ** 2 - ((y - cy) / sy) ** 2)
    h -= h.min(); h /= h.max()
    taper = np.clip((2.0 - np.abs(x)) / 0.25, 0, 1) * np.clip((0.6 - np.abs(y)) / 0.15, 0, 1)
    return h * taper


def write_scene():
    mj = os.path.join(ROBOT, "mjcf")
    nrow, ncol = 60, 200
    h = rough_field(nrow, ncol).astype(np.float32)
    with open(os.path.join(mj, "rough.hfield"), "wb") as fh:
        fh.write(struct.pack("<ii", nrow, ncol)); fh.write(h.tobytes())
    rng = np.random.default_rng(11)
    ly = LANES
    rocks = []
    for i in range(34):
        x = rng.uniform(0.25, 3.6); y = ly["rocks"]["y"] + rng.uniform(-0.45, 0.45)
        if rng.random() < 0.6:
            sx, sy, sz = rng.uniform(0.02, 0.05), rng.uniform(0.02, 0.05), rng.uniform(0.012, 0.03)
            e = (rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3), rng.uniform(0, math.pi))
            rocks.append(f'    <geom name="rock{i}" class="terrain" material="rock" type="box" pos="{f(x)} {f(y)} {f(sz * 0.55)}" size="{f(sx)} {f(sy)} {f(sz)}" euler="{v3(e)}"/>')
        else:
            r = rng.uniform(0.012, 0.025); L2 = rng.uniform(0.02, 0.06); a = rng.uniform(0, math.pi)
            dx, dy = L2 * math.cos(a), L2 * math.sin(a)
            rocks.append(f'    <geom name="rock{i}" class="terrain" material="rock" type="capsule" size="{f(r)}" fromto="{f(x - dx)} {f(y - dy)} {f(r * 0.5)} {f(x + dx)} {f(y + dy)} {f(r * 0.5)}"/>')
    th = math.radians(RAMP_DEG); RL = 1.4; t = 0.02; x0 = 0.25; yr = ly["ramp"]["y"]
    n = (-math.sin(th), 0, math.cos(th)); mid = (x0 + RL / 2 * math.cos(th), RL / 2 * math.sin(th))
    rc = (mid[0] - t / 2 * n[0], mid[1] - t / 2 * n[2])
    top = RL * math.sin(th); xtop = x0 + RL * math.cos(th)
    s = f"""<!-- GENERATED by robots/rover6/cad/export_models.py. Rover 6 test terrains, side by side in lanes along +x:
       flat  y={ly['flat']['y']:+.0f} m   plain floor
       rough y={ly['rough']['y']:+.0f} m   heightfield (rough.hfield), 4.0 x 1.2 m, bumps 0..60 mm, 0.05-0.16 m wavelength
       rocks y={ly['rocks']['y']:+.0f} m   34 scattered boxes / capsules, 12-35 mm proud
       step  y={ly['step']['y']:+.0f} m   {STEP_H * 1000:.0f} mm rock step at x = 0.3 m (one wheel diameter)
       ramp  y={ly['ramp']['y']:+.0f} m   {RAMP_DEG:.0f} deg ramp from x = {x0} m up to a {top * 1000:.0f} mm plateau
     Rover6Sim.set_terrain(name) teleports the rover to the start of a lane (all lanes always exist). -->
<mujoco model="rover6_scene">
  <include file="rover6.xml"/>
  <statistic center="1.0 0 0.15" extent="2.0"/>
  <visual>
    <headlight diffuse="0.5 0.5 0.5" ambient="0.25 0.25 0.25" specular="0 0 0"/>
    <rgba haze="0.95 0.94 0.92 1"/>
    <global azimuth="140" elevation="-20" offwidth="1280" offheight="720"/>
    <quality shadowsize="4096"/>
  </visual>
  <default>
    <!-- terrain friction is deliberately low: MuJoCo uses the max of the two geoms, so the tyre value rules -->
    <default class="terrain"><geom contype="1" conaffinity="2" friction="0.1 0.005 0.0001" condim="3"/></default>
  </default>
  <asset>
    <texture name="skybox" type="skybox" builtin="gradient" rgb1="0.96 0.95 0.93" rgb2="0.85 0.83 0.80" width="256" height="256"/>
    <texture name="floor_tex" type="2d" builtin="checker" rgb1="0.86 0.83 0.78" rgb2="0.80 0.77 0.72" width="512" height="512"/>
    <material name="floor" texture="floor_tex" texrepeat="10 10" reflectance="0.03"/>
    <material name="regolith" rgba="0.78 0.58 0.44 1"/>
    <material name="rock" rgba="0.48 0.44 0.41 1"/>
    <material name="ramp" rgba="0.62 0.45 0.30 1"/>
    <hfield name="rough" file="../mjcf/rough.hfield" size="2.0 0.6 0.06 0.02"/>
  </asset>
  <worldbody>
    <light name="key" pos="2.5 1.0 3.5" dir="-0.4 -0.3 -1" diffuse="0.7 0.68 0.65" castshadow="true"/>
    <light name="fill" pos="-2 -1.5 2.5" dir="0.5 0.4 -1" diffuse="0.3 0.3 0.32" castshadow="false"/>
    <geom name="floor" class="terrain" type="plane" pos="2 0 0" size="6 7 0.05" material="floor"/>
    <geom name="rough" class="terrain" type="hfield" hfield="rough" pos="2.05 {f(ly['rough']['y'])} 0" material="regolith"/>
{chr(10).join(rocks)}
    <geom name="step" class="terrain" type="box" pos="1.3 {f(ly['step']['y'])} {f(STEP_H / 2)}" size="1.0 0.6 {f(STEP_H / 2)}" material="rock"/>
    <geom name="ramp" class="terrain" type="box" pos="{f(rc[0])} {f(yr)} {f(rc[1])}" size="{f(RL / 2)} 0.6 {f(t / 2)}" euler="0 {f(-th)} 0" material="ramp"/>
    <geom name="ramp_top" class="terrain" type="box" pos="{f(xtop + 1.5)} {f(yr)} {f(top / 2)}" size="1.5 0.6 {f(top / 2)}" material="ramp"/>
  </worldbody>
</mujoco>
"""
    open(os.path.join(mj, "scene.xml"), "w").write(s)
    meta = dict(lanes=LANES, step_h_m=STEP_H, ramp_deg=RAMP_DEG, ramp_x0=x0, ramp_top_m=top, ramp_top_x=xtop,
                rough_x=[0.05, 4.05], rocks_x=[0.25, 3.6], step_x=0.3)
    json.dump(meta, open(os.path.join(mj, "terrains.json"), "w"), indent=1)


# ----------------------------------------------------------------------------------- robot.yaml
def write_yaml(mp, kv, TS, W0):
    P = mp["params"]; T = mp["link_types"]; tot = mp["total"]
    ypath = os.path.join(ROBOT, "robot.yaml")
    if not os.path.exists(ypath):
        return
    y = open(ypath).read()
    length = 2 * P["wheel_x"] + P["wheel_d"]
    width = 2 * P["wheel_y"] + P["wheel_w"]
    phys = f"""physical:                       # mm / g, from CAD (robots/rover6/cad/build_rover6.py + rover6_geometry.py)
  wheel_diameter: {P['wheel_d']:g}             # flat, thick drums
  wheel_width: {P['wheel_w']:g}
  wheelbase: {2 * P['wheel_x']:g}               # front to rear wheel centre (middle wheel under the hips)
  track: {2 * P['wheel_y']:g}                   # left-right wheel centre distance
  body_length: {P['body_l']:g}
  body_width: {P['body_w']:g}
  body_height: {P['body_h']:g}
  overall_length: {length:.0f}          # front tyre to rear tyre
  overall_width: {width:.0f}            # outer tyre face to outer tyre face
  overall_height: {mp['frames'].get('overall_height_mm', 0):.0f}           # floor -> top of the phone head
  ground_clearance: {P['hip_h'] + P['body_z0']:g}
  hip_height: {P['hip_h']:g}                # = base_link origin above flat ground
  wheel_x: {P['wheel_x']:g}
  wheel_y: {P['wheel_y']:g}
  bogie_x: {(1 if P['bogie_front'] else -1) * abs(P['bogie_x']):g}                 # bogie pivot x (base frame; + = bogie in front)
  bogie_z: {P['bogie_z']:g}
  mast_x: {P['mast_x']:g}
  mast_h: {P['mast_h']:g}
  joint_limits_deg: {{hip: {P['hip_range']:g}, bogie: {P['bogie_range']:g}, steer: {P['steer_range']:g}}}
  phone_mount: {{type: "iPhone 13 head on a Curiosity-style mast", orientation: landscape, camera: rear camera faces forward, screen faces back toward the user, tilt_deg: {P['phone_tilt']:g}}}
  motor_model: {{stall_torque_nm: {TS:g}, no_load_rad_s: {W0:.2f}, rated_v: 6, mjcf_kv: {kv:.5f}}}
  servo_model: {{type: "{G.SERVO['name']}", variant: "{G.SERVO['key']}", rated_v: {G.SERVO['rated_v']:g}, stall_torque_nm: {P['servo_stall_nm']:g}, speed_rad_s: {P['servo_speed_rad_s']:g}, stall_a: {G.SERVO['stall_a']:g}, mjcf_kp: {SERVO_KP:g}, mjcf_kv: {SERVO_KV:g}}}
"""
    mass = f"""mass_properties:                # SI, generated from CAD by robots/rover6/cad/export_models.py
  source: robots/rover6/cad/mass_properties.json ({mp.get('source', 'cad')})
  total_mass_kg: {tot['mass_kg']:.4f}
  com_m: [{', '.join(f'{c:.4f}' for c in tot['com_m'])}]          # base_link frame
  com_height_above_ground_m: {tot['com_height_above_ground_m']:.4f}
  body:   {{mass_kg: {T['base']['mass_kg']:.4f}, com_m: [{', '.join(f'{c:.4f}' for c in T['base']['com_m'])}]}}
  rocker: {{mass_kg: {T['rocker']['mass_kg']:.4f}, count: 2, note: arm + front steering servo}}
  bogie:  {{mass_kg: {T['bogie']['mass_kg']:.4f}, count: 2, note: arm + steering servo + middle wheel TT motor}}
  steer:  {{mass_kg: {T['steer']['mass_kg']:.4f}, count: 4, note: corner bracket + TT motor}}
  wheel:  {{mass_kg: {T['wheel']['mass_kg']:.4f}, count: 6, rotor_reflected_kg_m2: {P['motor_rotor_reflected']:g}}}
  measured: null
"""
    y = re.sub(r"(?ms)^physical:.*?(?=^\S)", phys + "\n", y, count=1)
    if re.search(r"(?m)^mass_properties:", y):
        y = re.sub(r"(?ms)^mass_properties:.*?(?=^\S)", mass + "\n", y, count=1)
    else:
        y = y.replace(phys + "\n", phys + "\n" + mass + "\n", 1)
    open(ypath, "w").write(y)


if __name__ == "__main__":
    est = "--estimate" in sys.argv
    if est:
        mp = estimate_mp()
    else:
        mp = json.load(open(os.path.join(HERE, "mass_properties.json")))
        G.P.update(mp["params"])
    have_meshes = all(os.path.exists(os.path.join(ROBOT, "meshes", f"{m}.stl"))
                      for m in ("base_link", "rocker_left", "bogie_left", "steer_left", "wheel_left"))
    kv, TS, W0 = write_mjcf(mp, meshes=have_meshes and not est)
    write_scene()
    write_urdf(mp, meshes=have_meshes and not est)
    if not est:
        write_yaml(mp, kv, TS, W0)
    print("rover6: %.1f g, CoM %s mm (base frame), CoM height %.1f mm; meshes=%s"
          % (mp["total"]["mass_kg"] * 1000, [round(c * 1000, 1) for c in mp["total"]["com_m"]],
             mp["total"]["com_height_above_ground_m"] * 1000, have_meshes and not est))
