"""Write the two shell-Flamy robot packages from the body CAD.

    FLAMY_HEAD=lock    freecadcmd robots/flamy_dc/cad/body/build_body.py
    FLAMY_HEAD=magsafe freecadcmd robots/flamy_dc/cad/body/build_body.py
    python3 robots/flamy_dc/cad/body/export_models.py

Reads  ../build/body_<head>.json + the part meshes beside it (per-part mass, centre of mass, inertia, link) and
body_report_<head>.json, and writes into robots/flamy_shell (locked holder) and robots/flamy_shell_mag (MagSafe):
  meshes/*.stl          one mesh per link, link frame, metres
  mjcf/flamy.xml        MuJoCo robot (scene.xml and flat.xml include it)
  urdf/<id>.urdf        flat URDF for the Studio CAD view
  robot.yaml            the `physical:` and `mass_properties:` sections only (the rest is hand-written)
Frames: base_link = axle centre, x forward, y left, z up.  Joint order = the other Flamys: wheels, stand_joint,
neck_pan_joint, neck_tilt_joint.  stand_joint is the parking tail on an MG90S: axis -y (parallel to the wheel axle),
0 = stowed in its slot on the back, + = the leg swings back and down; the joint range ends on the hard stop.
"""
import json
import math
import os
import re
import struct

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
CAD = os.path.dirname(HERE)
ROBOTS = os.path.dirname(os.path.dirname(CAD))
PKGS = dict(lock="flamy_shell", magsafe="flamy_shell_mag")
TT_STALL = 0.8 * 0.0980665            # N m per motor at 6 V
ROTOR = 1.6e-4                        # reflected TT rotor inertia at the wheel, kg m^2 (same estimate as Flamy 1)
MG90S_STALL, MG90S_W0 = 0.18, 10.5    # N m at 5 V, rad/s no-load (0.1 s / 60 deg)
PAN_Z = 117.5                         # neck_pan frame height (top of the turntable), mm


def read_stl(path):
    with open(path, "rb") as f:
        f.read(80)
        n = struct.unpack("<I", f.read(4))[0]
        a = np.frombuffer(f.read(n * 50), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    return a["v"].astype(np.float64)


def write_stl(path, tris):
    tris = np.asarray(tris, dtype=np.float32)
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1, keepdims=True)
    n = n / np.where(ln > 0, ln, 1.0)
    rec = np.zeros(len(tris), dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    rec["n"], rec["v"] = n, tris
    with open(path, "wb") as f:
        f.write(b"perceptx flamy shell".ljust(80, b" "))
        f.write(struct.pack("<I", len(tris)))
        f.write(rec.tobytes())


def combine(parts):
    """mass kg, com m, inertia about the com kg m^2 (3x3) of a list of manifest parts."""
    m = sum(p["mass_g"] for p in parts) / 1000.0
    if m <= 0:
        return 0.0, np.zeros(3), np.zeros((3, 3))
    com = sum(p["mass_g"] / 1000.0 * np.array(p["com_mm"]) / 1000.0 for p in parts) / m
    I = np.zeros((3, 3))
    for p in parts:
        mp_ = p["mass_g"] / 1000.0
        d = np.array(p["com_mm"]) / 1000.0 - com
        I += np.array(p["inertia_g_mm2"]) * 1e-9 + mp_ * (d @ d * np.eye(3) - np.outer(d, d))
    return m, com, I


def f(v, n=6):
    return ("%%.%dg" % n) % v


def vec(v, n=6):
    return " ".join(f(x, n) for x in v)


def full(I):
    return vec([I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]])


def export(head):
    rid = PKGS[head]
    pkg = os.path.join(ROBOTS, rid)
    man = json.load(open(os.path.join(CAD, "build", "body_%s.json" % head)))
    rep = json.load(open(os.path.join(HERE, "body_report_%s.json" % head)))
    F = rep["frames"]
    bdir = os.path.join(CAD, "build", "body_%s" % head)
    R, WY, WW = F["wheel_r_mm"] / 1000.0, F["track_mm"] / 2000.0, F["wheel_w_mm"] / 1000.0
    # Tyre-floor contact.  The tyre rolls on the flat of its tread, a line `tread_w_mm` wide.  Turning on the spot makes that
    # line scrub: with the load spread evenly along it the resisting moment is mu * N * tread / 4.  MuJoCo puts a
    # cylinder on a plane on two points at its ends, which scrub with mu * N * (length / 2), so the collision cylinder
    # is tread / 2 long (half-length tread / 4): same radius, same scrub moment as the real line.  condim 3: no extra
    # torsional friction on top (a full-width cylinder with condim 4 took 4 to 5 times the real moment and the
    # wheels could hardly turn the robot).
    TREAD = F["tread_w_mm"] / 1000.0
    NX = F["pan_axis_xy_mm"][0]
    TILT = np.array([F["tilt_axis_xz_mm"][0], 0.0, F["tilt_axis_xz_mm"][1]])
    TAILP = np.array(F["tail_pivot_mm"])
    ORIG = dict(base_link=np.zeros(3), left_wheel=np.array([0, WY * 1000, 0]), right_wheel=np.array([0, -WY * 1000, 0]),
                tail=TAILP, neck_pan=np.array([NX, 0.0, PAN_Z]), neck_tilt=TILT)
    links = {k: [p for p in man if p["link"] == k] for k in ORIG}
    for d in ("meshes", "mjcf", "urdf"):
        os.makedirs(os.path.join(pkg, d), exist_ok=True)
    MESH = dict(base_link="base_link", left_wheel="wheel", tail="tail", neck_pan="neck_pan", neck_tilt="neck_tilt")
    for lk, fn in MESH.items():
        tris = [read_stl(os.path.join(bdir, p["file"])) for p in links[lk]]
        write_stl(os.path.join(pkg, "meshes", fn + ".stl"), (np.concatenate(tris) - ORIG[lk]) / 1000.0)

    prop = {}
    for lk, ps in links.items():
        m, c, I = combine([p for p in ps if not p["render_only"]])
        prop[lk] = (m, c - ORIG[lk] / 1000.0, I)
    mt, ct, _ = combine([p for p in man if not p["render_only"]])
    body = [p for p in man if not p["render_only"] and "wheel" not in p["link"]]
    mb, cb, Ib = combine(body)
    pitch_I = Ib[1, 1] + mb * (cb[0] ** 2 + cb[2] ** 2)
    xb0, xb1, yb0, yb1, zb0, zb1 = [v / 1000.0 for v in F["body_box_mm"]]
    FOOT = (np.array(F["tail_foot_mm"]) - TAILP) / 1000.0       # foot centre in the tail frame, stowed
    FR, SMAX, TWH = F["tail_foot_r_mm"] / 1000.0, math.radians(F["tail_max_deg"]), F["tail_w_mm"] / 2000.0
    TL_ = rep["tail"]
    names = {p["name"] for p in man}
    box_of = "holder_cradle" if "holder_cradle" in names else "iphone13"
    hv = np.concatenate([read_stl(os.path.join(bdir, p["file"])).reshape(-1, 3) for p in man
                         if p["name"] in (box_of, "holder_cap", "mag_face", "mag_back", "mag_ledge", "iphone13")])
    c0, c1 = (hv.min(0) - TILT) / 1000.0, (hv.max(0) - TILT) / 1000.0
    ph = np.concatenate([read_stl(os.path.join(bdir, p["file"])).reshape(-1, 3) for p in man if p["name"] == "iphone13"])
    p0, p1 = (ph.min(0) - TILT) / 1000.0, (ph.max(0) - TILT) / 1000.0
    pc = (p0 + p1) / 2
    wm, wc, wI = prop["left_wheel"]
    tm, tc, tI = prop["tail"]
    pm, pcm, pI = prop["neck_pan"]
    lm, lc, lI = prop["neck_tilt"]
    bm, bc, bI = prop["base_link"]
    s_damp = MG90S_STALL / MG90S_W0
    tilt_z = (TILT[2] - PAN_Z) / 1000.0
    head_txt = "locked holder (cradle + latched cap)" if head == "lock" else "MagSafe puck (magnet ring + ledge)"

    mj = f"""<!-- GENERATED by robots/flamy_dc/cad/body/export_models.py from cad/body/build_body.py. Do not edit by hand.
     Shell Flamy, {head_txt}: two-wheeled balancer in a two-half printed body, frame = axle centre, x forward
     (screen), y left, z up.  Wheels: TT DC gear motors (1:48); the sim applies the motor torque itself
     (robots/flamy_dc/sim/flamy_dc_sim.py), the velocity actuators only carry the 6 V stall limit.
     stand_joint = the parking tail: a leg in a centre slot on the back, on an MG90S whose axis is parallel to the
     wheel axle (0 = stowed flush in the slot, + = swings back and down).  It is stowed or fully down
     ({TL_['q_down_deg']:g} deg); the joint range ends on the hard stop in the body ({TL_['q_stop_deg']:g} deg).  Down, the body rests on
     it leaning back {-TL_['park_pitch_deg']:g} deg and the floor force passes {TL_['park']['lever_arm_mm']:g} mm from the servo axis.  It cannot lift the body
     or catch a fall.  kp 4 N m/rad, force limit = MG90S stall {MG90S_STALL:g} N m at 5 V, joint damping = stall / no-load speed.
     Contacts: tyres, tail foot, body shell box, neck stalk, phone holder / phone. -->
<mujoco model="{rid}">
  <compiler angle="radian" meshdir="../meshes" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast"/>
  <default>
    <default class="flamy_visual"><geom contype="0" conaffinity="0" group="1" density="0"/></default>
    <default class="flamy_col"><geom group="3" density="0" rgba="0.8 0.5 0.3 0.3" friction="0.8 0.02 0.001"/></default>
  </default>
  <asset>
    <mesh name="flamy_base" file="base_link.stl"/>
    <mesh name="flamy_wheel" file="wheel.stl"/>
    <mesh name="flamy_stand" file="tail.stl"/>
    <mesh name="flamy_neck_pan" file="neck_pan.stl"/>
    <mesh name="flamy_neck_tilt" file="neck_tilt.stl"/>
    <material name="flamy_body" rgba="0.945 0.937 0.918 1"/>
    <material name="flamy_ember" rgba="1.0 0.357 0.122 1"/>
    <material name="flamy_dark" rgba="0.17 0.175 0.19 1"/>
  </asset>
  <worldbody>
    <body name="base_link" pos="0 0 {f(R)}">
      <freejoint name="root"/>
      <inertial pos="{vec(bc)}" mass="{f(bm)}" fullinertia="{full(bI)}"/>
      <geom name="base_visual" class="flamy_visual" type="mesh" mesh="flamy_base" material="flamy_body"/>
      <geom name="col_chassis" class="flamy_col" type="box" pos="{vec([(xb0 + xb1) / 2, 0, (zb0 + zb1) / 2])}" size="{vec([(xb1 - xb0) / 2, (yb1 - yb0) / 2 - 0.002, (zb1 - zb0) / 2])}"/>
      <site name="imu" pos="0 0 0" size="0.006" rgba="0.1 0.6 1 1"/>
      <site name="com" pos="{vec(cb)}" size="0.004" rgba="1 0 0 1"/>
      <camera name="chase" pos="-0.9 -0.5 0.45" xyaxes="0.5 -0.866 0 0.2 0.12 0.97" mode="trackcom"/>
      <body name="left_wheel" pos="0 {f(WY)} 0">
        <joint name="left_wheel_joint" type="hinge" axis="0 1 0" damping="0.0005" armature="{f(ROTOR)}" frictionloss="0.004"/>
        <inertial pos="{vec(wc)}" mass="{f(wm)}" diaginertia="{vec([wI[0, 0], wI[1, 1], wI[2, 2]])}"/>
        <geom name="left_wheel_visual" class="flamy_visual" type="mesh" mesh="flamy_wheel" material="flamy_body"/>
        <geom name="left_tire" type="cylinder" size="{f(R)} {f(TREAD / 4)}" zaxis="0 1 0" group="3" density="0"
              friction="1.0 0.01 0.0005" condim="3" rgba="0.2 0.2 0.2 0.4"/>
      </body>
      <body name="right_wheel" pos="0 {f(-WY)} 0">
        <joint name="right_wheel_joint" type="hinge" axis="0 1 0" damping="0.0005" armature="{f(ROTOR)}" frictionloss="0.004"/>
        <inertial pos="{vec([wc[0], -wc[1], wc[2]])}" mass="{f(wm)}" diaginertia="{vec([wI[0, 0], wI[1, 1], wI[2, 2]])}"/>
        <geom name="right_wheel_visual" class="flamy_visual" type="mesh" mesh="flamy_wheel" material="flamy_body" euler="0 0 3.14159265"/>
        <geom name="right_tire" type="cylinder" size="{f(R)} {f(TREAD / 4)}" zaxis="0 1 0" group="3" density="0"
              friction="1.0 0.01 0.0005" condim="3" rgba="0.2 0.2 0.2 0.4"/>
      </body>
      <body name="stand" pos="{vec(TAILP / 1000.0)}">
        <joint name="stand_joint" type="hinge" axis="0 -1 0" range="0 {f(SMAX)}" damping="{f(s_damp)}" armature="0.0005" frictionloss="0.004"/>
        <inertial pos="{vec(tc)}" mass="{f(tm)}" fullinertia="{full(tI)}"/>
        <geom name="stand_visual" class="flamy_visual" type="mesh" mesh="flamy_stand" material="flamy_ember"/>
        <geom name="stand_foot" type="capsule" fromto="{f(FOOT[0])} {f(-TWH)} {f(FOOT[2])} {f(FOOT[0])} {f(TWH)} {f(FOOT[2])}" size="{f(FR)}"
              group="3" density="0" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 0.5"/>
        <geom name="stand_arm" class="flamy_col" type="capsule" fromto="{f(FOOT[0])} 0 0 {f(FOOT[0])} 0 {f(FOOT[2])}" size="0.0035"/>
        <site name="stand_foot" type="capsule" fromto="{f(FOOT[0])} {f(-TWH)} {f(FOOT[2])} {f(FOOT[0])} {f(TWH)} {f(FOOT[2])}" size="{f(FR + 0.002)}" rgba="0 0 0 0" group="4"/>
      </body>
      <!-- the head: turntable + mast + stalk + hood pan about z; tilt block + mount + phone nod about -y (+ = look up).
           Two more MG90S position servos.  Declared after the wheels and the tail so their joint indices match the other Flamys. -->
      <body name="neck_pan" pos="{vec([NX / 1000.0, 0, PAN_Z / 1000.0])}">
        <joint name="neck_pan_joint" type="hinge" axis="0 0 1" range="-1.5708 1.5708" damping="{f(s_damp)}" armature="0.0005" frictionloss="0.004"/>
        <inertial pos="{vec(pcm)}" mass="{f(pm)}" fullinertia="{full(pI)}"/>
        <geom name="neck_pan_visual" class="flamy_visual" type="mesh" mesh="flamy_neck_pan" material="flamy_body"/>
        <geom name="col_stalk" class="flamy_col" type="capsule" fromto="-0.026 0 0.012 -0.026 0 0.095" size="0.012"/>
        <body name="neck_tilt" pos="0 0 {f(tilt_z)}">
          <joint name="neck_tilt_joint" type="hinge" axis="0 -1 0" range="-0.523599 1.0472" damping="{f(s_damp)}" armature="0.0005" frictionloss="0.004"/>
          <inertial pos="{vec(lc)}" mass="{f(lm)}" fullinertia="{full(lI)}"/>
          <geom name="neck_tilt_visual" class="flamy_visual" type="mesh" mesh="flamy_neck_tilt" material="flamy_dark"/>
          <geom name="col_case" class="flamy_col" type="box" pos="{vec((c0 + c1) / 2)}" size="{vec((c1 - c0) / 2)}" friction="0.6 0.005 0.0001"/>
          <geom name="col_phone" type="box" pos="{vec(pc)}" size="{vec((p1 - p0) / 2)}" contype="0" conaffinity="0" group="4" density="0" rgba="0 0 0 0"/>
          <site name="phone" pos="{vec(pc)}" size="0.004" rgba="1 1 0 1"/>
          <camera name="phone_rear" pos="{vec([p0[0] - 0.001, pc[1] + 0.06, pc[2] - 0.026])}" xyaxes="0 -1 0 0 0 1" fovy="60"/>
          <camera name="phone_front" pos="{vec([p1[0] + 0.001, pc[1] + 0.066, pc[2]])}" xyaxes="0 1 0 0 0 1" fovy="70"/>
        </body>
      </body>
    </body>
  </worldbody>
  <contact>
    <exclude body1="base_link" body2="left_wheel"/>
    <exclude body1="base_link" body2="right_wheel"/>
    <exclude body1="base_link" body2="stand"/>
    <exclude body1="base_link" body2="neck_pan"/>
    <exclude body1="base_link" body2="neck_tilt"/>
    <exclude body1="neck_pan" body2="neck_tilt"/>
  </contact>
  <custom>
    <!-- joint angle of the tail when it is down (parked): read by sim/ to build the parking-tail model -->
    <numeric name="stand_down_rad" data="{f(math.radians(F['tail_down_deg']))}"/>
  </custom>
  <actuator>
    <velocity name="left_motor" joint="left_wheel_joint" kv="0.25" forcerange="{f(-TT_STALL)} {f(TT_STALL)}"/>
    <velocity name="right_motor" joint="right_wheel_joint" kv="0.25" forcerange="{f(-TT_STALL)} {f(TT_STALL)}"/>
    <position name="stand_servo" joint="stand_joint" kp="4" ctrlrange="0 {f(SMAX)}" forcerange="{f(-MG90S_STALL)} {f(MG90S_STALL)}"/>
    <position name="neck_pan_servo" joint="neck_pan_joint" kp="4" ctrlrange="-1.5708 1.5708" forcerange="{f(-MG90S_STALL)} {f(MG90S_STALL)}"/>
    <position name="neck_tilt_servo" joint="neck_tilt_joint" kp="4" ctrlrange="-0.523599 1.0472" forcerange="{f(-MG90S_STALL)} {f(MG90S_STALL)}"/>
  </actuator>
  <sensor>
    <accelerometer name="imu_accel" site="imu"/>
    <gyro name="imu_gyro" site="imu"/>
    <framequat name="base_quat" objtype="site" objname="imu"/>
    <jointvel name="left_wheel_vel" joint="left_wheel_joint"/>
    <jointvel name="right_wheel_vel" joint="right_wheel_joint"/>
    <jointpos name="stand_pos" joint="stand_joint"/>
    <jointpos name="neck_pan_pos" joint="neck_pan_joint"/>
    <jointpos name="neck_tilt_pos" joint="neck_tilt_joint"/>
    <jointvel name="stand_vel" joint="stand_joint"/>
    <actuatorfrc name="stand_torque" actuator="stand_servo"/>
    <touch name="stand_touch" site="stand_foot"/>
  </sensor>
</mujoco>
"""
    open(os.path.join(pkg, "mjcf", "flamy.xml"), "w").write(mj)
    home = f"0 0 {f(R)} 1 0 0 0 0 0 0 0 0"
    open(os.path.join(pkg, "mjcf", "flat.xml"), "w").write(f"""<!-- GENERATED (export_models.py). The robot on an empty floor: used by training/ (eval, gain search). -->
<mujoco model="{rid}_flat">
  <include file="flamy.xml"/>
  <worldbody>
    <light name="key" pos="1 1 3" dir="-0.3 -0.3 -1" diffuse="0.7 0.7 0.7"/>
    <geom name="floor" type="plane" size="50 50 0.05" rgba="0.85 0.82 0.78 1" friction="1.0 0.01 0.0005"/>
  </worldbody>
  <keyframe>
    <key name="home" qpos="{home}"/>
  </keyframe>
</mujoco>
""")
    sc = open(os.path.join(ROBOTS, "flamy_dc", "mjcf", "scene.xml")).read()
    sc = re.sub(r'<key name="home" qpos="[^"]*"/>', f'<key name="home" qpos="{home} 0.4"/>', sc)
    sc = sc.replace("<!-- Flamy test scene", "<!-- GENERATED (export_models.py) from robots/flamy_dc/mjcf/scene.xml. Flamy test scene")
    open(os.path.join(pkg, "mjcf", "scene.xml"), "w").write(sc)

    # ---------------------------------------------------------------- URDF (Studio CAD view)
    def ulink(name, mesh, pr, rgba, rpy="0 0 0"):
        m, c, I = pr
        return f"""  <link name="{name}">
    <inertial>
      <origin rpy="0 0 0" xyz="{vec(c)}"/>
      <mass value="{f(m)}"/>
      <inertia ixx="{f(I[0, 0])}" ixy="{f(I[0, 1])}" ixz="{f(I[0, 2])}" iyy="{f(I[1, 1])}" iyz="{f(I[1, 2])}" izz="{f(I[2, 2])}"/>
    </inertial>
    <visual>
      <origin rpy="{rpy}" xyz="0 0 0"/>
      <geometry><mesh filename="package://flamy_description/meshes/{mesh}.stl" scale="1 1 1"/></geometry>
      <material name="{rgba[0]}"><color rgba="{rgba[1]}"/></material>
    </visual>
  </link>
"""

    def ujoint(name, typ, parent, child, xyz, axis, lim=None):
        l_ = f'\n    <limit lower="{f(lim[0])}" upper="{f(lim[1])}" effort="{f(lim[2])}" velocity="{f(lim[3])}"/>' if lim else ""
        return f"""  <joint name="{name}" type="{typ}">
    <parent link="{parent}"/>
    <child link="{child}"/>
    <origin rpy="0 0 0" xyz="{vec(xyz)}"/>
    <axis xyz="{axis}"/>{l_}
  </joint>
"""
    BODY, EMBER, DARK = ("flamy_body", "0.945 0.937 0.918 1"), ("flamy_ember", "1.0 0.357 0.122 1"), ("flamy_dark", "0.17 0.175 0.19 1")
    rw = (wm, np.array([wc[0], -wc[1], wc[2]]), wI)
    urdf = f"""<?xml version="1.0"?>
<!-- GENERATED by robots/flamy_dc/cad/body/export_models.py. Shell Flamy ({head_txt}).
     Frames and joints as mjcf/flamy.xml; stand_joint is the parking tail on an MG90S (axis -y, 0 = stowed, + = back and down). -->
<robot name="{rid}">
""" + ulink("base_link", "base_link", prop["base_link"], BODY) + ulink("stand", "tail", prop["tail"], EMBER) + \
        ujoint("stand_joint", "revolute", "base_link", "stand", TAILP / 1000.0, "0 -1 0", (0, SMAX, MG90S_STALL, MG90S_W0)) + \
        ulink("left_wheel", "wheel", prop["left_wheel"], BODY) + \
        ujoint("left_wheel_joint", "continuous", "base_link", "left_wheel", [0, WY, 0], "0 1 0") + \
        ulink("right_wheel", "wheel", rw, BODY, rpy="0 0 3.141592653589793") + \
        ujoint("right_wheel_joint", "continuous", "base_link", "right_wheel", [0, -WY, 0], "0 1 0") + \
        ulink("neck_pan", "neck_pan", prop["neck_pan"], BODY) + \
        ujoint("neck_pan_joint", "revolute", "base_link", "neck_pan", [NX / 1000.0, 0, PAN_Z / 1000.0], "0 0 1", (-1.5708, 1.5708, MG90S_STALL, MG90S_W0)) + \
        ulink("neck_tilt", "neck_tilt", prop["neck_tilt"], DARK) + \
        ujoint("neck_tilt_joint", "revolute", "neck_pan", "neck_tilt", [0, 0, tilt_z], "0 -1 0", (-0.523599, 1.0472, MG90S_STALL, MG90S_W0)) + "</robot>\n"
    open(os.path.join(pkg, "urdf", rid + ".urdf"), "w").write(urdf)

    # ---------------------------------------------------------------- robot.yaml: physical + mass_properties
    top = (hv.max(0)[2] + F["wheel_r_mm"])
    phys = f"""physical:                       # mm / g, from CAD (robots/flamy_dc/cad/body/build_body.py); rewritten by export_models.py
  wheel_diameter: {F['wheel_r_mm'] * 2:g}
  wheel_width: {F['wheel_w_mm']:g}
  track: {F['track_mm']:g}                    # wheel centre to centre
  body_width: {F['body_box_mm'][3] - F['body_box_mm'][2]:g}
  body_depth: {F['body_box_mm'][1] - F['body_box_mm'][0]:g}
  body_height: {F['body_box_mm'][5] - F['body_box_mm'][4]:g}
  height_to_phone_top: {top:.0f}       # floor -> top of the phone / holder
  phone_mount_height: {TILT[2] + pc[2] * 1000:.0f}       # axle -> phone centre, neck at its neutral pose
  phone_slide_x: {TILT[0] + pc[0] * 1000:.1f}
  neck_pan_deg: [-90, 90]          # MG90S under the roof, + = look left
  neck_tilt_deg: [-30, 60]         # MG90S on the fork, + = look up
  axle_height: {F['wheel_r_mm']:g}
  ground_clearance: {F['wheel_r_mm'] + F['body_box_mm'][4]:g}
  stand_pivot: [{TAILP[0]:g}, {TAILP[2]:g}]         # x, z from the axle: servo axis of the parking tail (parallel to the wheel axle)
  stand_leg_length: {math.hypot(FOOT[0], FOOT[2]) * 1000:.1f}        # pivot -> foot centre
  stand_down_deg: {F['tail_down_deg']:g}           # joint angle with the leg down (parked); 0 = stowed in the back slot
  stand_max_deg: {F['tail_max_deg']:g}            # joint range ends here, on the hard stop in the body
  park_lean_deg: {-F['tail_park_pitch_deg']:g}                # body lean (back) resting on the tail
  park_axis_offset: {TL_['park']['lever_arm_mm']:g}          # mm from the servo axis to the floor force, parked (+ = pushes the leg to its stop)
  park_holding_torque_nm: {TL_['park']['holding_torque_nm']:g}   # what the tail servo holds, parked (MG90S stall {MG90S_STALL:g} at 5 V)

"""
    massp = f"""mass_properties:                # SI, generated from CAD by robots/flamy_dc/cad/body/export_models.py
  source: robots/flamy_dc/cad/body/body_report_{head}.json
  total_mass_kg: {mt:.4f}
  com_from_axle_m: [{ct[0]:.4f}, {ct[1]:.4f}, {ct[2]:.4f}]
  body:        {{mass_kg: {mb:.4f}, com_m: [{cb[0]:.4f}, {cb[1]:.4f}, {cb[2]:.4f}], note: "everything but the wheels"}}
  wheel:       {{mass_kg: {wm:.4f}, iyy: {wI[1, 1]:.4e}, rotor_armature: {ROTOR:.1e}}}
  tail:        {{mass_kg: {tm:.4f}, pivot_m: [{TAILP[0] / 1000:.4f}, 0.0, {TAILP[2] / 1000:.4f}]}}
  head_pan:    {{mass_kg: {pm:.4f}}}
  head_tilt:   {{mass_kg: {lm:.4f}, com_from_tilt_axis_m: [{lc[0]:.4f}, {lc[1]:.4f}, {lc[2]:.4f}]}}
  pitch_inertia_about_axle_kg_m2: {pitch_I:.4e}
  equivalent_pendulum_length_m: {pitch_I / (mb * math.hypot(cb[0], cb[2])):.4f}
  max_static_lean_deg: {rep['max_static_lean_deg']:g}      # two TT motors at 6 V stall hold the body up to this lean
  measured: null

"""
    yp = os.path.join(pkg, "robot.yaml")
    if os.path.exists(yp):
        y = open(yp).read()
        y = re.sub(r"physical:.*?\n(?=\S)", phys, y, count=1, flags=re.S)
        y = re.sub(r"mass_properties:.*?\n(?=\S)", massp, y, count=1, flags=re.S)
        open(yp, "w").write(y)
    # ---------------------------------------------------------------- CAD files for the Studio Hardware page
    # cad/<id>.step + .FCStd (the whole robot), cad/parts/<part>.stl (print orientation) + .step (robot frame)
    import shutil
    cdir = os.path.join(pkg, "cad", "parts")
    os.makedirs(cdir, exist_ok=True)
    for old_ in os.listdir(cdir):
        os.remove(os.path.join(cdir, old_))
    shutil.copy(os.path.join(HERE, "flamy1_body_%s.step" % head), os.path.join(pkg, "cad", rid + ".step"))
    shutil.copy(os.path.join(HERE, "Flamy1_Body_%s.FCStd" % head), os.path.join(pkg, "cad", rid + ".FCStd"))
    lock_rep = json.load(open(os.path.join(HERE, "body_report_lock.json")))
    plist = [os.path.basename(q["file"])[:-4] for q in lock_rep.get("print", [])]
    if head != "lock":
        plist += [os.path.basename(q["file"])[:-4] for q in rep.get("print", [])]
    n_parts = 0
    for nm in plist:
        for src, ext in ((os.path.join(HERE, "print", nm + ".stl"), ".stl"), (os.path.join(HERE, "parts", nm + ".step"), ".step")):
            if os.path.exists(src):
                shutil.copy(src, os.path.join(cdir, nm + ext))
        n_parts += 1
    out = dict(robot=rid, cad_parts=n_parts, mass_kg=round(mt, 4), body_mass_kg=round(mb, 4), body_com_m=[round(float(v), 4) for v in cb],
               wheel_mass_kg=round(wm, 4), pitch_inertia=round(pitch_I, 5),
               mesh_kb={fn: os.path.getsize(os.path.join(pkg, "meshes", fn + ".stl")) // 1024 for fn in MESH.values()})
    return out


if __name__ == "__main__":
    for h in PKGS:
        if os.path.exists(os.path.join(CAD, "build", "body_%s.json" % h)):
            print(json.dumps(export(h)))
