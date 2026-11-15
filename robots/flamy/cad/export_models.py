"""Generate the simulation models from the CAD mass properties.

    python3 robots/flamy/cad/export_models.py

Reads  cad/mass_properties.json  (written by build_flamy.py under freecadcmd) and writes:
  urdf/flamy_properties.xacro   inertial/frame numbers included by flamy.urdf.xacro
  mjcf/flamy.xml                MuJoCo robot (scene.xml / flat.xml include it): wheels + rear kickstand (parking leg)
                                (stand_joint, stand_servo position actuator, stand_pos sensor, foot/bumper contacts)
  robot.yaml                    rewrites the `physical:` and `mass_properties:` sections only
Then run xacro to refresh urdf/flamy.urdf (see urdf/README in flamy.urdf.xacro header).
"""
import json
import math
import os
import re

HERE = os.path.dirname(os.path.abspath(__file__))
# FLAMY_DRIVE=tt exports the TT DC model into its own robot package robots/flamy_dc/ (the CAD script stays here)
TT = os.environ.get("FLAMY_DRIVE", "stepper").strip().lower() == "tt"
ROBOT = os.path.join(os.path.dirname(os.path.dirname(HERE)), "flamy_dc") if TT else os.path.dirname(HERE)
RID = "flamy_dc" if TT else "flamy"
mp = json.load(open(os.path.join(ROBOT, "cad", "mass_properties.json")))
DRV = mp.get("drive") or {}
W_TAU = 0.8 * 0.0980665 if TT else 0.40                    # per-wheel torque limit: TT stall at 6 V / NEMA17 pull-out
W_FRIC = 0.004 if TT else 0.0                              # TT gearbox friction at the output shaft, N m
STACK_TOP = (P_ := mp["params"])["deck4_z"] / 1000.0 + P_["deck_t"] / 1000.0
P = mp["params"]
L = mp["links"]
F = mp["frames"]
b, w = L["base_link"], L["left_wheel"]
ROTOR = w.get("rotor_inertia_included_kg_m2", 0.0)
# the stepper rotor is a disc spinning with the wheel: axial J_r (already in iyy), transverse J_r/2
w = json.loads(json.dumps(w))
w["inertia_kg_m2"]["ixx"] += ROTOR / 2; w["inertia_kg_m2"]["izz"] += ROTOR / 2
wi_wheel_only = dict(w["inertia_kg_m2"]); wi_wheel_only["iyy"] -= ROTOR
wi_wheel_only["ixx"] -= ROTOR / 2; wi_wheel_only["izz"] -= ROTOR / 2
R = P["wheel_d"] / 2000.0
WY = P["track"] / 2000.0
WW = P["wheel_w"] / 1000.0
# Tyre-floor contact.  The tyre rolls on the flat of its tread, a line `TREAD` wide.  Turning on the spot makes that
# line scrub: with the load spread evenly along it the resisting moment is mu * N * TREAD / 4.  MuJoCo puts a
# cylinder on a plane on two points at its ends, which scrub with mu * N * (length / 2), so the collision cylinder
# is TREAD / 2 long (half-length TREAD / 4): same radius, same scrub moment as the real line.  condim 3: no extra
# torsional friction on top (a full-width cylinder with condim 4 took 4 to 5 times the real moment and the
# wheels could hardly turn the robot).
TREAD = (P["wheel_w"] - 2.0 * P.get("tire_fillet", 5.0)) / 1000.0

# ------------------------------------------------------------------ kickstand (see build_flamy.py)
S = mp["stand"]
st = L["stand"]
SJ = mp["joints"]["stand_joint"]
SP = SJ["xyz_m"]                                            # pivot in base_link
SMAX = SJ["limit_rad"][1]
SRV = S["servo"]
TAU = SRV["stall_torque_nm_6v"]                             # position-servo force limit (MG90S)
W0 = SRV["no_load_speed_rad_s_6v"]
S_DAMP = TAU / W0                                           # back-EMF: torque falls linearly to 0 at no-load speed
S_KP = 4.0                                                  # N m/rad: torque saturates ~3 deg from the set point (like the neck servos)
S_ARM = 0.0005                                              # reflected motor-rotor inertia through the gear train
S_FRIC = 0.004                                              # gear-train friction, N m
FOOT = [S["foot_stowed_m"][i] - SP[i] for i in range(3)]    # foot pad centre in the stand frame
FR = S["foot_radius_m"]
AYm = S["arm_y_m"]                                          # arm centre |y|
SBOX, BBOX = S["servo_box"], S["bracket_box"]
RG = S["rear_guard"]                                        # TPU bar behind the top deck (backward falls)
RG_FT = (f"{RG['centre_m'][0]:.6g} {-RG['width_m'] / 2 + RG['radius_m']:.6g} {RG['centre_m'][2]:.6g} "
         f"{RG['centre_m'][0]:.6g} {RG['width_m'] / 2 - RG['radius_m']:.6g} {RG['centre_m'][2]:.6g}")
PARK = S["parking"]
BUMP = S["bumper"]
CASE = S["case"]                                            # the detachable phone case (the head's only floor contact)


def f(x, n=6):
    return f"{x:.{n}g}"


def inertia_attrs(I):
    return " ".join(f'{k}="{f(I[k])}"' for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz"))


# ------------------------------------------------------------------ neck: two bodies (pan about z, tilt about -y)
NK = mp["neck"]; NL = NK["links"]
bo, npan, ntil = NL["base_only"], NL["neck_pan"], NL["neck_tilt"]      # base without the head, pan link, tilt link
PAN_XYZ, TILT_XYZ = NK["pan_joint"]["xyz_m"], NK["tilt_joint"]["xyz_m"]
TILT_REL = [TILT_XYZ[i] - PAN_XYZ[i] for i in range(3)]
PAN_LIM, TILT_LIM = NK["pan_joint"]["limit_rad"], NK["tilt_joint"]["limit_rad"]
N_TAU = NK["servo"]["stall_torque_nm_6v"]                   # MG90S at 6 V
N_W0 = NK["servo"]["no_load_speed_rad_s_6v"]
N_DAMP = N_TAU / N_W0                                       # torque falls to zero at the no-load speed
N_KP, N_ARM, N_FRIC = 4.0, 0.0005, 0.004                    # saturates ~3 deg from the set point; gear train
in_tilt = lambda pt: [pt[i] - TILT_XYZ[i] for i in range(3)]


def cap_in_tilt(g):
    c = in_tilt(g["centre_m"])
    return (f'{f(c[0])} {f(-g["width_m"] / 2)} {f(c[2])} {f(c[0])} {f(g["width_m"] / 2)} {f(c[2])}', f(g["radius_m"]))


# ------------------------------------------------------------------ URDF properties
phone = F["phone_link"]["xyz_m"]
rear = [F["phone_rear_camera"]["xyz_m"][i] - phone[i] for i in range(3)]
front = [F["phone_front_camera"]["xyz_m"][i] - phone[i] for i in range(3)]
props = f"""<?xml version="1.0"?>
<!-- GENERATED by robots/flamy/cad/export_models.py from cad/mass_properties.json. Do not edit. -->
<robot xmlns:xacro="http://www.ros.org/wiki/xacro">
  <xacro:property name="wheel_radius" value="{f(R)}"/>
  <xacro:property name="wheel_width" value="{f(WW)}"/>
  <xacro:property name="wheel_y" value="{f(WY)}"/>
  <!-- base_link = the body without the moving head; the head is neck_pan + neck_tilt -->
  <xacro:property name="base_mass" value="{f(bo['mass_kg'])}"/>
  <xacro:property name="base_com" value="{' '.join(f(c) for c in bo['com_m'])}"/>
  <xacro:macro name="base_inertia"><inertia {inertia_attrs(bo['inertia_kg_m2'])}/></xacro:macro>
  <xacro:property name="neck_pan_xyz" value="{' '.join(f(c) for c in PAN_XYZ)}"/>
  <xacro:property name="neck_tilt_xyz" value="{' '.join(f(c) for c in TILT_REL)}"/>
  <xacro:property name="neck_pan_min" value="{f(PAN_LIM[0])}"/>
  <xacro:property name="neck_pan_max" value="{f(PAN_LIM[1])}"/>
  <xacro:property name="neck_tilt_min" value="{f(TILT_LIM[0])}"/>
  <xacro:property name="neck_tilt_max" value="{f(TILT_LIM[1])}"/>
  <xacro:property name="neck_effort" value="{f(N_TAU)}"/>
  <xacro:property name="neck_velocity" value="{f(N_W0)}"/>
  <xacro:property name="neck_pan_mass" value="{f(npan['mass_kg'])}"/>
  <xacro:property name="neck_pan_com" value="{' '.join(f(c) for c in npan['com_m'])}"/>
  <xacro:macro name="neck_pan_inertia"><inertia {inertia_attrs(npan['inertia_kg_m2'])}/></xacro:macro>
  <xacro:property name="neck_tilt_mass" value="{f(ntil['mass_kg'])}"/>
  <xacro:property name="neck_tilt_com" value="{' '.join(f(c) for c in ntil['com_m'])}"/>
  <xacro:macro name="neck_tilt_inertia"><inertia {inertia_attrs(ntil['inertia_kg_m2'])}/></xacro:macro>
  <xacro:property name="wheel_mass" value="{f(w['mass_kg'])}"/>
  <xacro:property name="wheel_com_abs_y" value="{f(abs(w['com_m'][1]))}"/>
  <xacro:macro name="wheel_inertia"><inertia {inertia_attrs(w['inertia_kg_m2'])}/></xacro:macro>
  <xacro:property name="phone_xyz" value="{' '.join(f(c) for c in in_tilt(phone))}"/>  <!-- in the neck_tilt frame -->
  <xacro:property name="rear_cam_xyz" value="{' '.join(f(c) for c in rear)}"/>
  <xacro:property name="front_cam_xyz" value="{' '.join(f(c) for c in front)}"/>
  <!-- rear kickstand (parking leg on an MG90S): stand link frame = servo axis (pivot); 0 = stowed, + = leg swings back/down (axis -y), max = on the hard stop -->
  <xacro:property name="stand_xyz" value="{' '.join(f(c) for c in SP)}"/>
  <xacro:property name="stand_max" value="{f(SMAX)}"/>
  <xacro:property name="stand_effort" value="{f(TAU)}"/>
  <xacro:property name="stand_velocity" value="{f(W0)}"/>
  <xacro:property name="stand_damping" value="{f(S_DAMP)}"/>
  <xacro:property name="stand_friction" value="{f(S_FRIC)}"/>
  <xacro:property name="stand_mass" value="{f(st['mass_kg'])}"/>
  <xacro:property name="stand_com" value="{' '.join(f(c) for c in st['com_m'])}"/>
  <xacro:macro name="stand_inertia"><inertia {inertia_attrs(st['inertia_kg_m2'])}/></xacro:macro>
  <xacro:property name="stand_foot_xyz" value="{' '.join(f(c) for c in FOOT)}"/>
  <xacro:property name="stand_foot_r" value="{f(FR)}"/>
  <xacro:property name="stand_foot_len" value="{f(2 * AYm + 0.006)}"/>
  <xacro:property name="bumper_xyz" value="{' '.join(f(c) for c in BUMP['centre_m'])}"/>
  <xacro:property name="bumper_r" value="{f(BUMP['radius_m'])}"/>
  <xacro:property name="bumper_w" value="{f(BUMP['width_m'])}"/>
  <xacro:property name="case_xyz" value="{' '.join(f(c) for c in in_tilt(CASE['centre_m']))}"/>  <!-- in the neck_tilt frame -->
  <xacro:property name="case_size" value="{' '.join(f(2 * c) for c in CASE['half_m'])}"/>
</robot>
"""
os.makedirs(os.path.join(ROBOT, "urdf"), exist_ok=True)
open(os.path.join(ROBOT, "urdf", "flamy_properties.xacro"), "w").write(props)

# ------------------------------------------------------------------ MJCF
bi, wi = b["inertia_kg_m2"], w["inertia_kg_m2"]
full = lambda I: f"{f(I['ixx'])} {f(I['iyy'])} {f(I['izz'])} {f(I['ixy'])} {f(I['ixz'])} {f(I['iyz'])}"
pz = phone[2]; px = phone[0]
ph, pw_, pt = P["phone_h"] / 1000, P["phone_w"] / 1000, P["phone_t"] / 1000
if P.get("phone_orient") == "landscape":                   # col_phone (the box phone clearance is measured on) lies like the phone
    ph, pw_ = pw_, ph
rotor = w.get("rotor_inertia_included_kg_m2", 0.0)
mjcf = f"""<!-- GENERATED by robots/flamy/cad/export_models.py from cad/mass_properties.json. Do not edit by hand.
     Flamy: two-wheeled balancer, frame = axle centre, x forward (screen), y left, z up.
     {"Wheels are TT DC gear motors (1:48): modelled as velocity servos whose torque saturates at the 6 V stall" if TT else "Wheels are NEMA17 steppers: modelled as velocity servos (stiff kv => ~5 ms velocity time constant)"}
     {"torque (forcerange, 0.078 N m; the sim lowers it linearly to zero at the no-load speed). The reflected" if TT else "whose torque saturates at the stepper pull-out torque (forcerange, ~0.4 N m; sim/flamy_sim.py lowers it"}
     {"rotor inertia is the joint armature, gearbox friction is the joint frictionloss." if TT else "with speed along a torque-speed curve). Stepper rotor inertia is the joint armature."}
     Rear kickstand = a parking leg: stand_joint (0 = stowed up the back, + = leg swings back/down) driven by
     stand_servo, an MG90S position servo at 6 V: kp {S_KP:g} N m/rad, force limit = stall torque {TAU:.3f} N m, joint damping
     {S_DAMP:.4f} N m s/rad (= stall / no-load speed, so the leg tops out at {W0:.1f} rad/s), armature {S_ARM:g}, friction {S_FRIC:g} N m.
     The top of the joint range ({math.degrees(SMAX):.0f} deg) is the hard stop on the bracket: parked, the body leans back
     {S['park_lean_deg']:g} deg on the foot and the floor pushes the leg into that stop, not against the servo.
     <custom> stand_park_only = 1 tells sim/flamy_sim.py that this leg only parks the robot (skill runtime kind
     TAIL): no stand push, no catch.
     Contacts: TPU foot pad (stand_foot), TPU front bumper nose (col_bumper), the phone case (col_case; its lip
     keeps the glass off the floor), servo (col_servo) and its bracket (col_stand_bracket), the TPU rear guard bar
     behind the top deck (col_rear_guard: a backward fall lies on it and the stowed foot pad). col_phone is the
     bare phone, measurement only. -->
<mujoco model="flamy">
  <compiler angle="radian" meshdir="../meshes" autolimits="true"/>
  <option timestep="0.001" integrator="implicitfast"/>
  <default>
    <default class="flamy_visual"><geom contype="0" conaffinity="0" group="1" density="0"/></default>
    <default class="flamy_col"><geom group="3" density="0" rgba="0.8 0.5 0.3 0.3" friction="0.8 0.02 0.001"/></default>
  </default>
  <asset>
    <mesh name="flamy_base" file="base_link.stl"/>
    <mesh name="flamy_wheel" file="wheel.stl"/>
    <mesh name="flamy_stand" file="stand.stl"/>
    <mesh name="flamy_neck_pan" file="neck_pan.stl"/>
    <mesh name="flamy_neck_tilt" file="neck_tilt.stl"/>
    <material name="flamy_body" rgba="0.73 0.70 0.66 1"/>
    <material name="flamy_ember" rgba="1.0 0.357 0.122 1"/>
    <material name="flamy_tire" rgba="0.17 0.165 0.16 1"/>
  </asset>
  <custom>
    <numeric name="stand_park_only" data="1"/>
  </custom>
  <worldbody>
    <body name="base_link" pos="0 0 {f(R)}">
      <freejoint name="root"/>
      <inertial pos="{' '.join(f(c) for c in bo['com_m'])}" mass="{f(bo['mass_kg'])}" fullinertia="{full(bo['inertia_kg_m2'])}"/>
      <geom name="base_visual" class="flamy_visual" type="mesh" mesh="flamy_base" material="flamy_body"/>
      <geom name="col_chassis" class="flamy_col" type="box" pos="0 0 {f((0.036 + P['deck1_z'] / 1000) / 2)}" size="{f(P.get('chassis_x', P['body_x']) / 1000)} {f(P['plate_y'] / 1000)} {f((0.036 - P['deck1_z'] / 1000) / 2)}"/>
      <geom name="col_servo" class="flamy_col" type="box" pos="{' '.join(f(c) for c in SBOX['centre_m'])}" size="{' '.join(f(c) for c in SBOX['half_m'])}"/>
      <geom name="col_rear_guard" class="flamy_col" type="capsule" fromto="{RG_FT}" size="{f(RG['radius_m'])}" friction="0.6 0.005 0.0001"/>
      <geom name="col_stand_bracket" class="flamy_col" type="box" pos="{' '.join(f(c) for c in BBOX['centre_m'])}" size="{' '.join(f(c) for c in BBOX['half_m'])}"/>
      <geom name="col_bumper" class="flamy_col" type="capsule" fromto="{f(BUMP['centre_m'][0])} {f(-BUMP['width_m'] / 2 + BUMP['radius_m'])} {f(BUMP['centre_m'][2])} {f(BUMP['centre_m'][0])} {f(BUMP['width_m'] / 2 - BUMP['radius_m'])} {f(BUMP['centre_m'][2])}" size="{f(BUMP['radius_m'])}" friction="0.6 0.005 0.0001"/>
      <site name="bumper" type="capsule" fromto="{f(BUMP['centre_m'][0])} {f(-BUMP['width_m'] / 2 + BUMP['radius_m'])} {f(BUMP['centre_m'][2])} {f(BUMP['centre_m'][0])} {f(BUMP['width_m'] / 2 - BUMP['radius_m'])} {f(BUMP['centre_m'][2])}" size="{f(BUMP['radius_m'] + 0.002)}" rgba="0 0 0 0" group="4"/>
      <geom name="col_stack" class="flamy_col" type="box" pos="0 0 {f((0.04 + STACK_TOP) / 2)}" size="0.038 0.059 {f((STACK_TOP - 0.04) / 2)}"/>
      <site name="imu" pos="0 0 0" size="0.006" rgba="0.1 0.6 1 1"/>
      <site name="com" pos="{' '.join(f(c) for c in b['com_m'])}" size="0.004" rgba="1 0 0 1"/>
      <camera name="chase" pos="-0.9 -0.5 0.45" xyaxes="0.5 -0.866 0 0.2 0.12 0.97" mode="trackcom"/>
"""
for side, s in (("left", 1), ("right", -1)):
    mjcf += f"""      <body name="{side}_wheel" pos="0 {f(s * WY)} 0">
        <joint name="{side}_wheel_joint" type="hinge" axis="0 1 0" damping="0.0005" armature="{f(ROTOR)}" frictionloss="{f(W_FRIC)}"/>
        <inertial pos="0 {f(s * abs(w['com_m'][1]))} 0" mass="{f(w['mass_kg'])}" diaginertia="{f(wi_wheel_only['ixx'])} {f(wi_wheel_only['iyy'])} {f(wi_wheel_only['izz'])}"/>
        <geom name="{side}_wheel_visual" class="flamy_visual" type="mesh" mesh="flamy_wheel" material="flamy_ember" {'euler="0 0 3.14159265"' if s < 0 else ''}/>
        <geom name="{side}_tire" type="cylinder" size="{f(R)} {f(TREAD / 4)}" zaxis="0 1 0" group="3" density="0"
              friction="1.0 0.01 0.0005" condim="3" rgba="0.2 0.2 0.2 0.4"/>
      </body>
"""
sp_rel = lambda a, b: f"{f(a[0])} {f(a[1])} {f(a[2])} {f(b[0])} {f(b[1])} {f(b[2])}"
mjcf += f"""      <body name="stand" pos="{' '.join(f(c) for c in SP)}">
        <joint name="stand_joint" type="hinge" axis="0 -1 0" range="0 {f(SMAX)}" damping="{f(S_DAMP)}" armature="{f(S_ARM)}" frictionloss="{f(S_FRIC)}"/>
        <inertial pos="{' '.join(f(c) for c in st['com_m'])}" mass="{f(st['mass_kg'])}" fullinertia="{full(st['inertia_kg_m2'])}"/>
        <geom name="stand_visual" class="flamy_visual" type="mesh" mesh="flamy_stand" material="flamy_ember"/>
        <geom name="stand_foot" type="capsule" fromto="{sp_rel([FOOT[0], -AYm, FOOT[2]], [FOOT[0], AYm, FOOT[2]])}" size="{f(FR)}"
              group="3" density="0" friction="1.0 0.005 0.0001" rgba="0.1 0.1 0.1 0.5"/>
        <geom name="stand_arm_l" class="flamy_col" type="capsule" fromto="{sp_rel([0, AYm, 0], [FOOT[0], AYm, FOOT[2]])}" size="0.004"/>
        <geom name="stand_arm_r" class="flamy_col" type="capsule" fromto="{sp_rel([0, -AYm, 0], [FOOT[0], -AYm, FOOT[2]])}" size="0.004"/>
        <site name="stand_foot" type="capsule" fromto="{sp_rel([FOOT[0], -AYm, FOOT[2]], [FOOT[0], AYm, FOOT[2]])}" size="{f(FR + 0.002)}" rgba="0 0 0 0" group="4"/>
      </body>
      <!-- the head: turntable + mast + fork pan about z; tilt block + bayonet puck + phone case + phone nod about -y (+ = look up).
           Two MG90S position servos (stall {N_TAU:.3f} N m at 6 V, {N_W0:.1f} rad/s no-load). Declared after the wheels and
           the stand so their joint indices do not move. -->
      <body name="neck_pan" pos="{' '.join(f(c) for c in PAN_XYZ)}">
        <joint name="neck_pan_joint" type="hinge" axis="0 0 1" range="{f(PAN_LIM[0])} {f(PAN_LIM[1])}" damping="{f(N_DAMP)}" armature="{f(N_ARM)}" frictionloss="{f(N_FRIC)}"/>
        <inertial pos="{' '.join(f(c) for c in npan['com_m'])}" mass="{f(npan['mass_kg'])}" fullinertia="{full(npan['inertia_kg_m2'])}"/>
        <geom name="neck_pan_visual" class="flamy_visual" type="mesh" mesh="flamy_neck_pan" material="flamy_body"/>
        <body name="neck_tilt" pos="{' '.join(f(c) for c in TILT_REL)}">
          <joint name="neck_tilt_joint" type="hinge" axis="0 -1 0" range="{f(TILT_LIM[0])} {f(TILT_LIM[1])}" damping="{f(N_DAMP)}" armature="{f(N_ARM)}" frictionloss="{f(N_FRIC)}"/>
          <inertial pos="{' '.join(f(c) for c in ntil['com_m'])}" mass="{f(ntil['mass_kg'])}" fullinertia="{full(ntil['inertia_kg_m2'])}"/>
          <geom name="neck_tilt_visual" class="flamy_visual" type="mesh" mesh="flamy_neck_tilt" material="flamy_ember"/>
          <geom name="col_case" class="flamy_col" type="box" pos="{' '.join(f(c) for c in in_tilt(CASE['centre_m']))}" size="{' '.join(f(c) for c in CASE['half_m'])}" friction="0.6 0.005 0.0001"/>
          <geom name="col_phone" type="box" pos="{' '.join(f(c) for c in in_tilt(phone))}" size="{f(pt / 2)} {f(pw_ / 2)} {f(ph / 2)}" contype="0" conaffinity="0" group="4" density="0" rgba="0 0 0 0"/>
          <site name="phone" pos="{' '.join(f(c) for c in in_tilt(phone))}" size="0.004" rgba="1 1 0 1"/>
          <camera name="phone_rear" pos="{' '.join(f(c) for c in in_tilt(F['phone_rear_camera']['xyz_m']))}" xyaxes="0 -1 0 0 0 1" fovy="60"/>
          <camera name="phone_front" pos="{' '.join(f(c) for c in in_tilt(F['phone_front_camera']['xyz_m']))}" xyaxes="0 1 0 0 0 1" fovy="70"/>
        </body>
      </body>
    </body>
  </worldbody>
  <contact>
    <exclude body1="base_link" body2="left_wheel"/>
    <exclude body1="base_link" body2="right_wheel"/>
  </contact>
  <actuator>
    <velocity name="left_motor" joint="left_wheel_joint" kv="0.25" forcerange="-{f(W_TAU)} {f(W_TAU)}"/>
    <velocity name="right_motor" joint="right_wheel_joint" kv="0.25" forcerange="-{f(W_TAU)} {f(W_TAU)}"/>
    <position name="stand_servo" joint="stand_joint" kp="{S_KP:g}" ctrlrange="0 {f(SMAX)}" forcerange="-{f(TAU)} {f(TAU)}"/>
    <position name="neck_pan_servo" joint="neck_pan_joint" kp="{N_KP:g}" ctrlrange="{f(PAN_LIM[0])} {f(PAN_LIM[1])}" forcerange="-{f(N_TAU)} {f(N_TAU)}"/>
    <position name="neck_tilt_servo" joint="neck_tilt_joint" kp="{N_KP:g}" ctrlrange="{f(TILT_LIM[0])} {f(TILT_LIM[1])}" forcerange="-{f(N_TAU)} {f(N_TAU)}"/>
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
    <touch name="bumper_touch" site="bumper"/>
  </sensor>
</mujoco>
"""
os.makedirs(os.path.join(ROBOT, "mjcf"), exist_ok=True)
open(os.path.join(ROBOT, "mjcf", "flamy.xml"), "w").write(mjcf)

# ------------------------------------------------------------------ robot.yaml sections
tot = mp["total"]
ypath = os.path.join(ROBOT, "robot.yaml")
y = open(ypath).read()
phys = f"""physical:                       # mm / g, from CAD (robots/flamy/cad/build_flamy.py)
  wheel_diameter: {P['wheel_d']:g}
  wheel_width: {P['wheel_w']:g}
  track: {P['track']:g}                    # wheel centre to centre
  body_width: {2 * P['plate_y']:g}               # outside of the motor side plates
  body_depth: {2 * P['body_x']:g}
  height_to_phone_top: {phone[2] * 1000 + P['phone_h'] / 2 + P['wheel_d'] / 2:.0f}       # floor -> phone top
  phone_mount_height: {phone[2] * 1000:.0f}       # axle -> phone centre, neck at its neutral pose
  phone_slide_x: {phone[0] * 1000:.1f}              # phone centre ahead of the axle; neck base slots trim +-{P['rail_travel']:g}
  neck_pan_deg: [-{P['pan_limit_deg']:g}, {P['pan_limit_deg']:g}]          # MG90S in the neck base, + = look left
  neck_tilt_deg: [-{P['tilt_down_deg']:g}, {P['tilt_up_deg']:g}]         # MG90S on the fork, + = look up
  phone_case_outer: [{NK['case']['outer_mm'][0]:g}, {NK['case']['outer_mm'][1]:g}, {NK['case']['outer_mm'][2]:g}]   # phone holder: rover-style cradle + snap-in top cap (depth, width, height mm); bayonet: portrait / landscape
  axle_height: {P['wheel_d'] / 2:g}                # = wheel radius
  ground_clearance: {P['wheel_d'] / 2 + P['deck1_z']:g}
  stand_pivot: [{SP[0] * 1000:g}, {SP[2] * 1000:g}]         # x, z from the axle: servo axis of the rear kickstand
  stand_leg_length: {S['leg_length_m'] * 1000:.0f}          # pivot -> foot pad centre
  stand_max_deg: {math.degrees(SMAX):g}             # joint range 0 (stowed) .. max (on the hard stop = parked)
  stand_park_deg: {S['park_lean_deg']:g}              # body lean back when parked on the leg (the only rest pose)
  bumper_forward_rest_deg: {BUMP['forward_rest_deg']:.1f}  # forward lean at which the bumper nose + tires rest
"""
mass = f"""mass_properties:                # SI, generated from CAD by robots/flamy/cad/export_models.py
  source: robots/{RID}/cad/mass_properties.json
  total_mass_kg: {tot['mass_kg']:.4f}
  com_from_axle_m: [{', '.join(f'{c:.4f}' for c in tot['com_m_from_axle'])}]
  base_link:   {{mass_kg: {b['mass_kg']:.4f}, com_m: [{', '.join(f'{c:.4f}' for c in b['com_m'])}], ixx: {bi['ixx']:.4e}, iyy: {bi['iyy']:.4e}, izz: {bi['izz']:.4e}}}
  wheel:       {{mass_kg: {w['mass_kg']:.4f}, iyy_with_rotor: {wi['iyy']:.4e}, ixx: {wi['ixx']:.4e}}}
  stand:       {{mass_kg: {st['mass_kg']:.4f}, com_m: [{', '.join(f'{c:.4f}' for c in st['com_m'])}], iyy: {st['inertia_kg_m2']['iyy']:.4e}, pivot_m: [{', '.join(f'{c:.4f}' for c in SP)}]}}
  stand_park:  {{lean_deg: {PARK['park']['lean_deg']:.2f}, foot_behind_axle_mm: {-PARK['park']['foot_x_mm']:.0f}, foot_force_n: {PARK['park']['foot_force_n']:.1f}, servo_holding_torque_nm: {PARK['servo_holding_torque_nm']:.3f}, stop_torque_nm: {PARK['stop_torque_nm']:.3f}, tip_forward_margin_deg: {PARK['tip_forward_margin_deg']:.1f}, tip_back_margin_deg: {PARK['tip_back_margin_deg']:.1f}}}   # static, from the CAD (cad/mass_properties.json stand.parking)
  pitch_inertia_about_axle_kg_m2: {tot['base_pitch_inertia_about_axle_kg_m2']:.4e}
  equivalent_pendulum_length_m: {tot['pendulum_length_m']:.4f}
  measured: null                # fill in from the knife-edge test (docs/ASSEMBLY.md)
"""
y = re.sub(r"(?ms)^physical:.*?(?=^\S)", phys + "\n", y, count=1)
if re.search(r"(?m)^mass_properties:", y):
    y = re.sub(r"(?ms)^mass_properties:.*?(?=^\S)", mass + "\n", y, count=1)
else:
    y = y.replace(phys + "\n", phys + "\n" + mass + "\n", 1)
open(ypath, "w").write(y)
print("wrote flamy_properties.xacro, flamy.xml, robot.yaml; base %.1f g, CoM z %.1f mm, L_eq %.1f mm"
      % (b["mass_kg"] * 1000, b["com_m"][2] * 1000, tot["pendulum_length_m"] * 1000))
