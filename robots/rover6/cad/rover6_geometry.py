"""Rover 6 geometry: the single source of the parametric dimensions and the kinematic tree.

Pure Python (no FreeCAD), imported by build_rover6.py (under freecadcmd), export_models.py, render.py and the
sim, so the CAD, the URDF and the MJCF can never disagree about where a joint is.

Frame (REP-103): base_link origin on the centreline at the HIP axis (x = 0 at the hips, z = 0 at the hip
height), x forward (mast / camera side), y left, z up.  Millimetres here; exporters convert to metres.

Layout (per side), a rocker-bogie with motors in the joints.  bogie_front = True (default, Sojourner's way round):
  hip    servo-driven (STS3215 inside the body, output along y).  The ROCKER turns on it.  Axis -y: + = nose up
         (bogie pivot up, rear wheel down).
  rocker rear arm -> the REAR steering box over wheel 3; front arm -> the bogie pivot.
  bogie  passive, on the rocker's front end.  Axis -y: + = nose up (front wheel up).  Rear leg -> middle wheel 2
         (fixed, not steered); front arm -> the FRONT steering box over wheel 1.
  steer  servo-driven (STS3215, output down) on the front and rear corners.  Axis +z through the wheel centre
         (no scrub when steering in place): + = wheel points left.
  wheel  flat, thick drum (80 x 46 mm), axis +y, on the output shaft of a TT gear motor (yellow, dual shaft, 1:120)
         that stands upright on the inboard side of the wheel (robots/parts/tt_motor).  The corner motors hang from
         the steering bracket and steer with their wheel; the middle motors bolt to the bogie's rear leg.
  bogie_front = False (ROVER6_BOGIE=rear) builds Curiosity's way round (bogie behind) for comparison runs: it stalls
  its rear wheel on steps the bogie-first layout climbs (README design note 1).
Loads: the hip sits at the rocker's load-split point (single wheel 150 mm from it, bogie pivot 75 mm on the other
side), and the bogie pivot is midway between its two wheels, so all six wheels carry the same load on flat ground.

Hip control (sim + firmware): a VIRTUAL DIFFERENTIAL.  The two hip servos push only the common mode
(q_left + q_right) / 2 to a target b, the difference is left free, so the body rides at the average of the two
rockers exactly as with Curiosity's differential bar.  b comes from a body-pitch loop (keeps the deck and the
phone level on slopes, within the hip range) or from a move (nod, bow).  Moves can also hold the difference
(lean / sway) or lift one front wheel off the ground (wave).
"""
import math
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "parts", "sts3215"))
import sts3215 as _STS  # noqa: E402  (plain data without FreeCAD)

P = dict(
    # wheels: flat, thick drums
    wheel_d=80.0, wheel_w=46.0,
    wheel_x=150.0,                   # front / rear wheel centre x (middle wheel at x = 0, under the hip)
    wheel_y=177.0,                   # |y| of the wheel centres (track = 354 mm): the TT motor fits between the bogie plate and the wheel
    tt_gap=4.0,                      # TT housing face to the wheel's inboard edge (its strap clip stands 2.5 mm proud)
    horn_above=22.0,                 # steering horn face above the wheel top (the upright TT motor ends 14 mm above it)
    hip_h=125.0,                     # hip axis above flat ground (= base_link origin height)
    # rocker / bogie
    rocker_y=112.0,                  # |y| of the rocker plate mid-plane (10 mm plate: 107..117)
    bogie_y=126.0,                   # |y| of the bogie plate mid-plane (outboard of the rocker, 121..131)
    plate_t=10.0,
    bogie_front=os.environ.get("ROVER6_BOGIE", "front") != "rear",   # bogie leads (Sojourner): README design note 1
    bogie_x=75.0,                    # |x| of the bogie pivot (midway between the middle wheel and the bogie's corner wheel)
    bogie_z=-35.0,                   # bogie pivot z (base frame): 90 mm above the ground
    # body (base frame z = 0 at the hips)
    body_l=260.0, body_w=180.0, body_h=80.0,
    body_z0=-55.0,                   # body underside: 70 mm ground clearance
    wall=2.0, corner_r=14.0,
    # joint limits (deg)
    hip_range=35.0, bogie_range=35.0, steer_range=70.0,
    # mast + phone head (Curiosity-style remote sensing mast; phone LANDSCAPE, rear camera forward)
    mast_x=92.0, mast_h=150.0, phone_tilt=8.0,
    phone_h=146.7, phone_w=71.5, phone_t=7.65, phone_mass=174.0,
    # masses / materials
    pla_density=1.24e-3, tpu_density=1.21e-3, infill=0.20, shell=0.8,
    motor_mass=30.6, battery_mass=95.0, servo_mass=55.0,
    # TT gear motor 1:120 at 6 V: ~90 rpm no-load, ~0.19 N m stall (the 1:48 version, 200 rpm / 0.078 N m, stalls
    # on the 80 mm step: README design note 2)
    motor_ratio=120, motor_no_load_rpm=90.0, motor_stall_nm=0.19,
    motor_rotor_reflected=8.6e-4,    # kg m^2: 130-size rotor ~0.6 g cm^2 x (ratio 120)^2, seen at the wheel
    # Feetech STS3215, 7.4 V variant (robots/parts/sts3215): 19.5 kg cm stall = 1.91 N m, 0.192 s / 60 deg = 5.45 rad/s
    # no-load, 2.5 A stall, all at 7.4 V.  The 2S pack feeds the servos directly.
    servo_variant="7.4V",
    servo_stall_nm=_STS.VARIANTS["7.4V"]["stall_nm"], servo_speed_rad_s=_STS.VARIANTS["7.4V"]["no_load_rad_s"],
)

if os.environ.get("ROVER6_GEOM"):            # JSON overrides for design sweeps
    import json as _json
    P.update(_json.loads(os.environ["ROVER6_GEOM"]))

SERVO = _STS.VARIANTS[P["servo_variant"]]    # the exact servo variant: torque, speed, stall current (robots/parts/sts3215)

SIDES = (("left", 1), ("right", -1))
STEERED = {1: "front", 3: "rear"}           # wheel index -> steering corner


def wheel_r():
    return P["wheel_d"] / 2.0


def axle_z():
    """Wheel axle height in the base frame at zero pose."""
    return wheel_r() - P["hip_h"]


def tree():
    """Kinematic tree, ordered so every parent precedes its children.

    Returns a list of dicts: name (link), parent, joint, jtype, xyz (mm, in parent link frame),
    abs (mm, base frame at zero pose), axis, range (rad) or None, kind, side (+1/-1), actuated (bool)."""
    out = [dict(name="base_link", parent=None, joint=None, jtype=None, xyz=(0, 0, 0), abs=(0, 0, 0),
                axis=None, range=None, kind="base", side=0, actuated=False)]
    az = axle_z()
    f = 1 if P["bogie_front"] else -1                 # +1: bogie in front (Sojourner), -1: bogie behind (Curiosity)
    rc, bc = ("rear", "front") if f > 0 else ("front", "rear")     # rocker corner, bogie corner
    ridx, bidx = (3, 1) if f > 0 else (1, 3)
    for sname, s in SIDES:
        ry, by, wy = s * P["rocker_y"], s * P["bogie_y"], s * P["wheel_y"]
        rock = dict(name=f"{sname}_rocker_link", parent="base_link", joint=f"{sname}_rocker", jtype="revolute",
                    xyz=(0.0, ry, 0.0), abs=(0.0, ry, 0.0), axis=(0, -1, 0), range=math.radians(P["hip_range"]),
                    kind="rocker", side=s, actuated=True)
        out.append(rock)
        # the rocker's own corner: steering box at its free end, steer axis through the wheel centre
        cabs = (-f * P["wheel_x"], wy, az)
        out.append(dict(name=f"{sname}_{rc}_steer_link", parent=rock["name"], joint=f"{sname}_{rc}_steer",
                        jtype="revolute", xyz=(cabs[0], wy - ry, az), abs=cabs, axis=(0, 0, 1),
                        range=math.radians(P["steer_range"]), kind="steer", side=s, actuated=True))
        out.append(dict(name=f"{sname}_wheel_{ridx}", parent=f"{sname}_{rc}_steer_link", joint=f"{sname}_wheel_{ridx}_joint",
                        jtype="continuous", xyz=(0, 0, 0), abs=cabs, axis=(0, 1, 0), range=None, kind="wheel",
                        side=s, actuated=True))
        # bogie on the rocker's other end: fixed middle wheel + the bogie's steering corner
        babs = (f * abs(P["bogie_x"]), by, P["bogie_z"])
        bog = dict(name=f"{sname}_bogie_link", parent=rock["name"], joint=f"{sname}_bogie", jtype="revolute",
                   xyz=(babs[0], by - ry, babs[2]), abs=babs, axis=(0, -1, 0), range=math.radians(P["bogie_range"]),
                   kind="bogie", side=s, actuated=False)
        out.append(bog)
        mabs = (0.0, wy, az)
        out.append(dict(name=f"{sname}_wheel_2", parent=bog["name"], joint=f"{sname}_wheel_2_joint", jtype="continuous",
                        xyz=tuple(mabs[i] - babs[i] for i in range(3)), abs=mabs, axis=(0, 1, 0), range=None,
                        kind="wheel", side=s, actuated=True))
        sabs = (f * P["wheel_x"], wy, az)
        out.append(dict(name=f"{sname}_{bc}_steer_link", parent=bog["name"], joint=f"{sname}_{bc}_steer",
                        jtype="revolute", xyz=tuple(sabs[i] - babs[i] for i in range(3)), abs=sabs, axis=(0, 0, 1),
                        range=math.radians(P["steer_range"]), kind="steer", side=s, actuated=True))
        out.append(dict(name=f"{sname}_wheel_{bidx}", parent=f"{sname}_{bc}_steer_link", joint=f"{sname}_wheel_{bidx}_joint",
                        jtype="continuous", xyz=(0, 0, 0), abs=sabs, axis=(0, 1, 0), range=None, kind="wheel",
                        side=s, actuated=True))
    return out


def joint_order():
    """Manifest `joints:` order: 2 hips (rockers), 2 bogies, 4 steering joints (left first, front first)."""
    return ["left_rocker", "right_rocker", "left_bogie", "right_bogie",
            "left_front_steer", "left_rear_steer", "right_front_steer", "right_rear_steer"]


def wheel_positions():
    """{wheel link name: (x, y) mm in the base frame} for the steering / speed kinematics."""
    return {n["name"]: (n["abs"][0], n["abs"][1]) for n in tree() if n["kind"] == "wheel"}


def ackermann(v, w, pos=None, max_steer=None, current=None):
    """Body twist (v mm/s forward, w rad/s yaw, + = left) -> {wheel: (steer rad, wheel ground speed mm/s)}.

    Each wheel's ground velocity is (v - w y, w x).  Steered wheels point along it, or along its reverse with a
    negative speed (the same axle line); of the two, the one that fits the steering range and is closest to the
    wheel's `current` angle wins, so a corner never swings across when its velocity passes sideways.  Fixed wheels
    (x = 0, the middle pair) only see v - w y, which is exactly their rolling direction, so the rover turns in
    place about the middle axle without scrub.  Angles beyond max_steer are clamped (the wheel scrubs a little),
    and the speed is the component along the clamped heading."""
    pos = pos or wheel_positions()
    lim = math.radians(P["steer_range"]) if max_steer is None else max_steer
    current = current or {}
    out = {}
    for name, (x, y) in pos.items():
        vx, vy = v - w * y, w * x
        idx = int(name.rsplit("_", 1)[1])
        if idx not in STEERED:
            out[name] = (0.0, vx)
            continue
        if math.hypot(vx, vy) < 1e-9:
            out[name] = (None, 0.0)                       # no preference: keep the current angle
            continue
        d = math.atan2(vy, vx)
        cands = []
        for a in (d, d - math.pi, d + math.pi):
            if -math.pi / 2 - 1e-9 <= a <= math.pi / 2 + 1e-9:
                ac = max(-lim, min(lim, a))
                cands.append((abs(ac - a), abs(ac - current.get(name, 0.0)), ac))
        cands.sort()
        best = cands[0]
        if len(cands) > 1 and cands[1][0] - best[0] < math.radians(15):     # both fit about as well: stay near
            best = min(cands[:2], key=lambda c: c[1])
        ac = best[2]
        out[name] = (ac, vx * math.cos(ac) + vy * math.sin(ac))
    return out


if __name__ == "__main__":
    for n in tree():
        print(f"{n['name']:24s} {str(n['joint']):24s} abs=({n['abs'][0]:7.1f},{n['abs'][1]:7.1f},{n['abs'][2]:7.1f})")
    print("hip height above ground", P["hip_h"], " axle z", axle_z())
    print(joint_order())
    for k, v in ackermann(0.0, 1.0).items():
        print("spin", k, None if v[0] is None else round(math.degrees(v[0]), 1), round(v[1], 1))
