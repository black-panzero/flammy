"""Flamy - parametric FreeCAD model (physics-first), two drive variants, 2-DOF phone head.

Run headless (no window):
    freecadcmd robots/flamy/cad/build_flamy.py                       # stepper (NEMA17) model
    FLAMY_DRIVE=tt freecadcmd robots/flamy/cad/build_flamy.py        # TT DC gear-motor model

Environment (all optional):
    FLAMY_DRIVE   = stepper | tt
    FLAMY_PHONE   = "height,width,thickness,mass"  mm / g   (default iPhone 13: 146.7,71.5,7.65,174)
    FLAMY_COVER   = "height,width,thickness,mass"  the cover's OUTSIDE size with the phone in it (default a slim
                    cover, 150.6,75.4,10.7,33) | none.  The holder's chamber is built around the cover.
    FLAMY_ORIENT  = landscape (default) | portrait (case turned 90 deg on its bayonet mount)
    FLAMY_PAN, FLAMY_TILT = neck pose in degrees   (+pan = look left, +tilt = look up)
    FLAMY_NECK_X  = fore-aft position of the neck on the top deck, mm (slots, +-6)
    FLAMY_LABEL   = name of a preview build
Any non-default phone / orientation / pose makes a PREVIEW build: it only writes
build/preview/Flamy<tag>_<label>.FCStd and build/parts<tag>_<label>/ (for render.py) and leaves the
canonical files alone.

Frame: origin at the axle centre, x forward (screen side), y left, z up, millimetres.
Canonical outputs.  Each model is its own robot package: the stepper model is robots/flamy/ ("Flamy 2"),
the TT model is robots/flamy_dc/ ("Flamy 1").  <pkg> below is that package:
  <pkg>/cad/Flamy.FCStd | Flamy_TT.FCStd, flamy.step | flamy_tt.step, mass_properties.json
  <pkg>/meshes/base_link.stl, wheel.stl, stand.stl   (STL in METRES, link frames)
  build/parts<tag>/*.stl + build/parts<tag>.json     (here, scratch: per-part tessellation for render.py, mm)
Then  [FLAMY_DRIVE=tt] python3 robots/flamy/cad/export_models.py  writes the package's URDF properties, MJCF
and the physical / mass_properties sections of its robot.yaml.

Head: the rover's phone cradle (bottom cup + side rails with lips over the screen edge, back plate) grown into a
frame: the phone slides in from the open top, and a top cap plugs in and snaps shut with two side-release buckle
latches (press both side pads to release; a pull on the cap, e.g. the phone's weight upside down, cannot open
them).  A round bayonet socket in the back plate twists onto a puck on the tilt block (4 locked positions:
portrait / landscape), so the holder lifts off with the phone in it.  The tilt block sits between the arms of a fork, on a mast that stands on a
pan turntable.  Two
MG90S micro servos: pan in the neck base (hangs through the top deck), tilt on the fork.  The tilt axis
passes ~26 mm behind the phone's centre of mass, so gravity loads the tilt servo at ~1/3 of its stall
torque whatever the tilt angle or the orientation.

Kickstand: a third MG90S on a bracket behind the chassis swings a short parking leg between stowed (up the back)
and down on the bracket's hard stop.  Parked, the body leans back on the leg and the floor pushes the leg into
that stop, so the servo holds next to nothing; it cannot lift the body or catch a fall (see the REAR KICKSTAND
section; checks: cad/check_stand.py for collisions, cad/stand_parking_study.py for what it can do in MuJoCo).
A TPU-sleeved rear guard bar behind the top deck is what a backward fall lands on.

Masses: purchased parts use their datasheet masses, printed parts use volume x density x (shell +
infill) fraction.  Inertias come from the solids (OCC MatrixOfInertia about each solid's CoM, scaled to
the part mass) and are combined per link with the parallel-axis theorem.  The head is part of base_link
at its neutral pose; mass_properties.json["neck"] has the joint frames and the moving masses.
"""
import json
import math
import os
import sys

import FreeCAD as App
import Part
import Mesh
import MeshPart

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
if not os.path.exists(os.path.join(HERE, "build_flamy.py")):
    HERE = os.path.join(os.getcwd(), "robots", "flamy", "cad")
ROBOT = os.path.dirname(HERE)

# --------------------------------------------------------------------------- configuration
DRIVE = os.environ.get("FLAMY_DRIVE", "stepper").strip().lower()
if DRIVE not in ("stepper", "tt"):
    raise SystemExit("FLAMY_DRIVE must be 'stepper' or 'tt'")
TT = DRIVE == "tt"
TAG = "_tt" if TT else ""
PHONE_DEFAULT = (146.7, 71.5, 7.65, 174.0)                  # iPhone 13: height, width, thickness (mm), mass (g)
PHONE = tuple(float(v) for v in os.environ["FLAMY_PHONE"].split(",")) if os.environ.get("FLAMY_PHONE") else PHONE_DEFAULT
# The phone goes into the holder WITH its cover on (the cover is the shock absorber): the chamber is sized to the
# cover's outside.  Default = a slim TPU / hybrid cover (Spigen Ultra Hybrid for iPhone 13: 150.6 x 75.4 x 10.7 mm,
# ~33 g).  FLAMY_COVER = "height,width,thickness,mass" for another cover (a rugged two-layer one such as the OtterBox
# Commuter is 153.2 x 79.2 x 13.8 mm, 45 g), or "none" for the bare phone.
COVER_DEFAULT = (150.6, 75.4, 10.7, 33.0)
_cov = os.environ.get("FLAMY_COVER", "").strip().lower()
COVER = None if _cov == "none" else (tuple(float(v) for v in _cov.split(",")) if _cov else COVER_DEFAULT)
if COVER and (COVER[0] < PHONE[0] + 1.0 or COVER[1] < PHONE[1] + 1.0 or COVER[2] < PHONE[2] + 1.0):
    raise SystemExit("FLAMY_COVER %s is not bigger than the phone %s: give the cover's OUTSIDE height,width,thickness" % (COVER, PHONE[:3]))
ORIENT_DEFAULT = "landscape"                                # landscape face: wide eyes for the expressions
ORIENT = os.environ.get("FLAMY_ORIENT", ORIENT_DEFAULT).strip().lower()
if ORIENT not in ("portrait", "landscape"):
    raise SystemExit("FLAMY_ORIENT must be 'portrait' or 'landscape'")
LANDSCAPE = ORIENT == "landscape"
PAN = float(os.environ.get("FLAMY_PAN", 0.0))
TILT = float(os.environ.get("FLAMY_TILT", 0.0))
NECK_X_DEFAULT = dict(stepper=-7.0, tt=-10.0)[DRIVE]         # puts the CoM over the axle (see the printout)
NECK_X = float(os.environ.get("FLAMY_NECK_X", NECK_X_DEFAULT))
PREVIEW = PHONE != PHONE_DEFAULT or COVER != COVER_DEFAULT or ORIENT != ORIENT_DEFAULT or PAN != 0.0 or TILT != 0.0 or NECK_X != NECK_X_DEFAULT
LABEL = os.environ.get("FLAMY_LABEL") or ("%s_pan%+.0f_tilt%+.0f" % (ORIENT, PAN, TILT))

# --------------------------------------------------------------------------- parameters
P = dict(
    drive=DRIVE,
    wheel_d=90.0, wheel_w=22.0, track=176.0,
    tire_t=7.0,                          # TPU tire radial thickness
    tire_fillet=5.0,                     # tyre shoulder radius; the flat tread between the shoulders is what rolls on the floor
    plate_y=63.0, plate_t=4.0,           # side (motor) plate outer face |y|, thickness
    body_x=38.0,                         # half depth of decks (76 mm deep)
    chassis_x=38.0,                      # half depth of the U-chassis (bottom deck + side plates)
    deck_t=3.0,
    deck1_z=-24.0,                       # bottom deck underside
    deck2_z=44.0,                        # electronics deck underside
    deck3_z=104.0,                       # battery deck underside (stepper model only)
    deck4_z=142.0,                       # top deck underside (neck base); 35 mm standoffs above the battery deck
    standoff_x=30.0, standoff_y=47.0,
    motor=42.3, motor_len=40.0, motor_mass=280.0,
    phone_h=PHONE[0], phone_w=PHONE[1], phone_t=PHONE[2], phone_mass=PHONE[3],
    phone_orient=ORIENT,
    cover_h=COVER[0] if COVER else None, cover_w=COVER[1] if COVER else None, cover_t=COVER[2] if COVER else None,
    cover_mass=COVER[3] if COVER else 0.0,
    cover_back_share=0.6,                # share of the cover's extra thickness that is behind the phone (rest = front rim)
    chamber_clear=0.3, chamber_clear_front=0.35,             # chamber bigger than the cover: per side / in depth (snug: the cover takes the knocks)
    pla_density=1.24e-3, tpu_density=1.21e-3,                # g/mm^3
    infill=0.20, shell=0.8,                                  # mm walls/top/bottom
    rotor_inertia=68e-7,                                     # kg m^2, NEMA17 40 mm rotor
    petg_density=1.27e-3,                                    # g/mm^3 (stand leg, brackets, head)
    bat_x=-9.0,                                              # battery pack fore-aft (trims the CoM over the axle with the neck at neck_x)
    # --- rear kickstand: a short PARKING leg on an MG90S micro servo (output axis along y), on a bracket that
    #     reaches out behind the chassis.  The servo only swings the leg between stowed (up against the back) and
    #     down against a hard stop on the bracket; parked, the body leans back stand_park_deg onto the foot and the
    #     floor force passes stand_over_deg ahead of the servo axis, so it pushes the leg INTO the stop and the
    #     servo carries next to nothing.  An MG90S (0.216 N m stall) cannot lift the body, so there is no stand
    #     push and no catch: the wheels put the body on the leg and take it off again.
    stand_px=-52.0, stand_pz=20.0,                           # pivot (servo shaft) in the body frame
    stand_park_deg=13.0,                                     # body lean back when parked on the leg (wheels + foot on the floor)
    stand_over_deg=6.0,                                      # parked: the leg stands this far past vertical (foot ahead of the axis)
    stand_stow_deg=172.0,                                    # stowed leg direction, measured from straight down (body -z) towards the back
    stand_foot_r=6.0,                                        # TPU foot pad radius (cylinder along y)
    stand_arm_w=9.0, stand_arm_t=6.5, stand_arm_y=17.9,      # arm width (in xz) / thickness (y) / inner face |y|
    stand_servo_mass=13.4,                                   # MG90S, the same servo as the neck
    rear_guard_x=-75.0, rear_guard_z=170.0,                  # rear guard bar behind and above the top deck: a backward fall lands on it (MuJoCo: cad/stand_parking_study.py)
    # --- front bumper: TPU nose bar (cylinder along y) on two PETG struts.  A forward fall rests on it + the tires
    #     at ~45 deg; it must sit high and far enough forward that the CoM stays behind the nose contact.
    bumper_x=110.0, bumper_z=60.0, bumper_r=6.0, bumper_w=104.0,   # re-tuned in MuJoCo for the heavier, more forward head
    # --- head: rover-style phone holder (bottom cup + side rails with lips, open at the top) whose open top is closed
    #     by a snap-in top cap with two buckle latches (press both side pads to release); bayonet mount, tilt + pan
    holder_rail=4.6,                                         # side rail beyond the phone edge (latch channel + outer wall)
    holder_back=4.0,                                         # back plate (bayonet socket)
    holder_lip=2.6, holder_lip_in=3.2,                       # front lips: 2.6 mm proud of the glass, cover 3.2 mm of its edge
    holder_end=2.4,                                          # bottom / top wall
    holder_back_top=38.0,                                    # back plate stops here (above: open for the cameras)
    cap_h=12.0,                                              # top cap covers the phone's top 12 mm
    latch_len=68.0, latch_t=1.6, latch_gap=1.6,              # buckle prongs: length below the cap, thickness, flex room
    latch_win=10.0, latch_win_z=-66.0,                       # press-pad window in each rail, below the side buttons (height, from the cap seam)
    case_z=10.0,                                             # bayonet (roll) axis above the tilt axis: the holder bottom clears the stowed stand foot
    case_back_x=17.0,                                        # tilt axis -> holder back face (clears the mast at full tilt-down); short: the phone + cover are heavier and thicker than the bare phone
    mount_r=17.6, mount_core_r=11.8, mount_neck_r=10.0,      # bayonet puck: lug radius, core, neck through the socket lip
    socket_r=18.2, socket_lip_r=12.2, socket_depth=2.5, socket_lip_t=1.0,
    roll_face_r=13.0,                                        # tilt axis -> roll detent face (everything on the fork stays inside this radius)
    mast_h=95.0,                                             # turntable top -> tilt axis: the holder (phone + cover) clears the stowed stand foot at pan +-90, tilt -30
    mast_front=-22.0, mast_depth=8.0,                        # mast front face (behind the tilt axis) and its depth
    neck_x=NECK_X, neck_x0=-1.0, rail_travel=6.0,            # neck position on the top deck; slots allow neck_x0 +- rail_travel
    pan_limit_deg=90.0, tilt_up_deg=60.0, tilt_down_deg=30.0,
    neck_servo_mass=13.4,                                    # MG90S
    neck_pan_deg=PAN, neck_tilt_deg=TILT,
)
if TT:
    # TT gear motor (1:48, 3-6 V): dimensions from the SunFounder / Adafruit drawing (see docs/HEAD_AND_DRIVES.md)
    P.update(
        wheel_d=66.0, wheel_w=26.5, tire_t=6.0,              # standard 65 mm TT wheel (65-67.5 x 26-27 mm)
        tt_hub_proud=3.5,                                    # wheel hub boss stands this far proud of the tyre side wall
        plate_t=2.0,                                         # thin PETG plate: the wheel hub reaches through it to the gearbox
        tt_gb_w=22.3, tt_gb_t=18.7, tt_gb_below=11.0, tt_len=64.4,   # gearbox width / thickness, shaft above the gearbox end, overall length
        tt_hole_dz=20.1, tt_hole_dx=8.75, tt_hole_d=3.2,     # 2 x M3 through holes: 31.1 - 11.0 above the shaft, 17.5 apart
        tt_nub_dz=11.0, tt_nub_d=4.4,                        # locating nub between the shaft and the holes
        tt_shaft_d=5.5, tt_shaft_flat=3.7, tt_shaft_len=9.1, # double-flat output shaft
        tt_tab=5.0,                                          # screw tab below the gearbox end
        motor_mass=30.6,
        rotor_inertia=1.6e-4,                                # kg m^2 ESTIMATE: 130-size rotor (~0.7 g cm^2) x 48^2
        # Small wheels: at a lean the chassis corners and the stand servo come down to the floor much sooner than on
        # the 90 mm wheels.  The chassis is therefore 58 mm deep with its deck on the gearbox underside (the motor's
        # screw tab hangs through a slot), and the stand servo hangs under the electronics deck: nothing but tyres,
        # stand foot and bumper touches the floor up to 50 deg of lean either way.
        chassis_x=29.0, standoff_x=25.0,
        deck1_z=-14.0, deck2_z=59.0, deck3_z=None, deck4_z=92.0,   # 70 mm and 30 mm standoffs; battery on the bottom deck
        stand_pz=30.0, stand_park_deg=9.0,                   # TT motors: the wheels stand the body up from 11 deg in the sim, not from 14
        stand_stow_deg=169.0,                                # keeps the servo travel at 166 deg
        rear_guard_x=-75.0, rear_guard_z=145.0,              # as high as the holder's sweep at pan +-90, tilt -30 allows (its lowest point passes at ~159)
        bat_x=-4.0,                                          # the light MG90S stand moved the CoM forward: the battery takes some of it back (as far as the rear lip lets it)
        neck_x0=-5.0,
    )
    P["track"] = 2.0 * (P["plate_y"] + 1.5 + P["wheel_w"] / 2.0)   # tyre side wall 1.5 mm off the plate
# kickstand: leg length, stop angle and the stowed foot follow from the park pose (see the REAR KICKSTAND section)
_ph, _ov, _bs = (math.radians(P[k]) for k in ("stand_park_deg", "stand_over_deg", "stand_stow_deg"))
P["stand_leg"] = (P["stand_px"] * math.sin(_ph) + P["stand_pz"] * math.cos(_ph) + P["wheel_d"] / 2.0 - P["stand_foot_r"]) / math.cos(_ov)
P["stand_stop_deg"] = P["stand_park_deg"] - P["stand_over_deg"]          # leg direction at the hard stop, from body -z towards the back
P["stand_max_deg"] = P["stand_stow_deg"] - P["stand_stop_deg"]           # joint range: 0 = stowed .. max = on the stop
P["stand_foot_x"] = P["stand_px"] - P["stand_leg"] * math.sin(_bs)        # foot pad centre when stowed (q = 0)
P["stand_foot_z"] = P["stand_pz"] - P["stand_leg"] * math.cos(_bs)
WY = P["track"] / 2.0                    # wheel centre |y|
PLATE_IN = P["plate_y"] - P["plate_t"]   # inner face of side plate (motor face)

C = dict(  # colours (sRGB hex)
    body="#B9B3A8", body2="#A8A196", ember="#FF5B1F", tire="#2B2A29", motor="#3B3C3F",
    motor_cap="#1C1C1E", metal="#A9AEB3", pcb="#1F2A24", pcb_blue="#1D3557", pcb_green="#1E5B3A",
    chip="#111111", battery="#2E4A6B", phone="#2A2C31", screen="#070708", eye="#FFF4E8",
    brass="#B89B5E", rubber="#222222", lens="#0E0F12", tt_yellow="#E8B420", tt_white="#E9E7E2",
    servo_blue="#27408B",
)

PARTS = []  # dict(name, link, shape, mass_g, color, kind, material, explode, note)


def add(name, link, shape, color, mass=None, material="PLA", explode=(0, 0, 0), note="", render_only=False, print_=None,
        sub=""):
    PARTS.append(dict(name=name, link=link, shape=shape, color=color, mass=mass, material=material,
                      explode=explode, note=note, render_only=render_only, print_=print_, sub=sub))


# --------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def edges_parallel(shape, axis, minlen=0.0):
    a = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}[axis]
    out = []
    for e in shape.Edges:
        if e.Curve.TypeId != "Part::GeomLine" or e.Length < minlen:
            continue
        d = e.tangentAt(e.FirstParameter)
        if abs(abs(d.dot(a)) - 1.0) < 1e-6:
            out.append(e)
    return out


def rbox(x0, x1, y0, y1, z0, z1, r, axis="z", soft=0.0):
    b = box(x0, x1, y0, y1, z0, z1)
    try:
        b = b.makeFillet(r, edges_parallel(b, axis))
    except Exception:
        pass
    if soft > 0:
        try:
            b = b.makeFillet(soft, b.Edges)
        except Exception:
            pass
    return b


def soften(shape, r):
    try:
        return shape.makeFillet(r, shape.Edges)
    except Exception:
        return shape


def rot_x(shape, deg):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(1, 0, 0), deg)
    return s


def cyl(r, h, base, d):
    return Part.makeCylinder(r, h, V(*base), V(*d))


def hexprism(af, h, base):  # hex standoff, across-flats af, along +z
    rr = af / math.sqrt(3.0)
    pts = [V(base[0] + rr * math.cos(math.pi / 3 * i), base[1] + rr * math.sin(math.pi / 3 * i), base[2]) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, h))


def hexprism_x(af, h, base):  # hex nut / pocket, across-flats af, along +x from base
    s = hexprism(af, h, (0, 0, 0))
    s.rotate(V(0, 0, 0), V(0, 1, 0), 90.0)
    s.translate(V(*base))
    return s


def prism_xy(pts, z0, z1):  # polygon in the xy plane extruded along z
    w = Part.makePolygon([V(x, y, z0) for x, y in pts] + [V(pts[0][0], pts[0][1], z0)])
    return Part.Face(w).extrude(V(0, 0, z1 - z0))


def prism_xz(pts, y0, y1):  # polygon in the xz plane extruded along y
    w = Part.makePolygon([V(x, y0, z) for x, z in pts] + [V(pts[0][0], y0, pts[0][1])])
    return Part.Face(w).extrude(V(0, y1 - y0, 0))


def annulus(r0, r1, z0, z1, cx=0.0, cy=0.0):
    return cyl(r1, z1 - z0, (cx, cy, z0), (0, 0, 1)).cut(cyl(r0, z1 - z0 + 2, (cx, cy, z0 - 1), (0, 0, 1)))


def fuse(shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    return s.removeSplitter()


def cut(s, tools):
    for t in tools:
        s = s.cut(t)
    return s


def slot_z(cx, cy, z0, h, length, width, along="x"):  # rounded slot through a deck
    r = width / 2.0
    L = length - width
    if along == "x":
        b = box(cx - L / 2, cx + L / 2, cy - r, cy + r, z0, z0 + h)
        c1 = cyl(r, h, (cx - L / 2, cy, z0), (0, 0, 1)); c2 = cyl(r, h, (cx + L / 2, cy, z0), (0, 0, 1))
    else:
        b = box(cx - r, cx + r, cy - L / 2, cy + L / 2, z0, z0 + h)
        c1 = cyl(r, h, (cx, cy - L / 2, z0), (0, 0, 1)); c2 = cyl(r, h, (cx, cy + L / 2, z0), (0, 0, 1))
    return b.fuse([c1, c2])


def bar_xz(p0, p1, w, y0, y1):
    """Round-ended bar in the xz plane from p0 to p1 (x, z), width w, spanning y0..y1."""
    dx, dz = p1[0] - p0[0], p1[1] - p0[1]
    ln = math.hypot(dx, dz)
    b = box(0, ln, y0, y1, -w / 2, w / 2)
    b.rotate(V(0, 0, 0), V(0, 1, 0), -math.degrees(math.atan2(dz, dx)))
    b.translate(V(p0[0], 0, p0[1]))
    ends = [cyl(w / 2, y1 - y0, (p[0], y0, p[1]), (0, 1, 0)) for p in (p0, p1)]
    return b.fuse(ends)


def gprops(shape):
    """(volume, com[3], inertia-about-com 3x3 for unit density, area) for solids or compounds."""
    sols = shape.Solids if shape.Solids else [shape]
    Vt = sum(x.Volume for x in sols)
    com = [sum(x.Volume * getattr(x.CenterOfMass, a) for x in sols) / Vt for a in "xyz"]
    I = [[0.0] * 3 for _ in range(3)]
    for x in sols:
        Mi = x.MatrixOfInertia
        Ic = [[Mi.A11, Mi.A12, Mi.A13], [Mi.A21, Mi.A22, Mi.A23], [Mi.A31, Mi.A32, Mi.A33]]
        c = x.CenterOfMass; d = [c.x - com[0], c.y - com[1], c.z - com[2]]; d2 = sum(v * v for v in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += Ic[i][j] + x.Volume * ((d2 if i == j else 0.0) - d[i] * d[j])
    return Vt, com, I, shape.Area


def printed_mass(shape, rho, shell_mm=None, infill=None):
    Vv, _, _, A = gprops(shape)
    shell = min(Vv, A * (P["shell"] if shell_mm is None else shell_mm))
    return rho * (shell + (P["infill"] if infill is None else infill) * (Vv - shell))


SO = [(sx * P["standoff_x"], sy * P["standoff_y"]) for sx in (-1, 1) for sy in (-1, 1)]


def deck(z0, holes=True, extra_cuts=()):
    t = P["deck_t"]
    d = rbox(-P["body_x"], P["body_x"], -PLATE_IN + 0.3, PLATE_IN - 0.3, z0, z0 + t, 12.0, "z")
    tools = [cyl(1.7, t + 2, (x, y, z0 - 1), (0, 0, 1)) for x, y in SO] if holes else []
    tools += list(extra_cuts)
    d = cut(d, tools)
    try:
        d = d.makeFillet(0.8, [e for e in d.Edges if abs(e.Vertexes[0].Point.z - (z0 + t)) < 1e-6 and len(e.Vertexes) <= 2 and e.Length > 30])
    except Exception:
        pass
    return d


# =========================================================================== BODY
bx = P["body_x"]
cx_ = P["chassis_x"]
d1z = P["deck1_z"]; d1t = d1z + P["deck_t"]
BX = P["bat_x"]

# --- chassis: one printed U-channel = bottom deck + two motor side plates
side_top = 36.0
plates = []
for s in (1, -1):
    y0, y1 = (PLATE_IN, P["plate_y"]) if s > 0 else (-P["plate_y"], -PLATE_IN)
    p = rbox(-cx_, cx_, y0, y1, d1z, side_top, 12.0, "y")
    if not TT:
        bore = cyl(11.5, 10, (0, y0 - 1, 0), (0, 1, 0))
        mh = [cyl(1.7, 10, (sx * 15.5, y0 - 1, sz * 15.5), (0, 1, 0)) for sx in (-1, 1) for sz in (-1, 1)]
        # lightening / cable window above the motor (rounded slot through the plate)
        w = Part.makeCylinder(5, 10, V(-14, y0 - 1, 29), V(0, 1, 0)).fuse(
            [Part.makeCylinder(5, 10, V(14, y0 - 1, 29), V(0, 1, 0)), box(-14, 14, y0 - 1, y1 + 1, 24, 34)])
        plates.append(cut(p, [bore] + mh + [w]))
    else:
        # TT motor seat: the gearbox lies flat on the inner face and stands on the bottom deck between two rails,
        # shaft through the 14 mm hub hole, 2 x M3 x 25 through plate + gearbox, a 5.4 mm hole for the locating
        # nub; its screw tab hangs through a slot in the deck.  The gearbox drops in, the screws only clamp.
        hub = cyl(7.0, 10, (0, y0 - 1, 0), (0, 1, 0))
        mh = [cyl(P["tt_hole_d"] / 2, 10, (sx * P["tt_hole_dx"], y0 - 1, P["tt_hole_dz"]), (0, 1, 0)) for sx in (-1, 1)]
        nub = cyl(P["tt_nub_d"] / 2 + 0.5, 10, (0, y0 - 1, P["tt_nub_dz"]), (0, 1, 0))
        p = cut(p, [hub, nub] + mh)
        gw = P["tt_gb_w"] / 2 + 0.25
        yi0, yi1 = (PLATE_IN - 4.0, PLATE_IN) if s > 0 else (-PLATE_IN, -PLATE_IN + 4.0)
        rails = [box(sx * gw if sx > 0 else -gw - 3, gw + 3 if sx > 0 else -gw, yi0, yi1, d1t, 14.0) for sx in (1, -1)]
        plates.append(fuse([p] + rails))
base_plate = rbox(-cx_, cx_, -P["plate_y"], P["plate_y"], d1z, d1t, 12.0, "z")
base_plate = cut(base_plate, [slot_z(0, 0, d1z - 1, 5, 26, 9, "y")] + [cyl(1.7, 6, (x, y, d1z - 1), (0, 0, 1)) for x, y in SO])
if TT:   # slots for the TT motors' screw tabs (the gearbox end sits on the deck)
    base_plate = cut(base_plate, [box(-4.0, 4.0, sy * (PLATE_IN - P["tt_gb_t"] / 2) - 2.0, sy * (PLATE_IN - P["tt_gb_t"] / 2) + 2.0,
                                      d1z - 1, d1t + 1) for sy in (1, -1)])
if not TT:   # NEMA17 underside sits 0.15 mm below the deck top and its connector hangs lower: relieve the deck under each motor
    base_plate = cut(base_plate, [box(-P["motor"] / 2 - 0.3, P["motor"] / 2 + 0.3, sy * 18.5 if sy > 0 else -PLATE_IN, PLATE_IN if sy > 0 else -18.5,
                                      d1t - 0.5, d1t + 1) for sy in (1, -1)] +
                     [box(-8.5, 8.5, sy * 18.5 if sy > 0 else -27.5, 27.5 if sy > 0 else -18.5, d1z - 1, d1t + 1) for sy in (1, -1)])
STAND_FIX_Y = (-4.0, 12.0) if not TT else (-28.0, 28.0)   # stand bracket screws (clear of its two cheeks / of the ESP32 sockets)
# bumper lips front/back (protect the decks when it falls)
lips = [rbox(sx * cx_ - (4 if sx > 0 else 0), sx * cx_ + (0 if sx > 0 else 4), -PLATE_IN, PLATE_IN, d1t, d1t + 6, 2.0, "x")
        for sx in (1, -1)]
lips[1] = lips[1].cut(box(-cx_ - 1, -cx_ + 5, -24.0, 24.0, d1t - 1, d1t + 8))   # rear lip: gap for the stand servo bracket
if not TT:   # 2 x M3 from below into the stand bracket's floor plate
    base_plate = cut(base_plate, [cyl(1.7, 6, (-27.0, y, d1z - 1), (0, 0, 1)) for y in STAND_FIX_Y])
chassis = fuse([base_plate] + plates + lips)
chassis = soften(chassis, 0.6)
add("chassis", "base_link", chassis, C["body"], material="PETG" if TT else "PLA", print_=(1.2, 0.3) if TT else None,
    note=("printed U-channel: bottom deck + 2 mm TT motor plates with saddles (PETG)" if TT
          else "printed U-channel: bottom deck + motor plates"), explode=(0, 0, -30))

if not TT:
    # --- motors (NEMA17 42x42x40) mounted on the inner faces of the side plates, shafts outward
    for s, nm in ((1, "L"), (-1, "R")):
        m = P["motor"]; L = P["motor_len"]
        y_face = s * PLATE_IN
        y_back = y_face - s * L
        y0, y1 = min(y_face, y_back), max(y_face, y_back)
        body = box(-m / 2, m / 2, y0, y1, -m / 2, m / 2)
        body = body.makeChamfer(4.0, edges_parallel(body, "y"))
        # end caps darker: split visual into body (centre stack) and caps
        cap_t = 8.0
        cap_back = box(-m / 2, m / 2, min(y_back, y_back + s * cap_t), max(y_back, y_back + s * cap_t), -m / 2, m / 2)
        cap_back = cap_back.makeChamfer(4.0, edges_parallel(cap_back, "y"))
        core = body.cut(cap_back)
        boss = cyl(11.0, 2.0, (0, y_face, 0), (0, s, 0))
        conn = box(-8, 8, y0 + (0 if s > 0 else L - 6), y0 + (6 if s > 0 else L), -m / 2 - 5, -m / 2)  # rear connector
        mm = P["motor_mass"]
        vol_total = core.Volume + cap_back.Volume
        add(f"motor_{nm}", "base_link", core.fuse(boss), C["motor"], mass=mm * core.Volume / vol_total, material="steel",
            explode=(0, s * 35, 0), note="NEMA17 42x42x40 1.8deg")
        add(f"motor_{nm}_cap", "base_link", cap_back.fuse(conn), C["motor_cap"], mass=mm * cap_back.Volume / vol_total,
            material="steel", explode=(0, s * 35, 0))
else:
    # --- TT gear motors, long axis up: gearbox z -11 .. +26, motor can up to +53.4, shaft on the wheel axis
    for s, nm in ((1, "L"), (-1, "R")):
        gw = P["tt_gb_w"] / 2; gt = P["tt_gb_t"]
        ya, yb = sorted((s * PLATE_IN, s * (PLATE_IN - gt)))
        yc = (ya + yb) / 2
        z0 = -P["tt_gb_below"]; z_gb = z0 + 37.0; z_top = z0 + P["tt_len"]
        gb = rbox(-gw, gw, ya, yb, z0, z_gb, 4.0, "y")
        gb = cut(gb, [cyl(P["tt_hole_d"] / 2 - 0.2, gt + 2, (sx * P["tt_hole_dx"], ya - 1, P["tt_hole_dz"]), (0, 1, 0)) for sx in (-1, 1)])
        tab = box(-3.0, 3.0, yc - 1.0, yc + 1.0, z0 - P["tt_tab"], z0).cut(cyl(1.4, 4, (0, yc - 2, z0 - 2.4), (0, 1, 0)))
        can = cyl(10.0, z_top - z_gb - 2.0, (0, yc, z_gb), (0, 0, 1)).common(box(-11, 11, yc - 7.6, yc + 7.6, z_gb - 1, z_top))
        endcap = cyl(5.0, 2.0, (0, yc, z_top - 2.0), (0, 0, 1))
        add(f"motor_{nm}", "base_link", gb.fuse(tab), C["tt_yellow"], mass=13.0, material="ABS", explode=(0, -s * 30, 0),
            note="TT gear motor 1:48, 3-6 V, 200 rpm / 0.8 kgf.cm stall at 6 V, 30.6 g")
        add(f"motor_{nm}_cap", "base_link", can.fuse(endcap), C["metal"], mass=P["motor_mass"] - 13.0 - 1.0, material="steel",
            explode=(0, -s * 30, 0))

# --- IMU (GY-521) between the motors: on the axle plane on a pedestal (stepper), or on a bridge over the flat
#     battery holder (TT; the chip then sits IMU_Z above the axle plane)
if not TT:
    IMU_Z = 0.0
    ped = rbox(-9, 9, -9, 9, d1t, -0.8, 3.0, "z")
    ped = ped.cut(cyl(1.3, 30, (0, 0, d1t - 1), (0, 0, 1)))
else:
    IMU_Z = d1t + 21.0 + 1.0 + 2.5 + 0.8             # holder 21 high, 1 mm air, 2.5 mm bridge, half the PCB
    ped = fuse([box(-10, 10, -42.0, 42.0, IMU_Z - 3.3, IMU_Z - 0.8)] +
               [box(-10, 10, sy * 39.3 if sy > 0 else -42.0, 42.0 if sy > 0 else -39.3, d1t, IMU_Z - 0.8) for sy in (1, -1)])
    ped = cut(ped, [cyl(1.3, 6, (sx * 5.0, 0, IMU_Z - 4), (0, 0, 1)) for sx in (-1, 1)])
add("imu_pedestal", "base_link", ped, C["body2"], explode=(0, 0, -30) if not TT else (0, 0, 8),
    note="" if not TT else "bridge over the battery holder, glued/screwed to the bottom deck beside the gearboxes")
imu_pcb = rbox(-8, 8, -10.5, 10.5, IMU_Z - 0.8, IMU_Z + 0.8, 1.0, "z")
imu_chip = box(-2, 2, -2, 2, IMU_Z + 0.8, IMU_Z + 1.7)
add("imu_gy521", "base_link", imu_pcb, C["pcb_blue"], mass=2.5, material="FR4", explode=(0, 0, -15) if not TT else (0, 0, 14),
    note="MPU-6050, chip on axle plane" if not TT else "MPU-6050 on the bridge, %.1f mm above the axle plane" % IMU_Z)
add("imu_chip", "base_link", imu_chip, C["chip"], mass=0.1, material="FR4", explode=(0, 0, -15) if not TT else (0, 0, 14))

# --- standoffs (M3 aluminium hex, 5.5 AF)
z2 = P["deck2_z"]; z2t = z2 + P["deck_t"]
z4 = P["deck4_z"]; z4t = z4 + P["deck_t"]
if TT:
    levels = [(d1t, z2), (z2t, z4)]; lev_ex = [-10, 30]
else:
    levels = [(d1t, z2), (z2t, P["deck3_z"]), (P["deck3_z"] + P["deck_t"], z4)]; lev_ex = [-10, 20, 55]
for li, (za, zb) in enumerate(levels):
    for (x, y) in SO:
        h = zb - za
        add(f"standoff_{li}_{x:+.0f}_{y:+.0f}", "base_link", hexprism(5.5, h, (x, y, za)), C["metal"],
            mass=0.052 * h, material="Al", explode=(0, 0, lev_ex[li]))
# (aluminium M3 hex standoff ~0.054 g/mm)

# --- electronics deck: ESP32 DevKit V1 + motor drivers + bulk cap
cable2 = [slot_z(0, 0, z2 - 1, 5, 30, 10, "y"), slot_z(-30, 0, z2 - 1, 5, 40, 8, "y")]
if TT:
    cable2 += [slot_z(0, sy * 36, z2 - 1, 5, 20, 7, "x") for sy in (-1, 1)]     # TT motor leads come up beside the cans
    cable2 += [cyl(1.7, 6, (-31.0, y, z2 - 1), (0, 0, 1)) for y in STAND_FIX_Y]   # stand servo bracket, beside the cable slot
add("deck_electronics", "base_link", deck(z2, extra_cuts=cable2), C["body"], explode=(0, 0, 10))
# ESP32 DevKit V1: 51.5 x 28.3 PCB on 8.5 mm header sockets
ex = -14.0
sock = [box(ex - 13.5 + o, ex - 11.0 + o, -24.0, 24.0, z2t, z2t + 8.5) for o in (0.0, 24.5)]
add("esp32_sockets", "base_link", fuse(sock), C["motor_cap"], mass=4.0, material="PA", explode=(0, 0, 15))
pcb = rbox(ex - 14.15, ex + 14.15, -25.75, 25.75, z2t + 8.5, z2t + 10.1, 1.0, "z")
add("esp32_devkit", "base_link", pcb, C["pcb"], mass=7.0, material="FR4", explode=(0, 0, 22), note="ESP32 DevKit V1")
shield = box(ex - 9, ex + 9, 25.75 - 18.0, 25.75 - 1.0, z2t + 10.1, z2t + 13.2)
add("esp32_module", "base_link", shield, C["metal"], mass=3.0, material="steel", explode=(0, 0, 22))
usb = box(ex - 4, ex + 4, -25.75 - 1.0, -25.75 + 5.0, z2t + 10.1, z2t + 13.1)
add("esp32_usb", "base_link", usb, C["metal"], mass=0.3, material="steel", explode=(0, 0, 22))
if not TT:
    for s, nm in ((1, "L"), (-1, "R")):
        yc = s * 19.0; xc = 21.0
        add(f"a4988_{nm}_sock", "base_link", fuse([box(xc - 7.6, xc - 5.1, yc - 10, yc + 10, z2t, z2t + 8.5),
                                                   box(xc + 5.1, xc + 7.6, yc - 10, yc + 10, z2t, z2t + 8.5)]),
            C["motor_cap"], mass=1.5, material="PA", explode=(0, 0, 15))
        add(f"a4988_{nm}", "base_link", box(xc - 7.6, xc + 7.6, yc - 10.15, yc + 10.15, z2t + 8.5, z2t + 10.1), C["pcb_green"],
            mass=1.5, material="FR4", explode=(0, 0, 22), note="A4988 carrier")
        hs = fuse([box(xc - 4.5, xc + 4.5, yc - 4.5, yc + 4.5, z2t + 10.1, z2t + 11.5)] +
                  [box(xc - 4.5, xc + 4.5, yc - 4.5 + 1.8 * k, yc - 4.5 + 1.8 * k + 0.9, z2t + 11.5, z2t + 16.0) for k in range(5)])
        add(f"a4988_{nm}_heatsink", "base_link", hs, C["metal"], mass=1.5, material="Al", explode=(0, 0, 22))
    cap = cyl(4.0, 12.0, (24.0, 0.0, z2t), (0, 0, 1))
else:
    xc = 21.0   # one dual H-bridge breakout (DRV8833 26.7 x 17.8 mm; a TB6612FNG board fits the same sockets' footprint)
    add("drv8833_sock", "base_link", fuse([box(xc - 8.9, xc - 6.4, -12, 12, z2t, z2t + 8.5), box(xc + 6.4, xc + 8.9, -12, 12, z2t, z2t + 8.5)]),
        C["motor_cap"], mass=2.0, material="PA", explode=(0, 0, 15))
    add("drv8833", "base_link", box(xc - 8.9, xc + 8.9, -13.35, 13.35, z2t + 8.5, z2t + 10.1), C["pcb_green"], mass=2.0,
        material="FR4", explode=(0, 0, 22), note="DRV8833 dual H-bridge (1.5 A per channel) for the two TT motors")
    add("drv8833_chip", "base_link", box(xc - 3.2, xc + 3.2, -2.5, 2.5, z2t + 10.1, z2t + 11.3), C["chip"], mass=0.2, material="FR4",
        explode=(0, 0, 22))
    cap = cyl(4.0, 12.0, (24.0, 22.0, z2t), (0, 0, 1))
add("bulk_cap_100uF", "base_link", cap, "#2D2D30", mass=1.5, material="Al", explode=(0, 0, 22))

# --- battery
if not TT:
    z3 = P["deck3_z"]; z3t = z3 + P["deck_t"]
    cable3 = [slot_z(0, -36, z3 - 1, 5, 24, 8, "x"), slot_z(0, 36, z3 - 1, 5, 24, 8, "x")]
    strap_slots = [slot_z(BX + sx * 31.5, 0, z3 - 1, 5, 18, 3, "y") for sx in (-1, 1)]
    add("deck_battery", "base_link", deck(z3, extra_cuts=cable3 + strap_slots), C["body"], explode=(0, 0, 45))
    bat = rbox(BX - 28, BX + 28, -33.5, 33.5, z3t, z3t + 19.0, 7.0, "y", soft=1.5)
    add("battery_3s", "base_link", bat, C["battery"], mass=150.0, material="Li-ion", explode=(0, 0, 70),
        note="3S1P 18650 11.1 V 2600 mAh")
    strap = fuse([box(BX - 29, BX + 29, -6, 6, z3t + 19.0, z3t + 20.2), box(BX - 29, BX - 28, -6, 6, z3t, z3t + 19.5),
                  box(BX + 28, BX + 29, -6, 6, z3t, z3t + 19.5)])
    add("battery_strap", "base_link", strap, C["motor_cap"], mass=3.0, material="nylon", explode=(0, 0, 72))
    lbl = box(BX - 20, BX + 20, -33.6, -33.5, z3t + 4, z3t + 15)
    add("battery_label", "base_link", lbl, C["ember"], mass=0.0, render_only=True, explode=(0, 0, 70))
    zp = z3t; pex = 60                    # power strip (bucks + switch) lives beside the battery
else:
    # 2S: two 18650 cells in a standard 77 x 41 x 21 mm holder, flat on the bottom deck over the axle (2 x M3)
    bat = rbox(BX - 20.5, BX + 20.5, -38.5, 38.5, d1t, d1t + 21.0, 4.0, "y", soft=1.0)
    add("battery_2s", "base_link", bat, C["battery"], mass=104.0, material="Li-ion", explode=(0, 0, -5),
        note="2S 18650 (2 cells in a 77 x 41 x 21 holder), 7.4 V; flat on the bottom deck between the gearboxes")
    lbl = box(BX - 12, BX + 12, -38.6, -38.5, d1t + 4, d1t + 17)
    add("battery_label", "base_link", lbl, C["ember"], mass=0.0, render_only=True, explode=(0, 0, -5))
    zp = z2t; pex = 22                    # power strip shares the electronics deck
# buck (LM2596 module 43 x 21) on the right strip, along x
by = -46.0
add("buck_pcb", "base_link", box(-21.5, 21.5, by - 10.5, by + 10.5, zp + 4.0, zp + 5.6), C["pcb_blue"], mass=6.0,
    material="FR4", explode=(0, 0, pex), note="LM2596 buck -> 5 V")
add("buck_inductor", "base_link", box(-4, 8, by - 6, by + 6, zp + 5.6, zp + 13.0), "#202022", mass=4.0,
    material="ferrite", explode=(0, 0, pex))
add("buck_caps", "base_link", fuse([cyl(4.0, 11, (-14, by - 4, zp + 5.6), (0, 0, 1)), cyl(4.0, 11, (15, by + 4, zp + 5.6), (0, 0, 1))]),
    "#2D2D30", mass=2.0, material="Al", explode=(0, 0, pex))
add("buck_spacers", "base_link", fuse([cyl(1.6, 4, (sx * 18, by + sy * 7.5, zp), (0, 0, 1)) for sx in (-1, 1) for sy in (-1, 1)]),
    C["metal"], mass=0.5, material="nylon", explode=(0, 0, pex - 5))
# power switch: printed housing on the left strip between the standoffs, rocker faces outward (+y)
sw0, sw1 = (-10.5, 10.5) if TT else (-26.0, -5.0)   # clear of the standoffs (x = +-25 on the TT model, +-30 otherwise)
ye = PLATE_IN - 0.3                                    # deck edge
hous = rbox(sw0, sw1, ye - 19.0, ye, zp, zp + 16, 3.0, "y")
hous = hous.cut(box(sw0 + 2.5, sw1 - 2.5, ye - 10.0, ye + 1.0, zp + 3, zp + 13))
add("switch_housing", "base_link", soften(hous, 0.5), C["body2"], explode=(0, 0, pex))
rock = box(sw0 + 3.0, sw1 - 3.0, ye - 9.5, ye, zp + 3.5, zp + 12.5)
rock = rock.fuse(soften(box(sw0 + 4.0, sw1 - 4.0, ye, ye + 1.5, zp + 8.0, zp + 12.0), 0.5))
add("power_switch", "base_link", rock, C["ember"], mass=4.0, material="PA", explode=(0, 0, pex), note="KCD1 rocker, kill switch")

# =========================================================================== HEAD (neck base, pan, tilt, bayonet, phone case)
# Local frames.  H: origin where the tilt axis (y) meets the roll axis (x); x forward, z up; the case and the
# phone are built in H in portrait.  PN: origin on the pan axis at the top of the turntable; H sits MAST_H
# above it.  Body: the pan axis stands at (NECK_X, 0) on the top deck.
PH0, PW0, PT0 = P["phone_h"], P["phone_w"], P["phone_t"]          # the bare phone
# what sits in the chamber: the phone in its cover (or the bare phone with FLAMY_COVER=none).  From here on ph / pw /
# pt are that outside size; the holder is built around it.  The phone is centred in the cover; CB = cover back wall.
ph, pw, pt = (P["cover_h"], P["cover_w"], P["cover_t"]) if COVER else (PH0, PW0, PT0)
CB = (pt - PT0) * P["cover_back_share"] if COVER else 0.0
R_CL = P["roll_face_r"]                           # tilt block front face (everything on the fork stays inside this radius)
XCO = P["case_back_x"]                            # case back face
XB = XCO + P["holder_back"]                       # phone back plane
XF = XB + pt + P["holder_lip"]                    # front (lip) face
YC = 0.0                                          # the holder centres the phone on the roll axis
RP0 = min(10.5, PW0 / 6.5)                        # phone corner radius (y-z)
RP = RP0 + (pw - PW0) / 2.0                       # corner radius of what sits in the chamber
XPB = XB + CB                                     # the phone's own back plane
CW, CE = P["holder_rail"], P["holder_end"]
CY = pw / 2.0 + CW                                # holder half width
CZT, CZB = ph / 2.0 + CE, -(ph / 2.0 + CE)        # holder top / bottom
ZCAP = ph / 2.0 - P["cap_h"]                      # cradle / top cap seam
ZR = P["case_z"]                                  # bayonet axis above the tilt axis (roll parts are built about it)
MAST_H = P["mast_h"]; MFX = P["mast_front"]; MAST_D = P["mast_depth"]
Z_NB = z4t                                        # neck base sits on the top deck
Z_PN = Z_NB + 22.5                                # turntable top
NX0 = P["neck_x0"]
if abs(NECK_X - NX0) > P["rail_travel"] + 1e-9:
    raise SystemExit("FLAMY_NECK_X must be within %g +- %g mm (slot travel)" % (NX0, P["rail_travel"]))


def place(shape, sub, roll=False):
    """Local build frame -> body frame at the configured pose."""
    s = shape.copy()
    if sub == "neck_tilt":
        if roll and LANDSCAPE:
            s.rotate(V(0, 0, 0), V(1, 0, 0), -90.0)        # case turned on its bayonet
        if roll:
            s.translate(V(0, 0, ZR))                       # the bayonet axis sits ZR above the tilt axis
        if TILT:
            s.rotate(V(0, 0, 0), V(0, 1, 0), -TILT)        # + = look up
        s.translate(V(0, 0, MAST_H))
    if sub in ("neck_tilt", "neck_pan"):
        if PAN:
            s.rotate(V(0, 0, 0), V(0, 0, 1), PAN)          # + = look left
        s.translate(V(NECK_X, 0, Z_PN))
    return s


def place_pt(p, sub, roll=False):
    c = place(Part.Vertex(V(*p)), sub, roll).Point
    return (c.x, c.y, c.z)


HEAD = []   # (name, sub, roll, local shape, colour, kwargs)


def hadd(name, sub, shape, color, roll=False, **kw):
    HEAD.append((name, sub, roll, shape, color, kw))


# --- top deck: window for the pan servo (it hangs through the deck, +-6 mm trim) and 4 x M3 for the neck base
win = box(NX0 - 17.2 - P["rail_travel"] - 0.5, NX0 + 6.2 + P["rail_travel"] + 0.5, -6.6, 6.6, z4 - 1, z4t + 1)
nb_holes = [cyl(1.7, 6, (NX0 + sx * 20.0, sy * 31.0, z4 - 1), (0, 0, 1)) for sx in (-1, 1) for sy in (-1, 1)]
add("deck_top", "base_link", deck(z4, extra_cuts=[win] + nb_holes), C["body"], explode=(0, 0, 80))

# --- neck base (fixed): plate + bearing ring + 4 posts for the retainer; the pan servo's tabs screw onto the plate
nb = rbox(NECK_X - 30, NECK_X + 30, -36, 36, Z_NB, Z_NB + 5.0, 6.0, "z")
nb = nb.fuse(annulus(23.0, 29.0, Z_NB + 5.0, Z_NB + 13.5, NECK_X, 0.0))
POSTS = [(NECK_X + sx * 23.5, sy * 23.5) for sx in (-1, 1) for sy in (-1, 1)]
nb = fuse([nb] + [cyl(4.0, 11.2, (x, y, Z_NB + 5.0), (0, 0, 1)) for x, y in POSTS])
nb = cut(nb, [box(NECK_X - 17.2, NECK_X + 6.2, -6.3, 6.3, Z_NB - 1, Z_NB + 6.0)] +
         [cyl(1.3, 12, (x, y, Z_NB + 6.0), (0, 0, 1)) for x, y in POSTS] +
         [cyl(0.9, 7, (NECK_X - 5.5 + sx * 13.9, 0, Z_NB - 1), (0, 0, 1)) for sx in (-1, 1)] +
         [slot_z(NECK_X + sx * 20.0, sy * 31.0, Z_NB - 1, 7, 3.4 + 2 * P["rail_travel"], 3.4, "x") for sx in (-1, 1) for sy in (-1, 1)] +
         [box(NECK_X - 30, NECK_X - 22.5, -3.0, 3.0, Z_NB + 5.0, Z_NB + 14.0)])     # notch in the ring: pan servo lead
add("neck_base", "base_link", nb, C["body2"], material="PETG", print_=(1.2, 0.4), explode=(0, 0, 95), sub="neck_base",
    note="PETG; 4 x M3 into the top deck through +-6 mm slots (fore-aft CoM trim); turntable runs on the ring")
ret = annulus(25.6, 37.5, Z_NB + 16.2, Z_NB + 18.7, NECK_X, 0.0)
ret = cut(ret, [cyl(1.7, 5, (x, y, Z_NB + 15.0), (0, 0, 1)) for x, y in POSTS])
add("neck_retainer", "base_link", ret, C["body2"], material="PETG", print_=(1.2, 0.5), explode=(0, 0, 112), sub="neck_base",
    note="PETG ring, 4 x M3 x 8 countersunk into the posts; holds the turntable flange down")


def mg90s(axis_up=True):
    """MG90S (22.8 x 12.2 x 22.7 case, tabs 32.1 wide at 15.9-18.4 above the base, shaft 5.9 from the end).
    Returned with the output spline along +z, tab underside at z = 0 and the shaft axis at x = y = 0."""
    case = rbox(-16.9, 5.9, -6.1, 6.1, -15.9, 6.7, 1.0, "z")
    tabs = box(-21.55, 10.55, -6.1, 6.1, 0.0, 2.5)
    tabs = cut(tabs, [cyl(1.1, 4, (-5.5 + sx * 13.9, 0, -1), (0, 0, 1)) for sx in (-1, 1)])
    boss = cyl(5.9, 4.0, (0, 0, 6.7), (0, 0, 1))
    spline = cyl(2.4, 3.2, (0, 0, 10.7), (0, 0, 1))
    return case.fuse(tabs).fuse(boss), spline


sv_body, sv_spl = mg90s()
pan_body = sv_body.copy(); pan_body.translate(V(NECK_X, 0, Z_NB + 5.0))
pan_spl = sv_spl.copy(); pan_spl.translate(V(NECK_X, 0, Z_NB + 5.0))
add("pan_servo", "base_link", pan_body, C["servo_blue"], mass=P["neck_servo_mass"] - 0.8, material="servo", explode=(0, 0, 100),
    sub="neck_base", note="MG90S, 1.8 kgf.cm @4.8 V / 2.2 @6 V, 0.1 s/60 deg; tabs on the neck base, body hangs through the deck")
add("pan_servo_spline", "base_link", pan_spl, C["brass"], mass=0.8, material="brass", explode=(0, 0, 100), sub="neck_base")

# --- pan link (frame PN): turntable + mast + fork, tilt servo, idler screw
# The mast's two screws sit in the flat middle of its foot (|y| <= 8, full 8 mm depth: 2.7 mm of wall in front and
# behind).  At |y| = 11 they stood in the chamfered rear corners with 0.6 mm of wall behind them.
MAST_SCREW_Y = 5.0
MAST_FOOT_H = 16.0        # solid foot = the height of the front gusset; the lead window starts where the gusset ends
disc = cyl(29.0, 2.5, (0, 0, -9.0), (0, 0, 1)).fuse(cyl(25.0, 6.5, (0, 0, -6.5), (0, 0, 1)))
tongue = box(MFX - MAST_D, -15.0, -18, 18, -3.3, 0.0)
disc = fuse([disc, tongue])
disc = cut(disc, [cyl(6.6, 2.5, (0, 0, -9.1), (0, 0, 1)),                                           # servo boss
                  cyl(4.1, 6.6, (0, 0, -9.1), (0, 0, 1)), box(-3.0, 17.5, -3.0, 3.0, -9.1, -2.5),       # horn pocket (open below)
                  cyl(2.9, 4.0, (0, 0, -3.0), (0, 0, 1))] +                                            # horn screw access
           [cyl(1.7, 6, (MFX - MAST_D / 2, sy * MAST_SCREW_Y, -4.0), (0, 0, 1)) for sy in (-1, 1)])            # mast screws
hadd("pan_turntable", "neck_pan", disc, C["body2"], material="PETG", print_=(1.2, 0.5), explode=(0, 0, 120),
     note="PETG turntable; servo horn in the pocket underneath, horn screw from the top, 2 x M3 countersunk up into the mast")
# rear corners chamfered: the mast must stay within 31 mm of the pan axis to pass the stowed stand foot at any pan angle
mast = prism_xy([(MFX, -18), (MFX, 18), (MFX - 2.0, 18), (MFX - MAST_D, 8), (MFX - MAST_D, -8), (MFX - 2.0, -18)], 0.0, MAST_H + 9.0)
# lead window.  It starts at the top of the gusset: lower (it was 14) the gusset closed it with a feather-edged skin,
# 1 mm tapering to nothing.
mast = mast.cut(box(MFX - MAST_D - 1.0, MFX + 1.0, -10, 10, MAST_FOOT_H, MAST_H - 24.0))
gusset = prism_xz([(MFX, 0.0), (MFX + 8.0, 0.0), (MFX, MAST_FOOT_H)], -18.0, 18.0)
# the mast prints standing on its foot: the underside of the +y arm's nose is a 45 deg chamfer (it was 36 deg)
arm_p = prism_xz([(MFX, MAST_H - 9), (6.0, MAST_H - 9), (11.5, MAST_H - 3.5), (11.5, MAST_H + 3.5), (4.0, MAST_H + 9),
                  (MFX, MAST_H + 9)], 14.0, 18.0)
arm_p = cut(arm_p, [box(-17.1, 6.1, 13, 19, MAST_H - 6.3, MAST_H + 6.3)] +
            [cyl(0.9, 6, (-5.5 + sx * 13.9, 13, MAST_H), (0, 1, 0)) for sx in (-1, 1)])
arm_m = box(MFX, 0.0, -18, -14, MAST_H - 9, MAST_H + 9).fuse(cyl(9.0, 4.0, (0, -18, MAST_H), (0, 1, 0)))
# idler bore with a 45 deg roof (teardrop), so its top prints without support; the screw bears on the round part
arm_m = arm_m.cut(cyl(3.15, 6, (0, -19, MAST_H), (0, 1, 0)).fuse(
    prism_xz([(-3.15 * 0.7071, MAST_H + 3.15 * 0.7071), (3.15 * 0.7071, MAST_H + 3.15 * 0.7071), (0.0, MAST_H + 3.15 * 1.4142)], -19.0, -13.0)))
mastf = fuse([mast, gusset, arm_p, arm_m])
mastf = cut(mastf, [cyl(1.3, 12, (MFX - MAST_D / 2, sy * MAST_SCREW_Y, -1.0), (0, 0, 1)) for sy in (-1, 1)])
hadd("neck_mast", "neck_pan", mastf, C["body2"], material="PETG", print_=(1.2, 0.35), explode=(-30, 0, 135),
     note="PETG mast + fork, print standing on its foot; tilt servo in the +y arm, idler screw in the -y arm")
tb, ts = mg90s()
for shp in (tb, ts):                                   # spline toward -y, case outboard of the +y arm
    shp.rotate(V(0, 0, 0), V(1, 0, 0), 90.0)
    shp.translate(V(0, 20.5, MAST_H))
hadd("tilt_servo", "neck_pan", tb, C["servo_blue"], mass=P["neck_servo_mass"] - 0.8, material="servo", explode=(-30, 45, 135),
     note="MG90S; tabs on the outside of the +y fork arm (2 self-tapping screws from the servo bag)")
hadd("tilt_servo_spline", "neck_pan", ts, C["brass"], mass=0.8, material="brass", explode=(-30, 45, 135))
idler = cyl(3.0, 17.0, (0, -21.0, MAST_H), (0, 1, 0)).fuse(cyl(5.0, 3.5, (0, -21.5, MAST_H), (0, 1, 0)))
hadd("tilt_idler_screw", "neck_pan", idler, C["metal"], mass=4.5, material="steel", explode=(-30, -40, 135),
     note="M6 x 16 = idler axis, coaxial with the tilt servo, threads into the tilt block")
pan_horn = cyl(3.9, 4.0, (0, 0, -6.8), (0, 0, 1)).fuse(box(0, 16.0, -2.5, 2.5, -4.6, -2.6))
hadd("pan_horn", "neck_pan", pan_horn, C["tt_white"], mass=0.5, material="POM", explode=(0, 0, 112),
     note="single-arm horn from the MG90S bag")

# --- tilt link (frame H): tilt block, bayonet puck; the detachable case (frame H, portrait, roll=True) and the phone
blk = fuse([box(-8.0, R_CL, -12, 12, -12, 12), box(-5.0, 5.0, 3.0, 12.0, 12.0, 18.0),          # body + horn ear
            cyl(5.0, 2.0, (0, -14.0, 0), (0, 1, 0))])                                           # idler washer
blk = soften(blk, 0.8)
blk = cut(blk, [cyl(2.65, 30, (-9, 0, 0), (1, 0, 0)),                                          # M5 puck bolt
                hexprism_x(8.2, 4.4, (-8.5, 0, 0))] +                                          # captive M5 nut (from the back)
          [cyl(1.6, 4.0, (R_CL - 3.5, sy * 7.0, 0.0), (1, 0, 0)) for sy in (-1, 1)] +          # 2 anti-rotation pins
          [cyl(6.5, 2.9, (0, 9.2, 0), (0, 1, 0)), cyl(4.1, 4.2, (0, 5.0, 0), (0, 1, 0)), box(-3.0, 3.0, 5.0, 12.1, 0.0, 17.0),  # servo boss + horn pocket
           cyl(2.5, 19.6, (0, -14.5, 0), (0, 1, 0))])                                          # horn-screw access / M6 idler thread
hadd("tilt_block", "neck_tilt", blk, C["body2"], material="PETG", print_=(1.6, 0.6), explode=(0, 0, 150),
     note="PETG; pivots on the tilt servo horn (+y) and the M6 idler (-y); front face carries the bayonet puck")
t_horn = cyl(3.9, 4.0, (0, 5.2, 0), (0, 1, 0)).fuse(box(-2.5, 2.5, 5.2, 7.2, 0, 16.0))
hadd("tilt_horn", "neck_tilt", t_horn, C["tt_white"], mass=0.5, material="POM", explode=(0, 20, 150))

# bayonet puck: neck through the socket lip, core + 4 lugs behind it.  Drawn locked (lugs at 0 / 90 / 180 / 270 deg,
# under the lip); the case goes on 45 deg turned (lugs through the 4 notches) and turns 45 deg to lock, so it locks in
# portrait or landscape.  A sprung ball in the puck clicks into a dimple at each locked position.
XL0 = XCO + P["socket_lip_t"]                                   # lugs start behind the lip
XL1 = XCO + P["socket_depth"] - 0.1
puck = fuse([cyl(P["mount_neck_r"], XCO - R_CL + 0.2, (R_CL - 0.1, 0, 0), (1, 0, 0)),
             cyl(P["mount_core_r"], XL1 - XCO + 0.1, (XCO - 0.1, 0, 0), (1, 0, 0))] +
            [rot_x(box(XL0 + 0.05, XL1, -4.0, 4.0, 0.0, P["mount_r"]), 90.0 * k) for k in range(4)])
puck = puck.common(cyl(P["mount_r"], XL1 - R_CL + 1, (R_CL - 0.5, 0, 0), (1, 0, 0)))
puck = cut(puck, [cyl(2.65, 20, (R_CL - 1, 0, 0), (1, 0, 0)), Part.makeCone(2.65, 5.2, 2.6, V(XL1 - 2.6, 0, 0), V(1, 0, 0)),  # M5 countersunk
                  cyl(1.6, 4.0, (R_CL - 0.5, 7.0, 0.0), (1, 0, 0)), cyl(1.6, 4.0, (R_CL - 0.5, -7.0, 0.0), (1, 0, 0)),
                  cyl(1.6, 2.0, (XL1 - 1.5, 0.0, 9.5), (1, 0, 0))])                                 # detent ball
puck.translate(V(0, 0, ZR))
hadd("case_mount", "neck_tilt", puck, C["motor_cap"], material="PETG", print_=(1.6, 1.0), explode=(12, 0, 150),
     note="PETG bayonet puck, M5 x 16 countersunk into the captive nut in the tilt block, 2 x 3 mm pins stop it turning; "
          "spring ball (3 mm) for the locked positions")

# The holder (the rover's cradle, grown into a full frame): a cradle = bottom cup + two side rails with lips over
# the screen edge and a back plate, open at the top; the phone slides in from the top.  The top cap plugs into
# the open end and snaps shut with two buckle latches, one in each rail, like the side-release buckle of a
# school-bag strap: a flat PETG prong hangs from the cap down a channel in the rail; its tooth snaps out through
# a window in the rail's outer wall, flush with it.  The tooth's top face is square, so pulling on the cap (the
# phone's weight with the head upside down, a knock) only loads the tooth against the window's top edge: it
# cannot open.  Press both side pads in (1.4 mm) and the teeth clear the windows: the cap lifts off.
def _edges_at_x(shape, x, tol=1e-4):
    return [e for e in shape.Edges if abs(e.BoundBox.XMin - x) < tol and abs(e.BoundBox.XMax - x) < tol]


def _slab(x0, x1, w, h, r, grow=0.0):
    b = rbox(x0, x1, YC - w / 2 - grow, YC + w / 2 + grow, -h / 2 - grow, h / 2 + grow, r + grow, "x")
    return soften(b, min(1.2, (x1 - x0) / 5.0))


def _phone_solid(x0, x1, grow=0.0):                   # what sits in the chamber (phone + cover)
    return _slab(x0, x1, pw, ph, RP, grow)


def _prism_yz(pts, x0, x1):                           # polygon in the yz plane extruded along x
    w = Part.makePolygon([V(x0, y, z) for y, z in pts] + [V(x0, pts[0][0], pts[0][1])])
    return Part.Face(w).extrude(V(x1 - x0, 0, 0))


env = rbox(XCO, XF, -CY, CY, CZB, CZT, RP + CW * 0.6, "x")
for x_, r_ in ((XCO, 1.6), (XF, 1.0)):
    try:
        env = env.makeFillet(r_, _edges_at_x(env, x_))
    except Exception as e_:
        print("holder edge round %.1f at x %.1f failed: %s" % (r_, x_, e_))
li = P["holder_lip_in"]
win = rbox(XB + pt - 0.6, XF + 1.0, YC - pw / 2 + li, YC + pw / 2 - li, -ph / 2 + li, ph / 2 - li, max(RP - li, 2.0), "x")
bump_c = (PH0 / 2 - 16.0, YC + PW0 / 2 - 16.0)     # rear camera module centre (z, y), from the back: top-left
CR_ = 2.0 if COVER else 0.0                        # the cover's raised ring around the camera module
cam_win = rbox(XCO - 1.0, XB + 0.3, -pw / 2 + 4.5, min(bump_c[1] + 15.5 + CR_, pw / 2 - 0.4), P["holder_back_top"],
               min(bump_c[0] + 15.5 + CR_, ph / 2 - 0.4), 6.0, "x")   # clears the camera bump (and the cover's ring)
xm = XPB + PT0 / 2.0                               # side-button line (mid thickness of the phone)
def side_slot(y_side, zc, length, depth=3.4):      # rounded slot through the rail
    y0, y1 = (pw / 2 - 0.6, CY + 1.0) if y_side > 0 else (-CY - 1.0, -pw / 2 + 0.6)
    return rbox(xm - depth / 2, xm + depth / 2, y0, y1, zc - length / 2, zc + length / 2, depth / 2 - 0.01, "y")
BG_ = 2.0 if COVER else 0.0                        # the cover's button covers are longer than the buttons
buttons = [side_slot(1, PH0 / 2 - 27.0, 8.0 + BG_, 3.4 + BG_ / 2), side_slot(1, PH0 / 2 - 41.0, 13.0 + BG_, 3.4 + BG_ / 2),
           side_slot(1, PH0 / 2 - 56.0, 13.0 + BG_, 3.4 + BG_ / 2),                                              # mute, vol + / -
           side_slot(-1, PH0 / 2 - 46.0, 19.0 + BG_, 3.4 + BG_ / 2)]                                             # side button
PW_ = 3.6 if COVER else 2.9                        # Lightning: with a cover the plug's body has to pass the holder too
port = rbox(xm - PW_, xm + PW_, -PW_ - 3.6, PW_ + 3.6, CZB - 1.0, -ph / 2 + 1.0, PW_ - 0.01, "z")
grille = [cyl(0.9, CE + 2.0, (xm, sy * (14.0 + 2.6 * k), CZB - 1.0), (0, 0, 1)) for sy in (-1, 1) for k in range(4)]
SR_, SL_, SD_ = P["socket_r"], P["socket_lip_r"], P["socket_depth"]
socket = fuse([cyl(SL_, SD_ + 0.2, (XCO - 0.2, 0, 0), (1, 0, 0)), cyl(SR_, SD_ - P["socket_lip_t"], (XL0, 0, 0), (1, 0, 0))] +
              [rot_x(box(XCO - 0.2, XL0 + 0.05, -4.6, 4.6, 0.0, SR_), 45.0 + 90.0 * k) for k in range(4)])
dimples = [Part.makeSphere(1.0, V(XL1 + 0.15, 9.5 * math.sin(math.radians(a_)), 9.5 * math.cos(math.radians(a_))))
           for a_ in (0, 90, 180, 270)]
frame = cut(env, [_phone_solid(XB - 0.05, XB + pt + P["chamber_clear_front"], P["chamber_clear"]), win, cam_win, port, socket] +
            buttons + grille + dimples)
CHAMBER = (round(ph + 2 * P["chamber_clear"], 2), round(pw + 2 * P["chamber_clear"], 2), round(pt + P["chamber_clear_front"] + 0.05, 2))

# buckle latches (one per rail, mirrored): the prong runs down a channel in the rail's back corner (behind the phone,
# clear of the button openings) to a ~10 x 10 mm press pad that sits in a window in the rail's outer wall, flush.
# The pad travels down a shallow slot inside the outer wall while the cap is pushed home (its ramp pushes it in),
# then springs out into the window.
LT, LG, LL = P["latch_t"], P["latch_gap"], P["latch_len"]
XL_0, XL_1 = XB - 3.4, XB - 0.8                    # prong (behind the phone back plane)
XP0, XP1 = XCO + 1.2, XB + pt - 1.2                # press pad width
ZW0 = ZCAP + P["latch_win_z"]; ZW1 = ZW0 + P["latch_win"]
WO = 1.4                                           # rail outer wall
PI = 1.5                                           # pad travel inward when pressed
PAD_IN = 0.3                                       # pad reaches this far inside the outer wall (rides in the slot)
channels, windows, prongs = [], [], []
for sy in (-1, 1):
    yo = CY - WO                                   # inside face of the outer wall
    channels.append(box(XL_0 - 0.2, XL_1 + 0.2, *sorted((sy * (yo - LT - LG), sy * yo)), ZCAP - LL - 1.0, ZCAP + 0.01))
    channels.append(box(XP0 - 0.3, XP1 + 0.3, *sorted((sy * (yo - PAD_IN - PI - 0.2), sy * yo)), ZW0 - 0.5, ZCAP + 0.01))   # pad travel slot
    windows.append(box(XP0 - 0.3, XP1 + 0.3, *sorted((sy * (yo - 0.01), sy * (CY + 1.0))), ZW0, ZW1))
    prong = box(XL_0, XL_1, *sorted((sy * (yo - LT), sy * yo)), ZW0 + 0.4, ZCAP + 0.5)
    # pad = tooth: square top face (holds against the window's top edge), ramp underneath, outer face flush
    ty = [sy * (yo - PAD_IN), sy * (CY - 0.05)]
    pad = _prism_yz([(ty[0], ZW0 + 0.4), (ty[1], ZW0 + 3.0), (ty[1], ZW1 - 0.3), (ty[0], ZW1 - 0.3)], XP0, XP1)
    grip = [box(XP0 + 1.0, XP1 - 1.0, *sorted((sy * (CY - 0.45), sy * (CY + 0.5))), ZW0 + 4.4 + 1.6 * k, ZW0 + 5.0 + 1.6 * k)
            for k in range(3)]                                                       # three grooves: the thumb pad
    prongs.append(cut(prong.fuse(pad), grip))
above = box(XCO - 5, XF + 5, -CY - 5, CY + 5, ZCAP, CZT + 5)
below = box(XCO - 5, XF + 5, -CY - 5, CY + 5, CZB - 5, ZCAP)
cradle = cut(frame.common(below), channels + windows)
cap = fuse([frame.common(above)] + prongs)
# latch proof (canonical builds): pulled outward along the slide-out direction, the closed cap is blocked by the pads;
# with both pads pressed in (prongs bent inward by PI) the cap slides all the way out.  Volumes in mm^3.
LATCH_CHECK = None
if not PREVIEW:
    def _overlap(a_, b_):
        try:
            return a_.common(b_).Volume
        except Exception:
            return -1.0
    cap_body = frame.common(above)
    pull = cap_body.fuse(prongs[0]).fuse(prongs[1]); pull.translate(V(0, 0, 0.8))
    blocked = _overlap(pull, cradle)
    pressed = []
    for k_, sy in enumerate((-1, 1)):
        q_ = prongs[k_].copy(); q_.translate(V(0, -sy * (PI - 0.05), 0)); pressed.append(q_)
    free = 0.0
    for dz in [0.8] + [4.0 * i for i in range(1, int((LL + 6) / 4.0) + 1)]:
        moved = [q_.copy() for q_ in pressed]
        for q_ in moved:
            q_.translate(V(0, 0, dz))
        free = max(free, max(_overlap(q_, cradle) for q_ in moved))
    LATCH_CHECK = dict(pulled_overlap_mm3=round(blocked, 1), pressed_max_overlap_mm3=round(free, 2),
                       holds=blocked > 5.0, releases=0.0 <= free < 0.5)
    print("latch: pulled 0.8 mm without pressing -> %.1f mm^3 blocked (%s); both pads pressed -> max overlap %.2f mm^3 over the "
          "whole slide-out (%s)" % (blocked, "holds" if LATCH_CHECK["holds"] else "DOES NOT HOLD", free,
                                    "releases" if LATCH_CHECK["releases"] else "DOES NOT RELEASE"))
CASE_COL = C["ember"]                               # the rover's cradle colour
hadd("holder_cradle", "neck_tilt", cradle, CASE_COL, roll=True, material="PETG", print_=(1.2, 0.35), explode=(70, 0, 130),
     note="PETG cradle (bottom cup, side rails with lips, back plate with the bayonet socket); the phone slides in from the top. "
          "Print on its back, 3 perimeters")
hadd("holder_cap", "neck_tilt", cap, CASE_COL, roll=True, material="PETG", print_=(1.2, 1.0), explode=(70, 0, 200),
     note="PETG top cap with two buckle prongs (1.6 mm, print the cap upside down so the prongs stand up, 100 % infill). "
          "Push in until both teeth click; press both side pads to release")

# the phone (portrait in H, screen toward +x), in its cover
phone = _slab(XPB, XPB + PT0, PW0, PH0, RP0)
screen = rbox(XPB + PT0 - 0.05, XPB + PT0 + 0.15, YC - PW0 / 2 + 1.6, YC + PW0 / 2 - 1.6, -PH0 / 2 + 1.6, PH0 / 2 - 1.6, 9.0, "x")
bump = rbox(XPB - 1.6, XPB, bump_c[1] - 14.5, bump_c[1] + 14.5, bump_c[0] - 14.5, bump_c[0] + 14.5, 5.0, "x")
lenses = fuse([cyl(5.6, 1.4, (XPB - 1.6, bump_c[1] - 6.8 * k, bump_c[0] + 6.8 * k), (-1, 0, 0)) for k in (-1, 1)])
PHN = "iPhone 13 %gx%gx%g, %g g" % (PH0, PW0, PT0, P["phone_mass"]) if PHONE == PHONE_DEFAULT else "phone %gx%gx%g, %g g" % (PH0, PW0, PT0, P["phone_mass"])
hadd("iphone13", "neck_tilt", phone, C["phone"], roll=True, mass=P["phone_mass"] - 6.0, material="phone", explode=(60, 0, 150), note=PHN)
hadd("iphone13_screen", "neck_tilt", screen, C["screen"], roll=True, mass=4.0, material="glass", explode=(60, 0, 150))
hadd("iphone13_cam_bump", "neck_tilt", bump.fuse(lenses), "#33363C", roll=True, mass=2.0, material="glass", explode=(60, 0, 150))
if COVER:   # the user's own cover (not printed): outside = what the chamber holds; open over the screen and the cameras
    cov = cut(_phone_solid(XB, XB + pt), [_slab(XPB - 0.02, XPB + PT0 + 0.02, PW0, PH0, RP0, 0.02),
                                          _slab(XPB + PT0 - 0.5, XB + pt + 1.0, PW0 - 2.4, PH0 - 2.4, max(RP0 - 1.2, 2.0)),
                                          rbox(XB - 1.0, XPB + 0.5, bump_c[1] - 15.5, bump_c[1] + 15.5, bump_c[0] - 15.5, bump_c[0] + 15.5, 6.0, "x")])
    hadd("phone_cover", "neck_tilt", cov, "#4A4E57", roll=True, mass=P["cover_mass"], material="TPU", explode=(60, 0, 150),
         note="the phone's own cover, %gx%gx%g mm outside, %g g: stays on in the holder and absorbs the knocks (not a printed part)"
              % (ph, pw, pt, P["cover_mass"]))
# Flamy's face on the screen (render only; drawn upright in either orientation)
if LANDSCAPE:
    eyes = fuse([rbox(XPB + PT0 + 0.12, XPB + PT0 + 0.32, s * 24 - 7, s * 24 + 7, -YC - 9, -YC + 13, 6.0, "x") for s in (-1, 1)])
else:
    eyes = fuse([rbox(XPB + PT0 + 0.12, XPB + PT0 + 0.32, YC + s * 15 - 6, YC + s * 15 + 6, 14, 34, 5.5, "x") for s in (-1, 1)])
eyes.translate(V(0, 0, ZR))
hadd("face_eyes", "neck_tilt", eyes, C["eye"], mass=0.0, render_only=True, explode=(60, 0, 150))

# head mass properties in the local frames (neutral pose), then place everything in the body frame
RHO = {"TPU": P["tpu_density"], "PETG": P["petg_density"]}


def _roll(shape, roll):
    s = shape.copy()
    if roll and LANDSCAPE:
        s.rotate(V(0, 0, 0), V(1, 0, 0), -90.0)
    if roll:
        s.translate(V(0, 0, ZR))
    return s


def _mass(shape, kw):
    if kw.get("render_only"):
        return 0.0
    if kw.get("mass") is not None:
        return kw["mass"]
    return printed_mass(shape, RHO.get(kw.get("material", "PLA"), P["pla_density"]), *(kw.get("print_") or (None, None)))


tilt_m = 0.0; tilt_mc = [0.0, 0.0, 0.0]; pan_m = 0.0; pan_mc = [0.0, 0.0, 0.0]
for name, sub, roll, shp, col, kw in HEAD:
    m_ = _mass(shp, kw)
    if m_ <= 0:
        continue
    c_ = gprops(_roll(shp, roll))[1]
    if sub == "neck_tilt":
        tilt_m += m_; tilt_mc = [tilt_mc[i] + m_ * c_[i] for i in range(3)]
        c_ = [c_[0], c_[1], c_[2] + MAST_H]
    pan_m += m_; pan_mc = [pan_mc[i] + m_ * c_[i] for i in range(3)]
TILT_COM = [v / tilt_m for v in tilt_mc]             # H frame
PAN_COM = [v / pan_m for v in pan_mc]                # PN frame (everything that pans, tilt link included)
for name, sub, roll, shp, col, kw in HEAD:
    add(name, "base_link", place(shp, sub, roll), col, sub=sub, **kw)

# reference points
PHONE_C = place_pt((XPB + PT0 / 2.0, YC, 0.0), "neck_tilt", True)
REAR_CAM = place_pt((XPB - 1.6, bump_c[1] + 6.8, bump_c[0] + 6.8), "neck_tilt", True)
FRONT_CAM = place_pt((XPB + PT0, YC - 8.0, PH0 / 2 - 5.5), "neck_tilt", True)
CASE_C = place_pt(((XCO + XF) / 2.0, 0.0, (CZT + CZB) / 2.0), "neck_tilt", True)
CASE_HALF = [(XF - XCO) / 2.0, CY, (CZT - CZB) / 2.0]   # in the tilt frame (portrait)
if LANDSCAPE:                                           # turned 90 deg on the bayonet: width and height swap
    CASE_HALF = [CASE_HALF[0], CASE_HALF[2], CASE_HALF[1]]
TILT_AXIS = (NECK_X, 0.0, Z_PN + MAST_H)
P["phone_z"] = Z_PN + MAST_H + ZR                     # axle -> phone centre at the neutral pose
P["phone_x"] = NECK_X + XPB + PT0 / 2.0
# geometry checks that the layout relies on
L_MAX_DOWN = (XCO * math.cos(math.radians(P["tilt_down_deg"])) - (MFX + 2.0)) / math.sin(math.radians(P["tilt_down_deg"]))
if -(CZB + ZR) > L_MAX_DOWN and not LANDSCAPE:
    print("WARNING: the case bottom (%.0f mm below the tilt axis) touches the mast at full tilt-down; limit tilt-down or use landscape" % -(CZB + ZR))

# --- wiring (lumped): motor leads, battery leads, I2C
wires = fuse([cyl(2.2, 60, (-14, sy * 6, -10), (0, 0, 1)) for sy in (-1, 1)] + [cyl(2.0, z4 - z2t - 2.0, (0, -36, z2t), (0, 0, 1))])
add("wiring_harness", "base_link", wires, "#2C2C2E", mass=25.0, material="Cu/PVC", explode=(0, 0, 20))
add("fasteners_misc", "base_link", Part.makeSphere(4.0, V(0, 0, 60)), C["metal"], mass=18.0, material="steel",
    render_only=False, note="M3 screws/nuts, lumped near the stack centre")
nl = cyl(1.5, MAST_H - 20.0, (MFX - MAST_D / 2, 0, 6.0), (0, 0, 1))
add("neck_servo_leads", "base_link", place(nl, "neck_pan"), "#2C2C2E", mass=6.0, material="Cu/PVC", explode=(-30, 0, 135),
    sub="neck_pan", note="tilt servo lead down the mast window, 60 mm free loop to the deck window for +-90 deg pan")

# =========================================================================== REAR KICKSTAND + FRONT BUMPER
# A short parking leg on an MG90S micro servo.  The servo sits in a PETG bracket that reaches out behind the chassis,
# output axis along y at STAND_P, case upright (long side along z, shaft at the lower end).  The leg is a fork: the
# +y arm sits on the servo's single-arm horn, the -y arm turns on an M3 screw coaxial with the spline.
# Stowed (q = 0) the leg points up, flat behind the stack.  q > 0 swings it back and down (joint axis -y) until
# the two arms meet the STOP BAR of the bracket at q = stand_max_deg.  There the leg points stand_stop_deg behind
# the body's own -z; with the body leaning back stand_park_deg onto the foot the leg stands stand_over_deg PAST
# vertical, the floor pushes the foot forward and the arms into the stop bar: the bracket carries the body, the servo
# only keeps the leg there.  The stand link frame is the pivot; shapes are built in the body frame at q = 0.
SPX, SPZ = P["stand_px"], P["stand_pz"]
STAND_P = (SPX, 0.0, SPZ)
AW, AT, AY = P["stand_arm_w"], P["stand_arm_t"], P["stand_arm_y"]
FT = (P["stand_foot_x"], P["stand_foot_z"])
SL = P["stand_leg"]
B_STOW, B_STOP = math.radians(P["stand_stow_deg"]), math.radians(P["stand_stop_deg"])
SY0 = 7.0                                              # y of the servo's tab seat: centres the fork on the body


def leg_pt(r, beta, off=0.0):
    """Point r along the leg pointing beta behind body -z, `off` towards its leading (front) edge."""
    return (SPX - r * math.sin(beta) + off * math.cos(beta), SPZ - r * math.cos(beta) - off * math.sin(beta))


# --- servo: MG90S, spline towards +y, long side of the case up (16.9 mm above the shaft, 5.9 below)
st_body, st_spl = mg90s()
for shp in (st_body, st_spl):
    shp.rotate(V(0, 0, 0), V(0, 0, 1), 90.0)
    shp.rotate(V(0, 0, 0), V(1, 0, 0), -90.0)
    shp.translate(V(SPX, SY0, SPZ))
add("stand_servo", "base_link", st_body, C["servo_blue"], mass=P["stand_servo_mass"] - 0.8, material="servo", explode=(-60, 30, 0),
    note="MG90S, 1.8 kgf.cm @4.8 V / 2.2 @6 V (0.216 N m), 0.1 s/60 deg; case through the bracket window, 2 self-tapping screws through the tabs")
add("stand_servo_spline", "base_link", st_spl, C["brass"], mass=0.8, material="brass", explode=(-60, 30, 0))
# --- bracket (PETG): tab cheek (window for the case, 2 pilot holes for the tab screws), idler cheek (M3 insert on
#     the servo axis), rear web, the stop bar under the servo, and the plate that screws it to the robot
STOP_R, STOP_BAR_R = 16.0, 3.0
stop_c = leg_pt(STOP_R, B_STOP, AW / 2.0 + STOP_BAR_R)   # the arms' leading edges meet the bar at the stop angle
if TT:      # hangs under the electronics deck: plate against the deck underside, 2 x M3 beside the cable slot
    cheek_pts = [(-22.0, z2 - 4.0), (-56.0, z2 - 4.0), (-61.0, z2 - 9.0), (-61.0, 19.0), (-50.0, 11.0), (-42.0, 11.0), (-22.0, z2 - 12.0)]
    fix = box(-38.0, -22.0, -33.0, 33.0, z2 - 4.0, z2)
    fix = cut(fix, [slot_z(-30, 0, z2 - 5, 6, 41, 9, "y")] + [cyl(1.7, 6, (-31.0, y, z2 - 5), (0, 0, 1)) for y in STAND_FIX_Y])
    web = box(-61.0, -59.5, SY0 - 20.9, SY0, 19.0, z2 - 9.0)
    fix_note = "hangs under the electronics deck: 2 x M3 x 10 + nuts beside the cable slot"
else:       # stands on the bottom deck between the motors and passes through the gap in the rear lip
    cheek_pts = [(-18.0, d1t), (-38.5, d1t), (-50.0, 0.0), (-61.0, 4.0), (-61.0, 38.0), (-56.0, 43.5), (-40.0, 43.5), (-18.0, d1t + 5.0)]
    fix = box(-36.0, -18.0, -16.0, 16.0, d1t, d1t + 5.0)
    fix = cut(fix, [cyl(2.0, 7, (-27.0, y, d1t - 1), (0, 0, 1)) for y in STAND_FIX_Y])
    web = box(-61.0, -59.5, SY0 - 20.9, SY0, 4.0, 38.0)
    fix_note = "stands on the bottom deck between the motors: 2 x M3 x 8 from below into M3 heat-set inserts"
BRK_Z = (web.BoundBox.ZMin, web.BoundBox.ZMax + 5.0)      # height of the part of the bracket that sticks out behind the stack
# stow rest: a finger on each cheek that the TPU foot pad sits against when the leg is stowed.  A backward fall lands
# on that pad first; the fingers pass the knock to the bracket so it never reaches the servo's gears.
rest_x = FT[0] + P["stand_foot_r"] + 0.3
ct = max(z_ for _, z_ in cheek_pts)                      # top of the cheeks
finger_pts = [(rest_x, FT[1] + 4.0), (rest_x, FT[1] - 6.0), (rest_x + 2.0, FT[1] - 8.0), (rest_x + 2.0, ct - 1.0),
              (rest_x + 14.0, ct - 1.0), (rest_x + 8.0, FT[1] + 4.0)]
cheek_p = prism_xz(cheek_pts, SY0 - 5.0, SY0).fuse(prism_xz(finger_pts, SY0 - 5.0, SY0))
cheek_p = cut(cheek_p, [box(SPX - 6.3, SPX + 6.3, SY0 - 6.0, SY0 + 1.0, SPZ - 6.1, SPZ + 17.1)] +
              [cyl(0.85, 7, (SPX, SY0 - 6.0, SPZ + dz), (0, 1, 0)) for dz in (-8.4, 19.4)])
cheek_m = prism_xz(cheek_pts, SY0 - 20.9, SY0 - 16.9).fuse(prism_xz(finger_pts, SY0 - 20.9, SY0 - 16.9))
cheek_m = cheek_m.cut(cyl(2.0, 6, (SPX, SY0 - 21.9, SPZ), (0, 1, 0)))
stop_bar = cyl(STOP_BAR_R, 2 * (AY + AT), (stop_c[0], -AY - AT, stop_c[1]), (0, 1, 0))
brk = soften(fuse([cheek_p, cheek_m, web, fix, stop_bar]), 0.4)
add("stand_bracket", "base_link", brk, C["body2"], material="PETG", explode=(-45, 0, 0), print_=(1.6, 0.5),
    note="PETG servo bracket with the leg's hard stop (the bar under the servo) and the stow rest (two fingers the foot pad sits against); " + fix_note +
         "; M3 heat-set insert in the -y cheek for the idler screw; print on the -y cheek, 4 perimeters")
pin = cyl(1.5, 14.0, (SPX, -AY - AT, SPZ), (0, 1, 0)).fuse(cyl(2.8, 1.8, (SPX, -AY - AT - 1.8, SPZ), (0, 1, 0)))
add("stand_idler_pin", "base_link", pin, C["metal"], mass=1.2, material="steel", explode=(-45, -25, 0),
    note="M3 x 14 = idler axis, coaxial with the servo spline, into the insert in the -y cheek")
clip = cyl(4.0, 3.8, (SPX, -AY + 0.1, SPZ), (0, 1, 0)).cut(cyl(1.7, 6, (SPX, -AY - 1, SPZ), (0, 1, 0)))
clip = clip.cut(box(SPX - 1.6, SPX + 1.6, -AY - 1, -AY + 5, SPZ, SPZ + 6))
add("stand_spacer_clip", "base_link", clip, C["body2"], material="PETG", explode=(-45, -12, 0), print_=(1.2, 1.0),
    note="C-clip spacer, snaps over the idler screw between the cheek and the -y arm once the leg is on the horn "
         "(the gap is what lets the fork slide onto the spline)")
# --- servo supply: the 6 V buck on the top deck's left strip feeds the three MG90S (stand + neck pan + neck tilt):
#     3 x 0.7 A stall = 2.1 A, so a 3 A module is enough (it was sized >= 4 A for the DS3218MG the stand had before)
zs = z4t                                               # on the top deck's left strip, next to the neck (short servo leads)
sb = rbox(-12.0, 21.0, 38.5, 58.5, zs + 4.0, zs + 5.6, 1.0, "z")
add("servo_buck_pcb", "base_link", sb, C["pcb_blue"], mass=7.0, material="FR4", explode=(0, 0, 90),
    note="6.0 V >= 3 A step-down (LM2596 / MP1584 / XL4015 module) for the three MG90S servos: stand + neck pan + neck tilt")
add("servo_buck_parts", "base_link", fuse([box(-4, 8, 42.5, 54.5, zs + 5.6, zs + 12.0), cyl(3.5, 9, (14, 48.5, zs + 5.6), (0, 0, 1))]),
    "#202022", mass=5.0, material="ferrite", explode=(0, 0, 90))
add("servo_buck_spacers", "base_link", fuse([cyl(1.6, 4, (x, y, zs), (0, 0, 1)) for x in (-9.0, 18.0) for y in (41.5, 55.5)]),
    C["metal"], mass=0.5, material="nylon", explode=(0, 0, 85))
# servo lead: out of the top of the case, forward between the cheeks, up through the electronics-deck cable slot
lz = z2 - (7.0 if TT else 3.0)
lead = fuse([cyl(1.4, lz - (SPZ + 15.0), (SPX + 2.0, -3.0, SPZ + 15.0), (0, 0, 1)),
             cyl(1.4, -30.0 - (SPX + 2.0), (SPX + 2.0, -3.0, lz), (1, 0, 0)),
             cyl(1.4, z2t + 6.0 - lz, (-30.0, -3.0, lz), (0, 0, 1))])
add("stand_servo_lead", "base_link", lead, "#2C2C2E", mass=3.0, material="Cu/PVC", explode=(-30, 0, 20),
    note="MG90S lead (25 cm): signal to the ESP32, power to the 6 V servo buck")

# --- the leg (stand link): two PETG arms joined by a brace and the foot bar with a TPU pad
legs = []
for s in (1, -1):
    y0, y1 = (AY, AY + AT) if s > 0 else (-AY - AT, -AY)
    arm = fuse([cyl(6.5, AT, (SPX, y0, SPZ), (0, 1, 0)), bar_xz((SPX, SPZ), FT, AW, y0, y1)])
    if s > 0:   # horn pocket, open towards the servo: hub + the single arm pointing down the leg; horn screw from outside
        arm = cut(arm, [cyl(4.1, 4.2, (SPX, AY - 0.1, SPZ), (0, 1, 0)),
                        bar_xz((SPX, SPZ), leg_pt(17.5, B_STOW), 5.6, AY - 0.1, AY + 4.1),
                        cyl(2.9, AT + 2, (SPX, AY - 1, SPZ), (0, 1, 0))])
    else:
        arm = arm.cut(cyl(1.6, AT + 2, (SPX, y0 - 1, SPZ), (0, 1, 0)))
    legs.append(arm)
BRACE_R = 31.0                                         # clears the bracket's rear corners as the leg swings round
bc = leg_pt(BRACE_R, B_STOW)
brace = bar_xz((bc[0], bc[1] - 0.01), (bc[0], bc[1] + 0.01), 7.0, -AY - 0.5, AY + 0.5)
foot_core = cyl(3.5, 2 * (AY + AT) + 2.0, (FT[0], -AY - AT - 1.0, FT[1]), (0, 1, 0))
leg = soften(fuse(legs + [brace, foot_core]), 0.5)
add("stand_leg", "stand", leg, C["ember"], material="PETG", explode=(-90, 0, 0), print_=(1.6, 0.5),
    note="PETG leg: 2 arms + brace + foot bar; the +y arm has the pocket for the MG90S single-arm horn; print flat, 4 perimeters")
pad = cyl(P["stand_foot_r"], 2 * AY - 1.0, (FT[0], -AY + 0.5, FT[1]), (0, 1, 0)).cut(
    cyl(3.6, 2 * AY + 2, (FT[0], -AY - 1, FT[1]), (0, 1, 0)))
add("stand_foot_pad", "stand", soften(pad, 1.0), C["rubber"], material="TPU", explode=(-110, 0, 0), print_=(1.2, 0.5),
    note="TPU 85A sleeve over the foot bar (grip on the floor, takes the knock when the body tips onto the leg)")
horn = cyl(3.9, 4.0, (SPX, SY0 + 10.7, SPZ), (0, 1, 0)).fuse(bar_xz((SPX, SPZ), leg_pt(16.0, B_STOW), 5.0, SY0 + 12.9, SY0 + 14.9))
add("stand_horn", "stand", horn, C["tt_white"], mass=0.5, material="POM", explode=(-75, 15, 0),
    note="single-arm horn from the MG90S bag, in the pocket of the +y arm; horn screw through the arm into the shaft")

# --- rear guard: a TPU-sleeved bar behind and above the top deck, on two raked PETG arms held by the top deck's two
#     rear standoff screws.  The short parking leg no longer reaches up the back, so without this a backward fall would roll over the
#     stowed foot onto the back of the phone holder.  With it the robot lies on the stowed foot pad and this bar.
#     The bar has to be well above the CoM for that and below the holder's sweep at pan +-90, tilt -30.
RGX = P["rear_guard_x"]; RGW = 2 * P["standoff_y"] + 8.0
RGZ = P["rear_guard_z"]                                 # bar height: it must sit well above the CoM or the body rolls over it
rg_arms = [fuse([cyl(5.5, 4.0, (-P["standoff_x"], sy * P["standoff_y"], z4t), (0, 0, 1)),
                 bar_xz((-P["standoff_x"] - 1.0, z4t + 3.0), (RGX, RGZ), 6.0, sy * P["standoff_y"] - 4.0, sy * P["standoff_y"] + 4.0)])
           for sy in (1, -1)]
rg_bar = cyl(3.5, RGW, (RGX, -RGW / 2, RGZ), (0, 1, 0))
rg = cut(fuse(rg_arms + [rg_bar]), [cyl(1.7, 12, (-P["standoff_x"], sy * P["standoff_y"], z4t - 1), (0, 0, 1)) for sy in (1, -1)] +
         [box(-bx - 2.0, bx, -PLATE_IN, PLATE_IN, z4t - 8.0, z4t)])          # flat on the deck
add("rear_guard_frame", "base_link", rg, C["body2"], material="PETG", explode=(-50, 0, 60), print_=(1.6, 0.5),
    note="PETG arms + bar; sits on the top deck under its two rear standoff screws (M3 x 12 instead of the short ones); print on its side")
rg_pad = cyl(P["bumper_r"], RGW - 20.0, (RGX, -RGW / 2 + 10.0, RGZ), (0, 1, 0)).cut(cyl(3.6, RGW, (RGX, -RGW / 2, RGZ), (0, 1, 0)))
add("rear_guard", "base_link", soften(rg_pad, 1.0), C["rubber"], material="TPU", explode=(-70, 0, 60), print_=(1.2, 0.4),
    note="TPU 95A sleeve on the rear guard bar; takes backward falls together with the stowed foot pad")

# --- front bumper: TPU nose bar ~65 mm ahead of the tires, ~100 mm above the floor, on two PETG struts screwed
#     (2 x M3 each) to the inner faces of the motor side plates.  Forward falls stop on nose + tires at ~47 deg
#     (beyond fall_angle_deg 40) with the CoM well behind the nose contact, so a topple from upright stays there
#     (MuJoCo: cad/stand_feasibility.py).  A nose near the wheel radius lets the body roll over it.
bxn, bzn, brn, bwn = P["bumper_x"], P["bumper_z"], P["bumper_r"], P["bumper_w"]
nose = cyl(brn, bwn, (bxn, -bwn / 2, bzn), (0, 1, 0))
nose = cut(nose, [cyl(3.6, bwn + 2, (bxn, -bwn / 2 - 1, bzn), (0, 1, 0))])
add("front_bumper", "base_link", soften(nose, 1.0), C["rubber"], material="TPU", explode=(60, 0, 0), print_=(1.2, 0.4),
    note="TPU 95A sleeve on the bumper bar; takes forward falls")
struts = []
for s_ in (1, -1):
    y0, y1 = (PLATE_IN - 5.5, PLATE_IN - 0.3) if s_ > 0 else (-PLATE_IN + 0.3, -PLATE_IN + 5.5)
    root = rbox(cx_ - 14.0, cx_, y0, y1, 13.0, 27.0, 3.0, "y")
    root = cut(root, [cyl(1.7, 8, (x, y0 - 1, 20.0), (0, 1, 0)) for x in (cx_ - 10.0, cx_ - 4.0)])
    struts.append(fuse([root, bar_xz((cx_ - 2.0, 20.0), (bxn, bzn), 11.0, y0, y1)]))
bar = cyl(3.5, bwn + 2.0, (bxn, -bwn / 2 - 1.0, bzn), (0, 1, 0))
yi = PLATE_IN - 5.5
add("bumper_frame", "base_link", soften(fuse(struts + [bar]), 0.6), C["body2"], material="PETG", explode=(60, 0, 0),
    print_=(1.2, 0.4), note="PETG struts + bar, screwed to the motor side plates")

# =========================================================================== WHEELS (wheel frame: centre at origin, axis y)
R = P["wheel_d"] / 2.0; W = P["wheel_w"]
r_hub = R - P["tire_t"]
tire = cyl(R, W, (0, -W / 2, 0), (0, 1, 0)).cut(cyl(r_hub - 0.01, W + 2, (0, -W / 2 - 1, 0), (0, 1, 0)))
try:
    tire = tire.makeFillet(P["tire_fillet"], [e for e in tire.Edges if e.Curve.TypeId == "Part::GeomCircle" and abs(e.Curve.Radius - R) < 1e-3])
except Exception:
    pass
# tread grooves
for k in range(24):
    a = 2 * math.pi * k / 24
    g = box(-0.8, 0.8, -W / 2 - 1, W / 2 + 1, R - 1.2, R + 1).rotate(V(0, 0, 0), V(0, 1, 0), math.degrees(a))
    tire = tire.cut(g)
if not TT:
    hub_w = 18.0
    hub = cyl(r_hub, hub_w, (0, -hub_w / 2, 0), (0, 1, 0))
    hub = hub.cut(cyl(r_hub - 3.5, hub_w - 6.0, (0, -hub_w / 2 + 3.0, 0), (0, 1, 0)).cut(cyl(11, hub_w, (0, -hub_w / 2, 0), (0, 1, 0))))
    for k in range(5):
        a = 2 * math.pi * k / 5 + math.pi / 10
        hole = cyl(9.5, hub_w + 2, (21.5 * math.cos(a), -hub_w / 2 - 1, 21.5 * math.sin(a)), (0, 1, 0))
        hub = hub.cut(hole)
    hub = hub.cut(cyl(2.55, hub_w + 2, (0, -hub_w / 2 - 1, 0), (0, 1, 0)))
    hub = soften(hub, 0.6)
    cap_w = cyl(9.0, 3.0, (0, hub_w / 2, 0), (0, 1, 0))
    coupler = cyl(6.0, 9.0, (0, -hub_w / 2 - 6.0, 0), (0, 1, 0))
    shaft = cyl(2.5, 10.0, (0, -hub_w / 2 - 12.0, 0), (0, 1, 0))
    WHEEL = [("tire", tire, C["tire"], None, "TPU"), ("hub", hub, C["ember"], None, "PLA"),
             ("hubcap", cap_w, C["motor_cap"], 2.0, "PLA"), ("coupler", coupler, C["metal"], 6.0, "Al"),
             ("shaft", shaft, C["metal"], 2.0, "steel")]
else:
    # bought 65 mm TT wheel: rubber tyre on a plastic rim whose hub boss (double-D socket) stands 3.5 mm proud
    # inboard and seats on the gearbox through the 14 mm hole in the plate.  Left wheel: inboard = -y.
    hp = P["tt_hub_proud"]
    rim = cyl(r_hub, W - 4.0, (0, -W / 2 + 2.0, 0), (0, 1, 0)).cut(cyl(r_hub - 3.0, W, (0, -W / 2, 0), (0, 1, 0)))
    web = cyl(r_hub - 2.0, 3.0, (0, -1.5, 0), (0, 1, 0))
    for k in range(4):
        a = 2 * math.pi * k / 4 + math.pi / 4
        web = web.cut(cyl(8.0, 6, (15.5 * math.cos(a), -3, 15.5 * math.sin(a)), (0, 1, 0)))
    boss = cyl(6.0, W / 2 + hp + 3.0, (0, -W / 2 - hp, 0), (0, 1, 0))
    dsock = cyl(P["tt_shaft_d"] / 2 + 0.05, P["tt_shaft_len"] + 0.5, (0, -W / 2 - hp - 0.1, 0), (0, 1, 0)).common(
        box(-3.5, 3.5, -W / 2 - hp - 1, 5, -P["tt_shaft_flat"] / 2 - 0.05, P["tt_shaft_flat"] / 2 + 0.05))
    hub = fuse([rim, web, boss]).cut(dsock)
    gap = WY - W / 2 - hp - PLATE_IN                      # gearbox face -> hub boss face
    shaft = cyl(P["tt_shaft_d"] / 2, P["tt_shaft_len"], (0, -(WY - PLATE_IN), 0), (0, 1, 0)).common(
        box(-3.5, 3.5, -WY, WY, -P["tt_shaft_flat"] / 2, P["tt_shaft_flat"] / 2))
    WHEEL = [("tire", tire, C["tire"], 21.0, "rubber"), ("hub", hub, C["tt_yellow"], 14.0, "ABS"),
             ("shaft", shaft, C["tt_white"], 1.0, "POM")]
for s, link in ((1, "left_wheel"), (-1, "right_wheel")):
    for nm, shp, col, m, mat in WHEEL:
        sh = shp.copy()
        if s < 0:  # mirror for the right wheel (outboard cap)
            sh = sh.mirror(V(0, 0, 0), V(0, 1, 0))
        add(f"{link}_{nm}", link, sh, col, mass=m, material=mat, explode=(0, s * 70, 0))

# =========================================================================== mass properties
LINK_ORIGIN = {"base_link": (0.0, 0.0, 0.0), "left_wheel": (0.0, WY, 0.0), "right_wheel": (0.0, -WY, 0.0), "stand": STAND_P}
for p in PARTS:
    if p["mass"] is None:
        rho = RHO.get(p["material"], P["pla_density"])
        p["mass"] = printed_mass(p["shape"], rho, *(p["print_"] or (None, None)))
    if p["render_only"]:
        p["mass"] = 0.0


def link_props(link):
    return props_of([p for p in PARTS if p["link"] == link and p["mass"] > 0], LINK_ORIGIN[link])


def props_of(ps, o):
    """Mass (kg), CoM (m, relative to origin o in mm) and inertia about the CoM (kg m^2) of a set of parts."""
    m = sum(p["mass"] for p in ps)
    G = {p["name"]: gprops(p["shape"]) for p in ps}
    com = [sum(p["mass"] * G[p["name"]][1][i] for p in ps) / m for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p in ps:
        Vv, c, Ic, _ = G[p["name"]]; k = p["mass"] / Vv           # g/mm^3 -> g mm^2 inertia
        d = [c[0] - com[0], c[1] - com[1], c[2] - com[2]]
        d2 = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += k * Ic[i][j] + p["mass"] * ((d2 if i == j else 0.0) - d[i] * d[j])
    com_link = [com[i] - o[i] for i in range(3)]
    # SI: kg, m, kg m^2
    I_si = [[I[i][j] * 1e-9 for j in range(3)] for i in range(3)]
    return dict(mass_kg=m / 1000.0, com_m=[c / 1000.0 for c in com_link],
                inertia_kg_m2=dict(ixx=I_si[0][0], iyy=I_si[1][1], izz=I_si[2][2],
                                   ixy=I_si[0][1], ixz=I_si[0][2], iyz=I_si[1][2]))


# the wheel shapes are built in the wheel frame (centre at origin); shift right/left for the assembly.
# the stand shapes are built in the body frame (stowed); their link frame is the pivot.
for p in PARTS:
    if p["link"] == "stand":
        p["shape_link"] = p["shape"].copy(); p["shape_link"].translate(V(*[-c for c in STAND_P]))
    elif p["link"] in ("left_wheel", "right_wheel"):
        o = LINK_ORIGIN[p["link"]]
        p["shape_link"] = p["shape"].copy()
        p["shape"] = p["shape"].copy(); p["shape"].translate(V(*o))
    else:
        p["shape_link"] = p["shape"]

links = {l: link_props(l) for l in LINK_ORIGIN}
# The head as two moving bodies for the simulator and the URDF (valid at the neutral pose = every canonical build):
# base_only = base_link without the parts that pan / tilt; neck_pan turns about z at PAN_O; neck_tilt (child of
# neck_pan) nods about -y at TILT_AXIS.  links["base_link"] above stays the whole upper body with the head rigid.
PAN_O = (NECK_X, 0.0, Z_PN)
_body = [p for p in PARTS if p["link"] == "base_link" and p["mass"] > 0]
NECK_LINKS = dict(
    base_only=props_of([p for p in _body if p["sub"] not in ("neck_pan", "neck_tilt")], (0.0, 0.0, 0.0)),
    neck_pan=props_of([p for p in _body if p["sub"] == "neck_pan"], PAN_O),
    neck_tilt=props_of([p for p in _body if p["sub"] == "neck_tilt"], TILT_AXIS),
)
for wl in ("left_wheel", "right_wheel"):   # stepper rotor spins with the wheel
    links[wl]["inertia_kg_m2"]["iyy"] += P["rotor_inertia"]
    links[wl]["rotor_inertia_included_kg_m2"] = P["rotor_inertia"]

M = sum(l["mass_kg"] for l in links.values())
com_tot = [sum(links[l]["mass_kg"] * (links[l]["com_m"][i] + LINK_ORIGIN[l][i] / 1000.0) for l in links) / M for i in range(3)]
b = links["base_link"]
Iyy_axle = b["inertia_kg_m2"]["iyy"] + b["mass_kg"] * (b["com_m"][0] ** 2 + b["com_m"][2] ** 2)
st = links["stand"]
st_c = [st["com_m"][i] + STAND_P[i] / 1000.0 for i in range(3)]          # stowed, body frame
Iyy_axle_body = Iyy_axle + st["inertia_kg_m2"]["iyy"] + st["mass_kg"] * (st_c[0] ** 2 + st_c[2] ** 2)
m_body = b["mass_kg"] + st["mass_kg"]
c_body = [(b["mass_kg"] * b["com_m"][i] + st["mass_kg"] * st_c[i]) / m_body for i in range(3)]


STAND_STALL_6V = 2.2 * 0.0980665                        # MG90S: 2.2 kgf.cm at 6 V, 1.8 at 4.8 V
STAND_HOLD_LIMIT = STAND_STALL_6V / 3.0                 # what a hobby servo holds all day without cooking: a third of stall


def stand_park():
    """The parked pose on flat ground (wheels free to roll, foot pad on the floor, leg on the hard stop) and what the
    servo and the stop carry there.  Angles: lean = body axis back from vertical; q = stand joint; gamma = leg
    from the world vertical, + = foot behind the servo axis (the floor then folds the leg and the servo has to
    hold it), - = foot ahead of the axis (the floor pushes the leg into the stop)."""
    Pp = (STAND_P[0], STAND_P[2]); rf = P["stand_foot_r"]; Rw = P["wheel_d"] / 2.0
    cb = (c_body[0] * 1000.0, c_body[2] * 1000.0)
    g_ = 9.81

    def foot(q):  # body-frame foot centre at stand angle q (rad)
        return leg_pt(SL, B_STOW - q)

    def world(pt, phi):  # body (x, z) -> world (X, Z) for a body leaning back by phi, axle at Z = Rw
        return (pt[0] * math.cos(phi) - pt[1] * math.sin(phi), Rw + pt[0] * math.sin(phi) + pt[1] * math.cos(phi))

    def lean_of_q(q):   # lean at which the foot of a leg held at q touches the floor (None: it never does)
        f = foot(q)
        gf = lambda ph: world(f, ph)[1] - rf
        lo, hi = 0.0, math.radians(89.99)
        if gf(lo) * gf(hi) > 0:
            return None
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if gf(lo) * gf(mid) <= 0:
                hi = mid
            else:
                lo = mid
        return 0.5 * (lo + hi)

    def pose(q):
        ph = lean_of_q(q)
        if ph is None:
            return None
        Xf = world(foot(q), ph)[0]; Xp = world(Pp, ph)[0]; Xc, Zc = world(cb, ph)
        F = m_body * g_ * Xc / Xf                               # floor force on the foot, N (moments about the wheel contact)
        tau = F * (Xp - Xf) / 1000.0                            # N m about the servo axis; + folds the leg (servo holds), - into the stop
        return dict(q_deg=round(math.degrees(q), 2), lean_deg=round(math.degrees(ph), 3),
                    gamma_deg=round(math.degrees(B_STOW - q - ph), 2), foot_x_mm=round(Xf, 1), axis_x_mm=round(Xp, 1),
                    com_x_mm=round(Xc, 1), com_z_mm=round(Zc, 1), foot_force_n=round(F, 2), torque_about_axis_nm=round(tau, 4))

    qmax = math.radians(P["stand_max_deg"])
    park = pose(qmax)
    # the same body weight on a leg that has NOT reached the stop (a stop printed out of place, a leg caught on a
    # cable, a servo that is still travelling): what the servo would have to hold
    short = [pose(qmax - math.radians(k)) for k in (0, 3, 6, 9, 12, 15, 20, 25, 30, 40)]
    short = [r for r in short if r is not None]
    # swinging the leg down with the body upright / leaning: lowest the foot gets (it must not reach the floor)
    def clear(lean_deg):
        ph = math.radians(lean_deg)
        return min(world(foot(qmax * k / 200.0), ph)[1] - rf for k in range(201))
    lm, lc = st["mass_kg"], math.hypot(st["com_m"][0], st["com_m"][2])
    fwd = math.degrees(math.atan2(-park["com_x_mm"], park["com_z_mm"] - Rw)) if park else None
    back = math.degrees(math.atan2(park["com_x_mm"] - park["foot_x_mm"], park["com_z_mm"])) if park else None
    return dict(
        park=park, short_of_stop=short,
        servo_holding_torque_nm=max(0.0, park["torque_about_axis_nm"]),
        stop_torque_nm=max(0.0, -park["torque_about_axis_nm"]),
        stop_force_n=round(max(0.0, -park["torque_about_axis_nm"]) / (STOP_R / 1000.0), 2),
        hold_limit_nm=round(STAND_HOLD_LIMIT, 4),
        leg_own_weight_torque_nm=round(lm * g_ * lc, 4),
        swing_inertia_torque_nm=round((st["inertia_kg_m2"]["iyy"] + lm * lc * lc) * (math.radians(600.0) / 0.05), 4),
        tip_forward_margin_deg=round(fwd, 1), tip_back_margin_deg=round(back, 1),
        foot_clear_upright_mm=round(clear(0.0), 2), foot_clear_at_park_lean_mm=round(clear(P["stand_park_deg"]), 2),
        note="torque_about_axis: + = the floor folds the leg and the servo holds it, - = the floor pushes the leg into the "
             "stop bar.  short_of_stop = the parked weight on a leg that stopped k degrees before the bar.  "
             "leg_own_weight / swing_inertia = all the servo works against when it swings the leg in the air "
             "(inertia: reaching 600 deg/s in 50 ms).  tip margins: how far the parked robot can be rocked forward "
             "(over the axle) or back (over the foot) before it goes over.  foot_clear_at_park_lean < 0: the pad is "
             "squeezed by that much as the leg passes vertical under a body already leaning at the park angle.")


stand_rep = stand_park()

breakdown = {}
for p in PARTS:
    if p["mass"] <= 0:
        continue
    key = p["name"].split("_")[0] if p["name"].startswith(("standoff", "left_wheel", "right_wheel")) else p["name"]
    if key in ("left", "right"):
        key = p["link"]
    breakdown[key] = round(breakdown.get(key, 0.0) + p["mass"], 2)

# ---- neck: joint frames, moving masses and the gravity load on the tilt servo
G = 9.81
KGF_CM = 0.0980665
tilt_arm = math.hypot(TILT_COM[0], TILT_COM[2])                 # CoM distance from the tilt axis
tilt_tau = tilt_m / 1000.0 * G * tilt_arm / 1000.0              # worst case over the tilt range (N m)
pan_arm = math.hypot(PAN_COM[0], PAN_COM[1])
NECK = dict(
    servo=dict(model="MG90S (metal gear micro servo)", count=2, no_load_speed_rad_s_6v=math.radians(60.0) / 0.08, mass_g=P["neck_servo_mass"], supply_v=[4.8, 6.0],
               stall_torque_nm_4v8=1.8 * KGF_CM, stall_torque_nm_6v=2.2 * KGF_CM, speed_s_per_60deg_4v8=0.10,
               stall_current_a=0.7, pwm_us=[500, 2500], travel_deg=180,
               case_mm=[22.8, 12.2, 22.7], tab_span_mm=32.1, tab_hole_pitch_mm=27.8, shaft_from_end_mm=5.9),
    pan_joint=dict(xyz_m=[NECK_X / 1000.0, 0.0, Z_PN / 1000.0], axis=[0, 0, 1],
                   limit_rad=[-math.radians(P["pan_limit_deg"]), math.radians(P["pan_limit_deg"])],
                   note="0 = facing forward, + = look left"),
    tilt_joint=dict(xyz_m=[c / 1000.0 for c in TILT_AXIS], axis=[0, -1, 0],
                    limit_rad=[-math.radians(P["tilt_down_deg"]), math.radians(P["tilt_up_deg"])],
                    note="0 = screen vertical, + = look up; child of the pan link"),
    roll=dict(positions_deg=[0, 90, 180, 270], note="manual: bayonet, 4 locked positions; 0 = portrait, 90 = landscape"),
    pan_moving=dict(mass_kg=pan_m / 1000.0, com_in_pan_frame_m=[c / 1000.0 for c in PAN_COM], com_radius_m=pan_arm / 1000.0),
    tilt_moving=dict(mass_kg=tilt_m / 1000.0, com_in_tilt_frame_m=[c / 1000.0 for c in TILT_COM], com_radius_m=tilt_arm / 1000.0,
                     gravity_torque_nm=tilt_tau, share_of_stall_4v8=tilt_tau / (1.8 * KGF_CM), share_of_stall_6v=tilt_tau / (2.2 * KGF_CM)),
    links=NECK_LINKS,
    case=dict(phone="%gx%gx%g mm" % (PH0, PW0, PT0),
              cover=dict(outside_mm=[ph, pw, pt], mass_g=P["cover_mass"], back_mm=round(CB, 2), front_rim_mm=round(pt - PT0 - CB, 2)) if COVER else None,
              chamber_mm=dict(height=CHAMBER[0], width=CHAMBER[1], depth=CHAMBER[2], clear_per_side=P["chamber_clear"],
                              note="inside of the holder: what the phone in its cover drops into"),
              outer_mm=[round(XF - XCO, 2), round(2 * CY, 2), round(CZT - CZB, 2)],
              type="rover-style cradle (bottom cup, side rails with lips, back plate) + snap-in top cap",
              rail_mm=CW, back_mm=P["holder_back"], lip_mm=P["holder_lip"], orientation=ORIENT,
              lock="2 buckle latches (flexible prong + square tooth through a window in each rail): weight or a pull on the "
                   "cap cannot open them; press both side pads to release",
              mount="bayonet puck, 4 locked positions (portrait / landscape), lifts off with the phone", tilt_axis_to_case_back_mm=XCO,
              mass_g=round(sum(_mass(sh_, kw_) for n_, su_, ro_, sh_, co_, kw_ in HEAD if n_.startswith("holder_")), 1), latch_check=LATCH_CHECK),
    max_case_drop_below_tilt_axis_at_full_tilt_down_mm=round(L_MAX_DOWN, 1),
)
# ---- drive: can the wheels hold the body up?  (static lean the stalled motors can still push back from)
mgl = m_body * G * c_body[2]
if TT:
    tau_w = 2 * 0.8 * KGF_CM                                    # two TT motors at 6 V stall
    DRIVE_INFO = dict(type="tt", motor="TT gear motor 1:48 (3-6 V)", stall_torque_nm_6v=0.8 * KGF_CM, no_load_rpm_6v=200,
                      stall_current_a_6v=1.5, no_load_current_a=0.16, mass_g=P["motor_mass"], driver="DRV8833 (or TB6612FNG)",
                      battery="2S Li-ion 7.4 V; cap the PWM duty at 6 V / Vbat", encoders=False,
                      rotor_inertia_estimate_kg_m2=P["rotor_inertia"])
else:
    tau_w = 2 * 0.40                                            # two NEMA17 at pull-out (mjcf forcerange)
    DRIVE_INFO = dict(type="stepper", motor="NEMA17 42x42x40 1.8 deg", pull_out_torque_nm=0.40, mass_g=P["motor_mass"],
                      driver="A4988 / MP6500 / DRV8825", battery="3S Li-ion 11.1 V")
DRIVE_INFO.update(wheel_torque_total_nm=tau_w, body_m_g_l_nm=mgl,
                  max_static_lean_deg=math.degrees(math.asin(min(1.0, tau_w / mgl))))

mp = dict(
    units="SI (kg, m, kg m^2); inertia about each link's CoM, axes = link axes",
    variant=DRIVE,
    frame="base_link origin at the axle centre, x forward (screen), y left, z up; wheel links at (0, +-track/2, 0)",
    params={k: v for k, v in P.items()},
    links=links,
    total=dict(mass_kg=M, com_m_from_axle=com_tot,
               base_com_height_m=b["com_m"][2], base_pitch_inertia_about_axle_kg_m2=Iyy_axle,
               body_with_stowed_stand=dict(mass_kg=m_body, com_m=c_body, pitch_inertia_about_axle_kg_m2=Iyy_axle_body,
                                           pendulum_length_m=Iyy_axle_body / (m_body * c_body[2])),
               pendulum_length_m=Iyy_axle / (b["mass_kg"] * b["com_m"][2]) if b["com_m"][2] > 0 else None),
    joints=dict(left_wheel=dict(xyz_m=[0, WY / 1000.0, 0], axis=[0, 1, 0]),
                right_wheel=dict(xyz_m=[0, -WY / 1000.0, 0], axis=[0, 1, 0]),
                stand_joint=dict(xyz_m=[c / 1000.0 for c in STAND_P], axis=[0, -1, 0],
                                 limit_rad=[0.0, math.radians(P["stand_max_deg"])],
                                 note="0 = stowed up against the back, + = leg swings back/down, max = on the hard stop (parked)")),
    stand=dict(
        servo=dict(model="MG90S (metal gear micro servo, 180 deg)", stall_torque_nm_6v=STAND_STALL_6V, stall_torque_nm_4v8=1.8 * KGF_CM,
                   no_load_speed_rad_s_6v=math.radians(60.0) / 0.08, speed_s_per_60deg_4v8=0.10, stall_current_a=0.7,
                   mass_g=P["stand_servo_mass"], supply_v=6.0, pwm_us=[500, 2500],
                   horn_offset_deg=round((180.0 - P["stand_max_deg"]) / 2.0, 2),
                   note="servo angle = q + horn_offset_deg (q = 0 stowed, the travel sits in the middle of the servo's 180 deg); "
                        "torque / speed from the datasheet.  It cannot lift the body: it only swings the leg"),
        kind="parking leg on a hard stop (skill runtime kind TAIL): stowed or down, one park lean, no push, no catch",
        foot_stowed_m=[FT[0] / 1000.0, 0.0, FT[1] / 1000.0], foot_radius_m=P["stand_foot_r"] / 1000.0,
        leg_length_m=SL / 1000.0,
        arm_y_m=(AY + AT / 2.0) / 1000.0,
        stop=dict(q_deg=P["stand_max_deg"], leg_from_body_down_deg=P["stand_stop_deg"], bar_centre_m=[stop_c[0] / 1000.0, 0.0, stop_c[1] / 1000.0],
                  bar_radius_m=STOP_BAR_R / 1000.0, radius_from_axis_m=STOP_R / 1000.0),
        servo_box=dict(centre_m=[SPX / 1000.0, (SY0 - 4.6) / 1000.0, (SPZ + 5.5) / 1000.0], half_m=[0.0061, 0.0113, 0.0161],
                       note="MG90S case + tabs envelope (collision box in the simulator)"),
        bracket_box=dict(centre_m=[-0.0495, (SY0 - 10.45) / 1000.0, (BRK_Z[0] + BRK_Z[1]) / 2000.0],
                         half_m=[0.0115, 0.01045, (BRK_Z[1] - BRK_Z[0]) / 2000.0],
                         note="the part of the bracket behind the stack (collision box in the simulator)"),
        rear_guard=dict(centre_m=[RGX / 1000.0, 0.0, RGZ / 1000.0], radius_m=P["bumper_r"] / 1000.0, width_m=(RGW - 20.0) / 1000.0,
                        note="TPU-sleeved bar behind the top deck: with the stowed foot pad it is what the robot lies on after a backward fall"),
        stow_rest=dict(face_x_m=rest_x / 1000.0, note="fingers on the bracket cheeks: the stowed foot pad sits 0.3 mm off them (joint angle 0 in the simulator)"),
        body_mass_kg=m_body, body_com_m=c_body,
        park_lean_deg=P["stand_park_deg"],
        parking=stand_rep,
        # the numbers the firmware and the simulator use (lib/skills StandGeometry kind TAIL = the foot on the stop)
        tail=dict(foot_x_m=leg_pt(SL, B_STOP)[0] / 1000.0, foot_z_m=leg_pt(SL, B_STOP)[1] / 1000.0, leg_m=SL / 1000.0,
                  q_down_rad=math.radians(P["stand_max_deg"]), park_pitch_deg=-P["stand_park_deg"]),
        case=dict(centre_m=[c / 1000.0 for c in CASE_C], half_m=[c / 1000.0 for c in CASE_HALF], lip_m=P["holder_lip"] / 1000.0,
                  note="phone holder envelope (box in the neck_tilt frame, %s); its lips" % ORIENT + " keep the glass off the floor"),
        bumper=dict(centre_m=[P["bumper_x"] / 1000.0, 0.0, P["bumper_z"] / 1000.0], radius_m=P["bumper_r"] / 1000.0,
                    width_m=P["bumper_w"] / 1000.0,
                    forward_rest_deg=round(math.degrees(math.atan2(P["bumper_x"], -P["bumper_z"]) - math.acos(
                        (P["wheel_d"] / 2.0 - P["bumper_r"]) / math.hypot(P["bumper_x"], P["bumper_z"]))), 2),
                    note="forward lean from vertical at which the nose + tires rest on the floor")),
    frames=dict(
        imu_link=dict(xyz_m=[0.0, 0.0, IMU_Z / 1000.0], note="MPU-6050 die, x fwd z up (on the axle plane on the stepper model)"),
        phone_link=dict(xyz_m=[c / 1000.0 for c in PHONE_C], note="phone geometric centre at the neutral neck pose, screen faces +x"),
        phone_rear_camera=dict(xyz_m=[c / 1000.0 for c in REAR_CAM],
                               note="iPhone 13 rear wide camera (approx +-3 mm); looks along -x when screen faces +x"),
        phone_front_camera=dict(xyz_m=[c / 1000.0 for c in FRONT_CAM], note="TrueDepth front camera, looks along +x"),
    ),
    neck=NECK,
    drive=DRIVE_INFO,
    parts_g=breakdown,
)

# =========================================================================== outputs
SUF = TAG + ("_" + LABEL if PREVIEW else "")
PARTS_DIR = os.path.join(HERE, "build", "parts" + SUF)
# the TT model is its own robot on the platform: robots/flamy_dc/ ("Flamy 1"); the stepper model is robots/flamy/ ("Flamy 2")
OUT_PKG = os.path.join(os.path.dirname(ROBOT), "flamy_dc") if TT else ROBOT
CAD_OUT = os.path.join(OUT_PKG, "cad")
MESH_DIR = os.path.join(OUT_PKG, "meshes")
os.makedirs(PARTS_DIR, exist_ok=True)
for fn_ in os.listdir(PARTS_DIR):
    if fn_.endswith(".stl"):
        os.remove(os.path.join(PARTS_DIR, fn_))
if PREVIEW:
    os.makedirs(os.path.join(HERE, "build", "preview"), exist_ok=True)
    FCSTD = os.path.join(HERE, "build", "preview", "Flamy%s.FCStd" % SUF)
else:
    os.makedirs(MESH_DIR, exist_ok=True)
    os.makedirs(CAD_OUT, exist_ok=True)
    FCSTD = os.path.join(CAD_OUT, "Flamy%s.FCStd" % TAG.upper())
    with open(os.path.join(CAD_OUT, "mass_properties.json"), "w") as f:
        json.dump(mp, f, indent=2)

doc = App.newDocument("Flamy")
try:
    import Spreadsheet  # noqa: F401
    sp = doc.addObject("Spreadsheet::Sheet", "Params")
    for i, (k, v) in enumerate(P.items()):
        sp.set(f"A{i + 1}", k); sp.set(f"B{i + 1}", str(v))
except Exception:
    pass
groups = {}
for l in list(LINK_ORIGIN) + ["neck_base", "neck_pan", "neck_tilt"]:
    groups[l] = doc.addObject("App::DocumentObjectGroup", l)
objs = []
for p in PARTS:
    o = doc.addObject("Part::Feature", p["name"])
    o.Shape = p["shape"]
    for prop, val in (("Link", p["link"]), ("Assembly", p["sub"] or p["link"]), ("Colour", p["color"]), ("Material", p["material"]), ("Note", p["note"])):
        o.addProperty("App::PropertyString", prop, "Flamy"); setattr(o, prop, str(val))
    o.addProperty("App::PropertyFloat", "MassGrams", "Flamy"); o.MassGrams = float(p["mass"])
    groups[p["sub"] or p["link"]].addObject(o)
    if not p["render_only"]:
        objs.append(o)
doc.recompute()
doc.saveAs(FCSTD)
if not PREVIEW:
    step = os.path.join(CAD_OUT, "flamy%s.step" % TAG)
    try:
        import Import
        Import.export(objs, step)
    except Exception as e:
        print("Import.export failed, falling back:", e)
        Part.makeCompound([o.Shape for o in objs]).exportStep(step)

# per-part render meshes (mm, assembled pose) + manifest
manifest = []
for i, p in enumerate(PARTS):
    fine = p["link"] != "base_link" or p["sub"] or p["name"].startswith(("chassis", "deck"))
    msh = MeshPart.meshFromShape(Shape=p["shape"], LinearDeflection=0.25 if fine else 0.4, AngularDeflection=0.35)
    fn = f"{i:03d}_{p['name']}.stl"
    msh.write(os.path.join(PARTS_DIR, fn))
    manifest.append(dict(file=fn, name=p["name"], link=p["link"], sub=p["sub"], color=p["color"], explode=p["explode"],
                         mass_g=round(p["mass"], 2), render_only=p["render_only"]))
with open(os.path.join(HERE, "build", "parts%s.json" % SUF), "w") as f:
    json.dump(manifest, f, indent=1)


# link meshes in METRES, link frame
def link_mesh(link, out, lin=0.6, ang=0.5, sub=None, origin=None):
    """sub: None = every part of the link; "" = the link without its neck parts; "neck_pan" / "neck_tilt" = only
    those parts, in the frame at `origin` (mm)."""
    m = Mesh.Mesh()
    for p in PARTS:
        if p["link"] != link or p["render_only"]:
            continue
        neck = p["sub"] in ("neck_pan", "neck_tilt")
        if sub is not None and (neck if sub == "" else p["sub"] != sub):
            continue
        shp = p["shape_link"]
        if origin is not None:
            shp = shp.copy(); shp.translate(V(*[-c for c in origin]))
        m.addMesh(MeshPart.meshFromShape(Shape=shp, LinearDeflection=lin, AngularDeflection=ang))
    mat = App.Matrix(); mat.scale(0.001, 0.001, 0.001)
    m.transform(mat)
    m.write(out)
    return m.CountFacets


if not PREVIEW:
    nb_ = link_mesh("base_link", os.path.join(MESH_DIR, "base_link.stl"), sub="")      # body without the moving head
    link_mesh("base_link", os.path.join(MESH_DIR, "neck_pan.stl"), 0.4, 0.4, sub="neck_pan", origin=PAN_O)
    link_mesh("base_link", os.path.join(MESH_DIR, "neck_tilt.stl"), 0.4, 0.4, sub="neck_tilt", origin=TILT_AXIS)
    nw = link_mesh("left_wheel", os.path.join(MESH_DIR, "wheel.stl"), 0.4, 0.4)
    ns = link_mesh("stand", os.path.join(MESH_DIR, "stand.stl"), 0.4, 0.4)

print("VARIANT %s%s  ->  %s" % (DRIVE, "  PREVIEW " + LABEL if PREVIEW else "", FCSTD))
_pk = stand_rep["park"]
print("stand: leg %.1f g, %.1f mm long, travel %.0f deg; parked lean %.2f deg, leg %.1f deg past vertical, foot %.0f mm behind the axle, "
      "CoM %.0f mm, foot force %.1f N; torque about the servo axis %+.3f N m (- = into the stop: stop %.3f N m = %.1f N on the bar, "
      "servo holds %.3f N m, limit %.3f); tips forward after %.1f deg, back after %.1f deg; foot clears the floor by %.1f mm "
      "upright; bumper rest %.1f deg fwd"
      % (st["mass_kg"] * 1000, SL, P["stand_max_deg"], _pk["lean_deg"], -_pk["gamma_deg"], -_pk["foot_x_mm"], -_pk["com_x_mm"],
         _pk["foot_force_n"], _pk["torque_about_axis_nm"], stand_rep["stop_torque_nm"], stand_rep["stop_force_n"],
         stand_rep["servo_holding_torque_nm"], stand_rep["hold_limit_nm"], stand_rep["tip_forward_margin_deg"],
         stand_rep["tip_back_margin_deg"], stand_rep["foot_clear_upright_mm"], mp["stand"]["bumper"]["forward_rest_deg"]))
for r_ in stand_rep["short_of_stop"]:
    print("   leg %5.1f deg short of the stop: lean %5.2f deg, leg %+6.2f deg from vertical, foot force %5.2f N, servo torque %+.3f N m"
          % (P["stand_max_deg"] - r_["q_deg"], r_["lean_deg"], r_["gamma_deg"], r_["foot_force_n"], r_["torque_about_axis_nm"]))
print("FLAMY mass %.1f g  CoM(axle) = (%.1f, %.1f, %.1f) mm  base CoM z = %.1f mm  phone centre z %.1f x %.1f  top of phone %.0f mm above the floor"
      % (M * 1000, com_tot[0] * 1000, com_tot[1] * 1000, com_tot[2] * 1000, b["com_m"][2] * 1000, PHONE_C[2], PHONE_C[0],
         PHONE_C[2] + (pw if LANDSCAPE else ph) / 2 + P["wheel_d"] / 2))
print("neck: pans %.0f g (CoM %.1f mm off the pan axis), tilts %.0f g, CoM %.1f mm from the tilt axis -> %.3f N m = %.0f %% of MG90S stall at 4.8 V (%.0f %% at 6 V); holder %.0f g; the holder clears the mast at full tilt-down with %.1f mm to spare"
      % (pan_m, pan_arm, tilt_m, tilt_arm, tilt_tau, 100 * NECK["tilt_moving"]["share_of_stall_4v8"],
         100 * NECK["tilt_moving"]["share_of_stall_6v"], NECK["case"]["mass_g"], L_MAX_DOWN + CZB + ZR))
print("drive: wheel torque %.3f N m vs body m g l %.3f N m -> stalled motors hold up to %.1f deg of lean"
      % (tau_w, mgl, DRIVE_INFO["max_static_lean_deg"]))
for l, v in links.items():
    print(l, round(v["mass_kg"] * 1000, 1), "g", [round(c * 1000, 2) for c in v["com_m"]], {k: "%.3e" % x for k, x in v["inertia_kg_m2"].items()})
for k_ in sorted(breakdown, key=lambda k: -breakdown[k])[:60]:
    print("   %-24s %7.1f g" % (k_, breakdown[k_]))
