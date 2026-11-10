"""Flamy - parametric FreeCAD model (physics-first).

Run headless:   freecadcmd robots/flamy/cad/build_flamy.py
(Optional env:  FLAMY_PHONE_X=<mm fore-aft cradle slide>, FLAMY_PHONE_Z=<mm axle->phone centre>)

Frame: origin at the axle centre, x forward (screen side), y left, z up, millimetres.
Outputs (next to this file unless noted):
  Flamy.FCStd, flamy.step, mass_properties.json
  build/parts/*.stl + build/parts.json   (per-part tessellation for render.py, mm)
  ../meshes/base_link.stl, ../meshes/wheel.stl   (STL in METRES, link frames)

Masses: purchased parts use their datasheet masses (robot.yaml), printed parts use
volume x PLA/TPU density x (shell + infill) fraction.  Inertias come from the solids
(OCC MatrixOfInertia about each solid's CoM, scaled to the part mass) and are combined
per link with the parallel-axis theorem.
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

# --------------------------------------------------------------------------- parameters
P = dict(
    wheel_d=90.0, wheel_w=22.0, track=176.0,
    tire_t=7.0,                          # TPU tire radial thickness
    plate_y=63.0, plate_t=4.0,           # side (motor) plate outer face |y|, thickness
    body_x=38.0,                         # half depth of decks (76 mm deep)
    deck_t=3.0,
    deck1_z=-24.0,                       # bottom deck underside
    deck2_z=44.0,                        # electronics deck underside
    deck3_z=104.0,                       # battery deck underside
    deck4_z=165.0,                       # top deck underside (cradle rail)
    standoff_x=30.0, standoff_y=47.0,
    motor=42.3, motor_len=40.0, motor_mass=280.0,
    phone_h=146.7, phone_w=71.5, phone_t=7.65, phone_mass=174.0,
    phone_z=float(os.environ.get("FLAMY_PHONE_Z", 260.0)),   # axle -> phone centre
    phone_x=float(os.environ.get("FLAMY_PHONE_X", 6.0)),     # cradle slide, +fwd (+-12); 6 mm puts the CoM over the axle (stand, bumper, guard)
    rail_travel=12.0,
    pla_density=1.24e-3, tpu_density=1.21e-3,                # g/mm^3
    infill=0.20, shell=0.8,                                  # mm walls/top/bottom
    rotor_inertia=68e-7,                                     # kg m^2, NEMA17 40 mm rotor
    petg_density=1.27e-3,                                    # g/mm^3 (stand leg, servo bracket)
    bat_x=5.0,                                               # battery pack shifted forward (balances the rear stand)
    # --- rear kickstand (servo-driven folding leg).  Pivot = servo output axis (y), behind the motors.
    stand_px=-33.0, stand_pz=20.0,                           # pivot (servo shaft) in the body frame
    stand_crank_x=-42.0, stand_crank_z=44.0,                 # arm crank point when stowed (clears the decks)
    stand_foot_x=-47.0, stand_foot_z=180.0,                  # foot pad centre when stowed (q = 0)
    stand_foot_r=6.0,                                        # TPU foot pad radius (cylinder along y)
    stand_arm_w=7.0, stand_arm_t=6.0, stand_arm_y=25.0,      # arm width (in xz) / thickness (y) / inner face |y|
    stand_max_deg=135.0,                                     # joint range 0 (stowed) .. stand_max
    servo_mass=60.0,                                         # DS3218MG 20 kg.cm metal-gear servo
    # --- front bumper: TPU nose bar (cylinder along y) on two PETG struts.  A forward fall rests on it + the tires
    #     at ~45 deg; it must sit high and far enough forward that the CoM stays behind the nose contact.
    bumper_x=90.0, bumper_z=40.0, bumper_r=6.0, bumper_w=104.0,
    # --- phone guard: a hoop bar ahead of / above the phone top on the cradle (violent forward tumbles)
    guard_dx=24.0, guard_dz=12.0, guard_r=5.0,                # bar centre relative to (screen plane, phone top)
)
WY = P["track"] / 2.0                    # wheel centre |y|
PLATE_IN = P["plate_y"] - P["plate_t"]   # inner face of side plate (motor face)

C = dict(  # colours (sRGB hex)
    body="#B9B3A8", body2="#A8A196", ember="#FF5B1F", tire="#2B2A29", motor="#3B3C3F",
    motor_cap="#1C1C1E", metal="#A9AEB3", pcb="#1F2A24", pcb_blue="#1D3557", pcb_green="#1E5B3A",
    chip="#111111", battery="#2E4A6B", phone="#2A2C31", screen="#070708", eye="#FFF4E8",
    brass="#B89B5E", rubber="#222222", lens="#0E0F12",
)

PARTS = []  # dict(name, link, shape, mass_g, color, kind, material, explode, note)


def add(name, link, shape, color, mass=None, material="PLA", explode=(0, 0, 0), note="", render_only=False, print_=None):
    PARTS.append(dict(name=name, link=link, shape=shape, color=color, mass=mass, material=material,
                      explode=explode, note=note, render_only=render_only, print_=print_))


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


def cyl(r, h, base, d):
    return Part.makeCylinder(r, h, V(*base), V(*d))


def hexprism(af, h, base):  # hex standoff, across-flats af, along +z
    rr = af / math.sqrt(3.0)
    pts = [V(base[0] + rr * math.cos(math.pi / 3 * i), base[1] + rr * math.sin(math.pi / 3 * i), base[2]) for i in range(7)]
    return Part.Face(Part.makePolygon(pts)).extrude(V(0, 0, h))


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
d1z = P["deck1_z"]; d1t = d1z + P["deck_t"]

# --- chassis: one printed U-channel = bottom deck + two motor side plates
side_top = 36.0
plates = []
for s in (1, -1):
    y0, y1 = (PLATE_IN, P["plate_y"]) if s > 0 else (-P["plate_y"], -PLATE_IN)
    p = rbox(-bx, bx, y0, y1, d1z, side_top, 12.0, "y")
    bore = cyl(11.5, 10, (0, y0 - 1, 0), (0, 1, 0))
    mh = [cyl(1.7, 10, (sx * 15.5, y0 - 1, sz * 15.5), (0, 1, 0)) for sx in (-1, 1) for sz in (-1, 1)]
    # lightening / cable window above the motor (rounded slot through the plate)
    w = Part.makeCylinder(5, 10, V(-14, y0 - 1, 29), V(0, 1, 0)).fuse(
        [Part.makeCylinder(5, 10, V(14, y0 - 1, 29), V(0, 1, 0)), box(-14, 14, y0 - 1, y1 + 1, 24, 34)])
    plates.append(cut(p, [bore] + mh + [w]))
base_plate = rbox(-bx, bx, -P["plate_y"], P["plate_y"], d1z, d1t, 12.0, "z")
base_plate = cut(base_plate, [slot_z(0, 0, d1z - 1, 5, 26, 9, "y")] + [cyl(1.7, 6, (x, y, d1z - 1), (0, 0, 1)) for x, y in SO])
# bumper lips front/back (protect the decks when it falls)
lips = [rbox(sx * bx - (4 if sx > 0 else 0), sx * bx + (0 if sx > 0 else 4), -PLATE_IN, PLATE_IN, d1t, d1t + 6, 2.0, "x")
        for sx in (1, -1)]
lips[1] = lips[1].cut(box(-bx - 1, -bx + 5, -24.0, 24.0, d1t - 1, d1t + 8))   # rear lip: gap for the stand servo bracket
chassis = fuse([base_plate] + plates + lips)
chassis = soften(chassis, 0.6)
add("chassis", "base_link", chassis, C["body"], note="printed U-channel: bottom deck + motor plates", explode=(0, 0, -30))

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

# --- IMU (GY-521) on the axle plane between the motors, on a printed pedestal
ped = rbox(-9, 9, -9, 9, d1t, -0.8, 3.0, "z")
ped = ped.cut(cyl(1.3, 30, (0, 0, d1t - 1), (0, 0, 1)))
add("imu_pedestal", "base_link", ped, C["body2"], explode=(0, 0, -30))
imu_pcb = rbox(-8, 8, -10.5, 10.5, -0.8, 0.8, 1.0, "z")
imu_chip = box(-2, 2, -2, 2, 0.8, 1.7)
add("imu_gy521", "base_link", imu_pcb, C["pcb_blue"], mass=2.5, material="FR4", explode=(0, 0, -15), note="MPU-6050, chip on axle plane")
add("imu_chip", "base_link", imu_chip, C["chip"], mass=0.1, material="FR4", explode=(0, 0, -15))

# --- standoffs (M3 aluminium hex, 5.5 AF)
levels = [(d1t, P["deck2_z"]), (P["deck2_z"] + P["deck_t"], P["deck3_z"]), (P["deck3_z"] + P["deck_t"], P["deck4_z"])]
for li, (za, zb) in enumerate(levels):
    for (x, y) in SO:
        h = zb - za
        add(f"standoff_{li}_{x:+.0f}_{y:+.0f}", "base_link", hexprism(5.5, h, (x, y, za)), C["metal"],
            mass=0.052 * h, material="Al", explode=(0, 0, [-10, 20, 55][li]))
# (aluminium M3 hex standoff ~0.054 g/mm)

# --- electronics deck: ESP32 DevKit V1 + 2x A4988 + bulk cap
z2 = P["deck2_z"]; z2t = z2 + P["deck_t"]
cable2 = [slot_z(0, 0, z2 - 1, 5, 30, 10, "y"), slot_z(-30, 0, z2 - 1, 5, 40, 8, "y")]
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
add("bulk_cap_100uF", "base_link", cap, "#2D2D30", mass=1.5, material="Al", explode=(0, 0, 22))

# --- battery deck: 3S 18650 pack + buck converter + power switch
z3 = P["deck3_z"]; z3t = z3 + P["deck_t"]
cable3 = [slot_z(0, -36, z3 - 1, 5, 24, 8, "x"), slot_z(0, 36, z3 - 1, 5, 24, 8, "x")]
BX = P["bat_x"]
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
# buck (LM2596 module 43 x 21) on the right strip, along x
by = -46.0
add("buck_pcb", "base_link", box(-21.5, 21.5, by - 10.5, by + 10.5, z3t + 4.0, z3t + 5.6), C["pcb_blue"], mass=6.0,
    material="FR4", explode=(0, 0, 60), note="LM2596 buck 12 V -> 5 V")
add("buck_inductor", "base_link", box(-4, 8, by - 6, by + 6, z3t + 5.6, z3t + 13.0), "#202022", mass=4.0,
    material="ferrite", explode=(0, 0, 60))
add("buck_caps", "base_link", fuse([cyl(4.0, 11, (-14, by - 4, z3t + 5.6), (0, 0, 1)), cyl(4.0, 11, (15, by + 4, z3t + 5.6), (0, 0, 1))]),
    "#2D2D30", mass=2.0, material="Al", explode=(0, 0, 60))
add("buck_spacers", "base_link", fuse([cyl(1.6, 4, (sx * 18, by + sy * 7.5, z3t), (0, 0, 1)) for sx in (-1, 1) for sy in (-1, 1)]),
    C["metal"], mass=0.5, material="nylon", explode=(0, 0, 55))
# power switch: printed housing on the left strip, rocker faces the rear (-x)
sy_ = 46.0
hous = rbox(-36, -16, sy_ - 10, sy_ + 10, z3t, z3t + 16, 3.0, "x")
hous = hous.cut(box(-37, -26, sy_ - 7.5, sy_ + 7.5, z3t + 3, z3t + 13))
add("switch_housing", "base_link", soften(hous, 0.5), C["body2"], explode=(0, 0, 60))
rock = box(-36.5, -27, sy_ - 7, sy_ + 7, z3t + 3.5, z3t + 12.5)
rock = rock.fuse(soften(box(-38.0, -36.5, sy_ - 6, sy_ + 6, z3t + 8.0, z3t + 12.0), 0.5))
add("power_switch", "base_link", rock, C["ember"], mass=4.0, material="PA", explode=(0, 0, 60), note="KCD1 rocker, kill switch")

# --- top deck + dovetail rail
z4 = P["deck4_z"]; z4t = z4 + P["deck_t"]
add("deck_top", "base_link", deck(z4, extra_cuts=[slot_z(-28, 0, z4 - 1, 5, 18, 8, "y")]), C["body"], explode=(0, 0, 80))
rail_w = 20.0
rail = box(-34, 34, -rail_w / 2, rail_w / 2, z4t, z4t + 3.0).fuse(box(-34, 34, -rail_w / 2 - 3, rail_w / 2 + 3, z4t + 3.0, z4t + 6.0))
rail = rail.cut(box(-30 + P["rail_travel"] * 0, 30, -1.7, 1.7, z4t - 1, z4t + 7))  # thumbscrew slot
rail = soften(rail, 0.5)
add("cradle_rail", "base_link", rail, C["body2"], explode=(0, 0, 85), note="dovetail rail, +-12 mm fore-aft CoM trim")
for sx in (-1, 1):
    add(f"rail_endstop_{sx:+d}", "base_link", rbox(sx * 34 - (3 if sx > 0 else 0), sx * 34 + (0 if sx > 0 else 3), -15, 15, z4t, z4t + 9, 1.5, "x"),
        C["body2"], explode=(0, 0, 85))

# --- phone cradle (ember), slides on the rail
pz = P["phone_z"]; px = P["phone_x"]
ph, pw, pt = P["phone_h"], P["phone_w"], P["phone_t"]
pb = pz - ph / 2.0                                       # phone bottom
xb, xf = px - pt / 2.0, px + pt / 2.0                    # phone back / screen
cup_floor = 2.4
z_cup0 = pb - cup_floor
slider = rbox(px - 16, px + 16, -rail_w / 2 - 6, rail_w / 2 + 6, z4t + 0.0, z_cup0 + 1.0, 4.0, "z")
slider = slider.cut(box(px - 17, px + 17, -rail_w / 2 - 3.3, rail_w / 2 + 3.3, z4t + 2.7, z4t + 6.3))
slider = slider.cut(box(px - 17, px + 17, -rail_w / 2 - 0.3, rail_w / 2 + 0.3, z4t - 1, z4t + 3.3))
wall = 2.6
outer = rbox(xb - wall - 3.0, xf + wall, -pw / 2 - wall, pw / 2 + wall, z_cup0, pb + 18.0, 9.0, "x")
inner = rbox(xb - 0.25, xf + 0.25, -pw / 2 - 0.25, pw / 2 + 0.25, pb, pb + 40.0, 8.0, "x")
cup = outer.cut(inner)
cup = cup.cut(box(xf - 0.1, xf + wall + 1, -pw / 2 + 6, pw / 2 - 6, pb + 2.0, pb + 40))      # open front over the screen
cup = cup.cut(cyl(6.0, 20, (px, 0, z_cup0 - 1), (0, 0, 1)).fuse(box(px - 6, px + 6, -6, 6, z_cup0 - 1, z_cup0 + 5)))  # lightning port
side_h = 95.0
sides = []
for s in (1, -1):
    y_in = s * (pw / 2 + 0.25); y_out = s * (pw / 2 + wall)
    g = rbox(xb - wall - 3.0, xf + wall, min(y_in, y_out), max(y_in, y_out), pb + 10.0, pb + side_h, 3.0, "y")
    g = g.cut(box(px - 0.8, px + 0.8, min(y_in, y_out) - 1, max(y_in, y_out) + 1, pb + 30, pb + 60))   # volume-button relief
    lip = box(xf, xf + wall, min(y_in, y_in - s * 3.0), max(y_in, y_in - s * 3.0), pb + 10.0, pb + side_h)
    sides.append(soften(g.fuse(lip), 0.6))
spine_top = pz + 18.0
spine = rbox(xb - 3.0, xb, -18, 18, pb, spine_top, 6.0, "x")
spine = spine.cut(rbox(xb - 4, xb + 1, -10, 10, pb + 30, spine_top - 14, 5.0, "x"))           # window
brace = rbox(xb - 3.0, xb, -pw / 2 - wall, pw / 2 + wall, pb + side_h - 12, pb + side_h, 4.0, "x")
cradle = fuse([slider, cup, spine, brace] + sides)
cradle = cradle.cut(cyl(1.7, 30, (px, 0, z4t - 5), (0, 0, 1)))
add("phone_cradle", "base_link", cradle, C["ember"], explode=(0, 0, 105),
    note="ember PLA cradle, slides on the rail; rear camera and screen unobstructed")
# phone guard hoop (PETG, TPU sleeve): two uprights off the cradle side walls to a bar 12 mm above the phone top
# and 24 mm ahead of the screen.  The phone still drops in from the top (the bar is ahead of it, not over it).
gx, gz, gr = xf + P["guard_dx"], pb + ph + P["guard_dz"], P["guard_r"]
ups = []
for s_ in (1, -1):
    y0, y1 = (pw / 2 + wall, pw / 2 + wall + 3.5) if s_ > 0 else (-pw / 2 - wall - 3.5, -pw / 2 - wall)
    ups.append(fuse([rbox(xb - wall - 3.0, xf + wall, y0, y1, pb + 40.0, pb + side_h, 3.0, "y"),
                     bar_xz((px + 2.0, pb + side_h - 6.0), (gx, gz), 7.0, y0, y1)]))
gbar = cyl(3.0, pw + 2 * wall + 7.0, (gx, -pw / 2 - wall - 3.5, gz), (0, 1, 0))
add("phone_guard", "base_link", fuse(ups + [gbar]), C["ember"], material="PETG", explode=(0, 0, 125),
    print_=(1.2, 0.4), note="PETG hoop on the cradle sides; keeps the phone off the floor in a tumble")
gpad = cyl(gr, pw - 2.0, (gx, -pw / 2 + 1.0, gz), (0, 1, 0)).cut(cyl(3.1, pw + 2, (gx, -pw / 2, gz), (0, 1, 0)))
add("phone_guard_pad", "base_link", soften(gpad, 0.8), C["rubber"], material="TPU", explode=(0, 0, 125), print_=(1.2, 0.5))
knob = cyl(6.5, 5.0, (px, 0, z4 - 5.0), (0, 0, 1)).fuse(cyl(1.5, 10, (px, 0, z4 - 2), (0, 0, 1)))
add("thumbscrew", "base_link", knob, C["motor_cap"], mass=3.0, material="steel", explode=(0, 0, 60))

# --- the phone (iPhone 13, portrait, screen forward)
phone = rbox(xb, xf, -pw / 2, pw / 2, pb, pb + ph, 10.5, "x")
phone = soften(phone, 1.2)
screen = rbox(xf - 0.05, xf + 0.15, -pw / 2 + 1.6, pw / 2 - 1.6, pb + 1.6, pb + ph - 1.6, 9.0, "x")
bump_c = (pz + ph / 2 - 16.0, pw / 2 - 16.0)       # rear camera module centre (z, y), from the back: top-left
bump = rbox(xb - 1.6, xb, bump_c[1] - 14.5, bump_c[1] + 14.5, bump_c[0] - 14.5, bump_c[0] + 14.5, 5.0, "x")
lenses = fuse([cyl(5.6, 1.4, (xb - 1.6, bump_c[1] - 6.8 * k, bump_c[0] + 6.8 * k), (-1, 0, 0)) for k in (-1, 1)])
add("iphone13", "base_link", phone, C["phone"], mass=P["phone_mass"] - 6.0, material="phone", explode=(0, 0, 165),
    note="iPhone 13 146.7x71.5x7.65, 174 g")
add("iphone13_screen", "base_link", screen, C["screen"], mass=4.0, material="glass", explode=(0, 0, 165))
add("iphone13_cam_bump", "base_link", bump.fuse(lenses), "#33363C", mass=2.0, material="glass", explode=(0, 0, 165))
# Flamy's face on the screen (render only)
eyes = fuse([rbox(xf + 0.12, xf + 0.32, s * 15 - 6, s * 15 + 6, pz + 14, pz + 34, 5.5, "x") for s in (-1, 1)])
add("face_eyes", "base_link", eyes, C["eye"], mass=0.0, render_only=True, explode=(0, 0, 165))

# --- wiring (lumped): motor leads, battery leads, I2C
wires = fuse([cyl(2.2, 60, (-14, sy * 6, -10), (0, 0, 1)) for sy in (-1, 1)] + [cyl(2.0, 58, (0, -36, 47), (0, 0, 1))])
add("wiring_harness", "base_link", wires, "#2C2C2E", mass=25.0, material="Cu/PVC", explode=(0, 0, 20))
add("fasteners_misc", "base_link", Part.makeSphere(4.0, V(0, 0, 60)), C["metal"], mass=18.0, material="steel",
    render_only=False, note="M3 screws/nuts, lumped near the stack centre")

# =========================================================================== REAR KICKSTAND + FRONT SKID
# Folding rear leg on a DS3218MG servo mounted behind the motors (output axis along y at STAND_P).
# Stowed (q = 0) the two arms lie flat against the back of the stack and the foot pad sits behind the
# top deck; q > 0 swings the leg back and down (joint axis -y).  Deployed, the TPU foot pad rests on the
# floor ~190 mm behind the axle and holds the body leaning back at stand_rest_deg (see stand_rest_map()).
# The stand link frame is the pivot; shapes are built in the body frame at q = 0.
SPX, SPZ = P["stand_px"], P["stand_pz"]
STAND_P = (SPX, 0.0, SPZ)
AW, AT, AY = P["stand_arm_w"], P["stand_arm_t"], P["stand_arm_y"]
CR = (P["stand_crank_x"], P["stand_crank_z"])
FT = (P["stand_foot_x"], P["stand_foot_z"])


# --- servo: DS3218MG (40 x 20 x 40.5 mm, 60 g), case long side vertical, output spline toward +y
sv_x0, sv_x1 = SPX - 10.0, SPX + 10.0
sv_z0, sv_z1 = SPZ - 30.0, SPZ + 10.0                  # shaft 10 mm below the top of the case
case = rbox(sv_x0, sv_x1, -18.0, 18.0, sv_z0, sv_z1, 1.5, "y")
flange = box(sv_x0, sv_x1, 8.0, 10.5, sv_z0 - 7.25, sv_z1 + 7.25)
flange = cut(flange, [cyl(1.1, 5, (SPX + sx * 5.0, 7, z), (0, 1, 0)) for sx in (-1, 1) for z in (sv_z0 - 4.0, sv_z1 + 4.0)])
boss = cyl(6.5, 2.0, (SPX, 18.0, SPZ), (0, 1, 0)).fuse(cyl(2.9, 4.5, (SPX, 18.0, SPZ), (0, 1, 0)))
add("stand_servo", "base_link", fuse([case, flange]), C["motor_cap"], mass=P["servo_mass"] - 2.0, material="servo",
    explode=(-60, 0, 0), note="DS3218MG 20 kg.cm @6 V, 0.15 s/60 deg, 180 deg PWM 500-2500 us")
add("stand_servo_spline", "base_link", boss, C["metal"], mass=2.0, material="brass", explode=(-60, 0, 0))
# --- servo bracket (PETG): +y cheek takes the flange screws, -y cheek carries the idler pin, joined by a
#     floor plate screwed (2 x M3) to the bottom deck through the rear-lip gap
cheek_p = box(sv_x0 - 1.0, sv_x1 + 1.0, 10.5, 14.5, d1t, sv_z1 + 9.0)
cheek_p = cheek_p.cut(box(sv_x0 - 0.2, sv_x1 + 0.2, 10.0, 15.0, sv_z0 - 0.2, sv_z1 + 0.2))
cheek_m = box(sv_x0 - 1.0, sv_x1 + 1.0, -22.5, -18.5, d1t, sv_z1 + 9.0)
cheek_m = cheek_m.cut(cyl(1.6, 6, (SPX, -23, SPZ), (0, 1, 0)))
floor_pl = box(sv_x0 - 1.0, sv_x1 + 1.0, -22.5, 14.5, d1t, d1t + 3.0)
floor_pl = cut(floor_pl, [cyl(1.7, 5, (SPX + 4, y, d1t - 1), (0, 0, 1)) for y in (-12.0, 6.0)])
brk = soften(fuse([cheek_p, cheek_m, floor_pl]), 0.5)
add("stand_bracket", "base_link", brk, C["body2"], material="PETG", explode=(-45, 0, 0), print_=(1.2, 0.4),
    note="PETG servo bracket, 2 x M3 into the bottom deck + 4 x M2.5 flange screws")
pin = cyl(1.5, 13.0, (SPX, -31.5, SPZ), (0, 1, 0)).fuse(cyl(2.8, 1.8, (SPX, -33.3, SPZ), (0, 1, 0)))
add("stand_idler_pin", "base_link", pin, C["metal"], mass=1.5, material="steel", explode=(-45, -25, 0),
    note="M3 x 12 shoulder screw = idler axis, coaxial with the servo spline")
# --- servo supply: 6 V >= 4 A buck on the battery deck left strip (servo stalls must not brown out the ESP32)
sb = rbox(-12.0, 21.0, 37.0, 57.0, z3t + 4.0, z3t + 5.6, 1.0, "z")
add("servo_buck_pcb", "base_link", sb, C["pcb_blue"], mass=7.0, material="FR4", explode=(0, 0, 60),
    note="6.0 V 5 A step-down (XL4015 / Pololu D24V50F6 class) for the stand servo")
add("servo_buck_parts", "base_link", fuse([box(-4, 8, 41, 53, z3t + 5.6, z3t + 12.0), cyl(3.5, 9, (14, 47, z3t + 5.6), (0, 0, 1))]),
    "#202022", mass=5.0, material="ferrite", explode=(0, 0, 60))
add("servo_buck_spacers", "base_link", fuse([cyl(1.6, 4, (x, y, z3t), (0, 0, 1)) for x in (-9.0, 18.0) for y in (40.0, 54.0)]),
    C["metal"], mass=0.5, material="nylon", explode=(0, 0, 55))
# servo lead: up the back through the electronics-deck slot (signal -> ESP32), power on to the buck
lead = fuse([cyl(1.6, 44 - sv_z1 + 6, (-30.0, 5.0, sv_z1 - 3), (0, 0, 1)),
             cyl(1.4, 58, (0.0, 36.0, 47.0), (0, 0, 1))])
add("stand_servo_lead", "base_link", lead, "#2C2C2E", mass=5.0, material="Cu/PVC", explode=(-30, 0, 20))

# --- the leg (stand link): two PETG arms (servo side on the horn, idler side on the shoulder screw),
#     cranked so they clear the decks when stowed, a cross brace and the foot crossbar with a TPU pad
legs = []
for s in (1, -1):
    y0, y1 = (AY, AY + AT) if s > 0 else (-AY - AT, -AY)
    hub = cyl(9.0, AT, (SPX, y0, SPZ), (0, 1, 0))
    a1 = bar_xz((SPX, SPZ), CR, AW + 1.0, y0, y1)
    a2 = bar_xz(CR, FT, AW, y0, y1)
    arm = fuse([hub, a1, a2]).cut(cyl(1.6 if s < 0 else 1.2, AT + 2, (SPX, y0 - 1, SPZ), (0, 1, 0)))
    legs.append(arm)
brace_z = 120.0
tb = (brace_z - CR[1]) / (FT[1] - CR[1])
brace_x = CR[0] + tb * (FT[0] - CR[0])
brace = bar_xz((brace_x, brace_z - 0.01), (brace_x, brace_z + 0.01), AW, -AY - 0.5, AY + 0.5)
foot_core = cyl(3.5, 2 * (AY + AT) + 2.0, (FT[0], -AY - AT - 1.0, FT[1]), (0, 1, 0))
leg = soften(fuse(legs + [brace, foot_core]), 0.6)
add("stand_leg", "stand", leg, C["ember"], material="PETG", explode=(-90, 0, 0), print_=(1.6, 0.4),
    note="PETG leg, 2 arms + brace + foot bar; print flat, 4 perimeters, 40 % infill")
pad = cyl(P["stand_foot_r"], 2 * AY - 1.0, (FT[0], -AY + 0.5, FT[1]), (0, 1, 0)).cut(
    cyl(3.6, 2 * AY + 2, (FT[0], -AY - 1, FT[1]), (0, 1, 0)))
add("stand_foot_pad", "stand", soften(pad, 1.0), C["rubber"], material="TPU", explode=(-110, 0, 0), print_=(1.2, 0.5),
    note="TPU 85A sleeve over the foot bar (grip on the floor)")
horn = cyl(10.0, 2.5, (SPX, 22.5, SPZ), (0, 1, 0))
horn = cut(horn, [cyl(1.2, 4, (SPX + 7.0 * math.cos(a), 22, SPZ + 7.0 * math.sin(a)), (0, 1, 0))
                  for a in (0.4, 0.4 + math.pi / 2, 0.4 + math.pi, 0.4 + 1.5 * math.pi)])
add("stand_horn", "stand", horn, C["metal"], mass=4.0, material="Al", explode=(-90, 0, 0),
    note="25T aluminium disc horn, 4 x M2.5 into the servo-side arm hub")
bush = cyl(3.0, AY - 22.5, (SPX, -AY, SPZ), (0, 1, 0)).cut(cyl(1.6, AY, (SPX, -AY - 1, SPZ), (0, 1, 0)))
add("stand_bushing", "stand", bush, C["brass"], mass=0.6, material="brass", explode=(-90, -20, 0))

# --- front bumper: TPU nose bar ~45 mm ahead of the tires, 80 mm above the floor, on two PETG struts screwed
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
    root = rbox(24.0, bx, y0, y1, 13.0, 27.0, 3.0, "y")
    root = cut(root, [cyl(1.7, 8, (x, y0 - 1, 20.0), (0, 1, 0)) for x in (28.0, 34.0)])
    struts.append(fuse([root, bar_xz((bx - 2.0, 20.0), (bxn, bzn), 11.0, y0, y1)]))
bar = cyl(3.5, bwn + 2.0, (bxn, -bwn / 2 - 1.0, bzn), (0, 1, 0))
yi = PLATE_IN - 5.5
add("bumper_frame", "base_link", soften(fuse(struts + [bar]), 0.6), C["body2"], material="PETG", explode=(60, 0, 0),
    print_=(1.2, 0.4), note="PETG struts + bar, screwed to the motor side plates")

# =========================================================================== WHEELS (wheel frame: centre at origin, axis y)
R = P["wheel_d"] / 2.0; W = P["wheel_w"]
r_hub = R - P["tire_t"]
tire = cyl(R, W, (0, -W / 2, 0), (0, 1, 0)).cut(cyl(r_hub - 0.01, W + 2, (0, -W / 2 - 1, 0), (0, 1, 0)))
try:
    tire = tire.makeFillet(5.0, [e for e in tire.Edges if e.Curve.TypeId == "Part::GeomCircle" and abs(e.Curve.Radius - R) < 1e-3])
except Exception:
    pass
# tread grooves
for k in range(24):
    a = 2 * math.pi * k / 24
    g = box(-0.8, 0.8, -W / 2 - 1, W / 2 + 1, R - 1.2, R + 1).rotate(V(0, 0, 0), V(0, 1, 0), math.degrees(a))
    tire = tire.cut(g)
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
for s, link in ((1, "left_wheel"), (-1, "right_wheel")):
    for nm, shp, col, m, mat in WHEEL:
        sh = shp.copy()
        if s < 0:  # mirror for the right wheel (outboard cap)
            sh = sh.mirror(V(0, 0, 0), V(0, 1, 0))
        add(f"{link}_{nm}", link, sh, col, mass=m, material=mat, explode=(0, s * 70, 0))

# =========================================================================== mass properties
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


LINK_ORIGIN = {"base_link": (0.0, 0.0, 0.0), "left_wheel": (0.0, WY, 0.0), "right_wheel": (0.0, -WY, 0.0), "stand": STAND_P}
for p in PARTS:
    if p["mass"] is None:
        rho = {"TPU": P["tpu_density"], "PETG": P["petg_density"]}.get(p["material"], P["pla_density"])
        p["mass"] = printed_mass(p["shape"], rho, *(p["print_"] or (None, None)))
    if p["render_only"]:
        p["mass"] = 0.0


def link_props(link):
    ps = [p for p in PARTS if p["link"] == link and p["mass"] > 0]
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
    o = LINK_ORIGIN[link]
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


def stand_kinematics():
    """Rest angle <-> stand angle for the deployed leg on flat ground (wheels on the floor, foot pad on the
    floor, nothing else touching).  alpha = angle between body axis and ground (90 = upright), q = stand joint.
    Also the static servo torque needed to hold / lift the body there (wheels free to roll) and margins."""
    Pp = (STAND_P[0], STAND_P[2]); F0 = FT; rf = P["stand_foot_r"]; Rw = P["wheel_d"] / 2.0
    d0 = (F0[0] - Pp[0], F0[1] - Pp[1])
    cb = (c_body[0] * 1000.0, c_body[2] * 1000.0)

    def foot(q):  # body-frame foot centre at stand angle q (rad); +q swings +z toward -x
        c, s_ = math.cos(q), math.sin(q)
        return (Pp[0] + c * d0[0] - s_ * d0[1], Pp[1] + s_ * d0[0] + c * d0[1])

    def world(pt, phi):  # body (x, z) -> world (X, Z) for a body leaning back by phi, axle at Z = Rw
        return (pt[0] * math.cos(phi) - pt[1] * math.sin(phi), Rw + pt[0] * math.sin(phi) + pt[1] * math.cos(phi))

    def phi_of_q(q):
        f = foot(q)
        g = lambda ph: world(f, ph)[1] - rf
        lo, hi = 0.0, math.radians(89.99)
        if g(lo) * g(hi) > 0:
            return None
        for _ in range(60):
            mid = 0.5 * (lo + hi)
            if g(lo) * g(mid) <= 0:
                hi = mid
            else:
                lo = mid
        return 0.5 * (lo + hi)

    table = []
    for qd in range(0, int(P["stand_max_deg"]) + 1):
        q = math.radians(qd); ph = phi_of_q(q)
        if ph is None:
            continue
        Xf = world(foot(q), ph)[0]; Xp = world(Pp, ph)[0]; Xc = world(cb, ph)[0]
        Mg = m_body * 9.81 * (-Xc) / 1000.0                     # gravity moment about the axle (N m)
        tau = Mg * (Xf - Xp) / Xf                               # servo torque (foot force vertical)
        table.append(dict(q_deg=qd, alpha_deg=round(90.0 - math.degrees(ph), 3), foot_x_mm=round(Xf, 1),
                          com_x_mm=round(Xc, 1), servo_torque_nm=round(tau, 3)))
    inv = []
    for a in [1] + list(range(2, 61)) + [70, 80, 85]:
        best = None
        for r0, r1 in zip(table, table[1:]):
            if r0["alpha_deg"] <= a <= r1["alpha_deg"]:
                t = (a - r0["alpha_deg"]) / (r1["alpha_deg"] - r0["alpha_deg"])
                best = r0["q_deg"] + t * (r1["q_deg"] - r0["q_deg"]); break
        if best is None and a < table[0]["alpha_deg"]:
            best = 0.0                                          # below the stowed rest angle: lies on the stowed pad
        inv.append([a, round(best, 2) if best is not None else None])
    return table, inv


stand_table, stand_map = stand_kinematics()

breakdown = {}
for p in PARTS:
    if p["mass"] <= 0:
        continue
    key = p["name"].split("_")[0] if p["name"].startswith(("standoff", "left_wheel", "right_wheel")) else p["name"]
    if key in ("left", "right"):
        key = p["link"]
    breakdown[key] = round(breakdown.get(key, 0.0) + p["mass"], 2)

mp = dict(
    units="SI (kg, m, kg m^2); inertia about each link's CoM, axes = link axes",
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
                                 note="0 = stowed flat against the back, + = leg swings back/down")),
    stand=dict(
        servo=dict(model="DS3218MG (180 deg)", stall_torque_nm_6v=1.96, stall_torque_nm_5v=1.86, no_load_speed_rad_s_6v=6.98,
                   supply_v=6.0, pwm_us=[500, 2500], horn_offset_deg=20.0,
                   note="servo angle = q + horn_offset_deg (q = 0 stowed); torque/speed from the datasheet"),
        foot_stowed_m=[FT[0] / 1000.0, 0.0, FT[1] / 1000.0], foot_radius_m=P["stand_foot_r"] / 1000.0,
        leg_length_m=math.hypot(FT[0] - STAND_P[0], FT[1] - STAND_P[2]) / 1000.0,
        body_mass_kg=m_body, body_com_m=c_body,
        rest_alpha_stowed_deg=stand_table[0]["alpha_deg"],
        rest_map_alpha_to_q_deg=stand_map,
        kinematics=stand_table,
        guard=dict(centre_m=[gx / 1000.0, 0.0, gz / 1000.0], radius_m=gr / 1000.0, width_m=(pw - 2.0) / 1000.0),
        bumper=dict(centre_m=[P["bumper_x"] / 1000.0, 0.0, P["bumper_z"] / 1000.0], radius_m=P["bumper_r"] / 1000.0,
                    width_m=P["bumper_w"] / 1000.0,
                    forward_rest_deg=round(math.degrees(math.atan2(P["bumper_x"], -P["bumper_z"]) - math.acos(
                        (P["wheel_d"] / 2.0 - P["bumper_r"]) / math.hypot(P["bumper_x"], P["bumper_z"]))), 2),
                    note="forward lean from vertical at which the nose + tires rest on the floor")),
    frames=dict(
        imu_link=dict(xyz_m=[0.0, 0.0, 0.0], note="MPU-6050 die on the axle plane, x fwd z up"),
        phone_link=dict(xyz_m=[px / 1000.0, 0.0, pz / 1000.0], note="phone geometric centre, screen faces +x"),
        phone_rear_camera=dict(xyz_m=[(xb - 1.6) / 1000.0, (bump_c[1] + 6.8) / 1000.0, (bump_c[0] + 6.8) / 1000.0],
                               note="iPhone 13 rear wide camera (approx +-3 mm); looks along -x when screen faces +x"),
        phone_front_camera=dict(xyz_m=[xf / 1000.0, -8.0 / 1000.0, (pb + ph - 5.5) / 1000.0],
                                note="TrueDepth front camera, looks along +x"),
    ),
    parts_g=breakdown,
)

# =========================================================================== outputs
os.makedirs(os.path.join(HERE, "build", "parts"), exist_ok=True)
os.makedirs(os.path.join(ROBOT, "meshes"), exist_ok=True)
with open(os.path.join(HERE, "mass_properties.json"), "w") as f:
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
for l in LINK_ORIGIN:
    groups[l] = doc.addObject("App::DocumentObjectGroup", l)
objs = []
for p in PARTS:
    o = doc.addObject("Part::Feature", p["name"])
    o.Shape = p["shape"]
    for prop, val in (("Link", p["link"]), ("Colour", p["color"]), ("Material", p["material"]), ("Note", p["note"])):
        o.addProperty("App::PropertyString", prop, "Flamy"); setattr(o, prop, str(val))
    o.addProperty("App::PropertyFloat", "MassGrams", "Flamy"); o.MassGrams = float(p["mass"])
    groups[p["link"]].addObject(o)
    if not p["render_only"]:
        objs.append(o)
doc.recompute()
doc.saveAs(os.path.join(HERE, "Flamy.FCStd"))
try:
    import Import
    Import.export(objs, os.path.join(HERE, "flamy.step"))
except Exception as e:
    print("Import.export failed, falling back:", e)
    Part.makeCompound([o.Shape for o in objs]).exportStep(os.path.join(HERE, "flamy.step"))

# per-part render meshes (mm, assembled pose) + manifest
manifest = []
for i, p in enumerate(PARTS):
    fine = p["link"] != "base_link" or p["name"].startswith(("phone", "iphone", "face", "chassis", "deck"))
    msh = MeshPart.meshFromShape(Shape=p["shape"], LinearDeflection=0.25 if fine else 0.4, AngularDeflection=0.35)
    fn = f"{i:03d}_{p['name']}.stl"
    msh.write(os.path.join(HERE, "build", "parts", fn))
    manifest.append(dict(file=fn, name=p["name"], link=p["link"], color=p["color"], explode=p["explode"],
                         mass_g=round(p["mass"], 2), render_only=p["render_only"]))
with open(os.path.join(HERE, "build", "parts.json"), "w") as f:
    json.dump(manifest, f, indent=1)


# link meshes in METRES, link frame
def link_mesh(link, out, lin=0.6, ang=0.5):
    m = Mesh.Mesh()
    for p in PARTS:
        if p["link"] == link and not p["render_only"]:
            m.addMesh(MeshPart.meshFromShape(Shape=p["shape_link"], LinearDeflection=lin, AngularDeflection=ang))
    mat = App.Matrix(); mat.scale(0.001, 0.001, 0.001)
    m.transform(mat)
    m.write(out)
    return m.CountFacets


nb = link_mesh("base_link", os.path.join(ROBOT, "meshes", "base_link.stl"))
nw = link_mesh("left_wheel", os.path.join(ROBOT, "meshes", "wheel.stl"), 0.4, 0.4)
ns = link_mesh("stand", os.path.join(ROBOT, "meshes", "stand.stl"), 0.4, 0.4)

print("stand: %d g, leg %.0f mm, stowed rest %.2f deg, alpha 45 -> q %.1f deg, alpha 60 -> q %.1f, max static servo torque %.2f N m, bumper rest %.1f deg fwd, facets %d"
      % (st["mass_kg"] * 1000, mp["stand"]["leg_length_m"] * 1000, stand_table[0]["alpha_deg"],
         dict((a, q) for a, q in stand_map)[45], dict((a, q) for a, q in stand_map)[60],
         max(r["servo_torque_nm"] for r in stand_table), mp["stand"]["bumper"]["forward_rest_deg"], ns))
print("FLAMY mass %.1f g  CoM(axle) = (%.1f, %.1f, %.1f) mm  base CoM z = %.1f mm  facets base %d wheel %d"
      % (M * 1000, com_tot[0] * 1000, com_tot[1] * 1000, com_tot[2] * 1000, b["com_m"][2] * 1000, nb, nw))
for l, v in links.items():
    print(l, round(v["mass_kg"] * 1000, 1), "g", [round(c * 1000, 2) for c in v["com_m"]], {k: "%.3e" % x for k, x in v["inertia_kg_m2"].items()})
