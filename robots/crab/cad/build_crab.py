"""Crab - parametric FreeCAD model of the radial hexapod (physics-first).

Run headless:   freecadcmd robots/crab/cad/build_crab.py
(Optional env:  CRAB_PHONE_TILT=<deg, top tilted forward>, CRAB_BUILD=<scratch dir for render meshes>)

Frames (REP-103, millimetres here, metres in the exports):
  base_link   origin = centre of the round body (half-way up the shell), x forward, y left, z up.
  legN_coxa   origin on the coxa servo axis (vertical) at the horn face under the belly, rotated by the
              leg angle (x points radially out).  Joint axis +z, 0 = leg points radially out.
  legN_femur  origin on the femur servo axis, coxa_len out and femur_dz down.  Axis -y: + lifts the thigh.
  legN_tibia  origin on the knee (tibia servo axis), femur_len along the femur.  Axis +y: + folds the
              shank down.  All joints 0 = leg straight and flat ("fully stretched").
  foot        tibia_len along the tibia = centre of the rubber foot cap (radius foot_r); the tip is
              foot_r further out, so stretched tip circle radius = r_coxa + coxa + femur + tibia + foot_r.

Outputs (next to this file unless noted):
  Crab.FCStd, mass_properties.json
  $CRAB_BUILD/parts/*.stl + parts.json  (per-part meshes in LINK frames, mm, for render.py; scratch)
  ../meshes/{base_link,coxa,femur,tibia}.stl   (STL in METRES, link frames, decimated)

Masses: purchased parts use datasheet masses (robot.yaml components), printed parts use
volume x PLA/TPU density x (shell + infill) fraction. Inertias from the solids (OCC MatrixOfInertia
about each solid's CoM scaled to the part mass), combined per link with the parallel-axis theorem.
"""
import json
import math
import os

import FreeCAD as App
import Part
import Mesh
import MeshPart

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
if not os.path.exists(os.path.join(HERE, "build_crab.py")):
    HERE = os.path.join(os.getcwd(), "robots", "crab", "cad")
ROBOT = os.path.dirname(HERE)
BUILD = os.environ.get("CRAB_BUILD", os.path.join(HERE, "build"))

# --------------------------------------------------------------------------- parameters
P = dict(
    body_d=170.0, body_h=55.0, wall=2.4,          # round shell: diameter, height (z = +-27.5), wall
    rim_h=7.0, rim_proud=1.6,                     # ember bumper band around the equator
    pod_x=80.0, pod_y=66.0, pod_h=32.0,           # belly pod (battery) under the shell
    leg_angles_deg=[30.0, 90.0, 150.0, 210.0, 270.0, 330.0],
    r_coxa=70.0,                                  # coxa servo axis radius
    coxa_len=45.0, femur_dz=-16.5,                # coxa axis -> femur axis
    femur_len=80.0, tibia_len=112.0, foot_r=8.0,  # knee -> foot-cap centre; tip = +foot_r
    servo_L=45.2, servo_W=24.7, servo_H=35.0, servo_shaft=11.0, servo_mass=55.0,
    horn_r=10.0, horn_t=3.0,
    phone_h=146.7, phone_w=71.5, phone_t=7.65, phone_mass=174.0,
    phone_tilt_deg=float(os.environ.get("CRAB_PHONE_TILT", 15.0)),   # top tilts forward: camera looks down-ahead
    hinge_z=40.0, phone_x=-2.0,
    battery_mass=150.0,
    pla_density=1.24e-3, tpu_density=1.21e-3,     # g/mm^3
    infill=0.25, shell=0.8,
)
P["stretched_tip_radius"] = P["r_coxa"] + P["coxa_len"] + P["femur_len"] + P["tibia_len"] + P["foot_r"]
ZT, ZB = P["body_h"] / 2.0, -P["body_h"] / 2.0
RB = P["body_d"] / 2.0

C = dict(  # colours (sRGB hex), Flamy design language
    body="#B9B3A8", body2="#A8A196", body3="#C7C1B6", ember="#FF5B1F", servo="#2E2F32", servo2="#1C1C1E",
    horn="#A9AEB3", metal="#A9AEB3", pcb="#1F2A24", pcb_blue="#1D3557", chip="#111111", battery="#2E4A6B",
    phone="#2A2C31", screen="#070708", eye="#FFF4E8", rubber="#222222", lens="#0E0F12", label="#F2EEE8",
)

PARTS = []  # dict(name, link, shape, mass_g, color, material, render_only, note)


def add(name, link, shape, color, mass=None, material="PLA", note="", render_only=False):
    PARTS.append(dict(name=name, link=link, shape=shape, color=color, mass=mass, material=material,
                      note=note, render_only=render_only))


# --------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def edges_parallel(shape, axis):
    a = {"x": V(1, 0, 0), "y": V(0, 1, 0), "z": V(0, 0, 1)}[axis]
    out = []
    for e in shape.Edges:
        if e.Curve.TypeId != "Part::GeomLine":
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
        b = soften(b, soft)
    return b


def soften(shape, r):
    try:
        return shape.makeFillet(r, shape.Edges)
    except Exception:
        return shape


def cyl(r, h, base, d):
    return Part.makeCylinder(r, h, V(*base), V(*d))


def fuse(shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    try:
        return s.removeSplitter()
    except Exception:
        return s


def cut(s, tools):
    for t in tools:
        s = s.cut(t)
    return s


def rot_z(shape, deg):
    s = shape.copy()
    s.rotate(V(0, 0, 0), V(0, 0, 1), deg)
    return s


def fillet_circles(shape, r, pred):
    try:
        es = [e for e in shape.Edges if e.Curve.TypeId == "Part::GeomCircle" and pred(e)]
        return shape.makeFillet(r, es) if es else shape
    except Exception:
        return shape


def link_plate(x0, x1, r0, r1, y0, y1, hole0=0.0, hole1=0.0):
    """Tapered 'bone' plate in the XZ plane: discs of radius r0 at x0 and r1 at x1 joined by tangents,
    extruded along y from y0 to y1 (the classic servo-link side plate)."""
    t = y1 - y0
    d0 = cyl(r0, t, (x0, y0, 0), (0, 1, 0))
    d1 = cyl(r1, t, (x1, y0, 0), (0, 1, 0))
    L = x1 - x0
    s = (r0 - r1) / L
    c = math.sqrt(max(1e-9, 1 - s * s))
    pts = [V(x0 + r0 * s, y0, r0 * c), V(x1 + r1 * s, y0, r1 * c), V(x1 + r1 * s, y0, -r1 * c), V(x0 + r0 * s, y0, -r0 * c)]
    web = Part.Face(Part.makePolygon(pts + [pts[0]])).extrude(V(0, t, 0))
    p = d0.fuse([d1, web])
    if hole0:
        p = p.cut(cyl(hole0, t + 2, (x0, y0 - 1, 0), (0, 1, 0)))
    if hole1:
        p = p.cut(cyl(hole1, t + 2, (x1, y0 - 1, 0), (0, 1, 0)))
    return p.removeSplitter()


def ellipse_wire(x, zc, ry, rz, n=36):
    """Closed periodic B-spline ellipse in the plane x = const, centred (x, 0, zc), half-axes ry, rz."""
    pts = [V(x, ry * math.cos(2 * math.pi * k / n), zc + rz * math.sin(2 * math.pi * k / n)) for k in range(n)]
    bs = Part.BSplineCurve()
    bs.interpolate(pts, PeriodicFlag=True)
    return Part.Wire(bs.toShape())


def servo(link, name, place, horn=True, idler=True):
    """Feetech STS3215 (45.2 x 24.7 x 35 mm, 55 g) in its own frame: output shaft on the +z axis at
    the origin, case top face at z = -0.5 (horn above), case spans x in [-(L-shaft), shaft],
    y in [-W/2, W/2], z in [-H-0.5, -0.5].  `place(shape)` maps it into the link frame."""
    L, W, H, s = P["servo_L"], P["servo_W"], P["servo_H"], P["servo_shaft"]
    z1 = -0.5
    z0 = z1 - H
    case = rbox(s - L, s, -W / 2, W / 2, z0 + 4.5, z1 - 4.0, 2.0, "z")          # middle (dark grey)
    top = rbox(s - L, s, -W / 2, W / 2, z1 - 4.0, z1, 2.0, "z")                    # top cap (black)
    bot = rbox(s - L, s, -W / 2, W / 2, z0, z0 + 4.5, 2.0, "z")                    # bottom cap (black)
    ears = fuse([rbox(s - L - 3.5, s - L + 0.5, -W / 2, W / 2, z1 - 12.5, z1 - 9.5, 1.0, "z"),
                 rbox(s - 0.5, s + 3.5, -W / 2, W / 2, z1 - 12.5, z1 - 9.5, 1.0, "z")])
    ears = ears.cut(fuse([cyl(1.4, 6, (s - L - 1.6, sy * 7.5, z1 - 13.5), (0, 0, 1)) for sy in (-1, 1)] +
                         [cyl(1.4, 6, (s + 1.6, sy * 7.5, z1 - 13.5), (0, 0, 1)) for sy in (-1, 1)]))
    boss = cyl(6.0, 1.2, (0, 0, z1), (0, 0, 1))
    conn = box(s - L + 4, s - L + 14, -6, 6, z0 + 6, z0 + 13).cut(box(s - L + 3, s - L + 15, -4, 4, z0 + 7, z0 + 12))
    label = box(s - L + 8, s - 6, W / 2 - 0.05, W / 2 + 0.15, z0 + 9, z0 + 21)
    m = P["servo_mass"]
    vt = case.Volume + top.Volume + bot.Volume
    add(f"{name}_case", link, place(case.fuse(conn)), C["servo"], mass=m * 0.80 * case.Volume / vt + 0.0, material="servo",
        note="Feetech STS3215 12 V 19 kg.cm serial bus servo")
    add(f"{name}_caps", link, place(fuse([top, bot, ears, boss])), C["servo2"],
        mass=m * 0.80 * (top.Volume + bot.Volume) / vt, material="servo")
    add(f"{name}_label", link, place(label), C["label"], mass=0.0, render_only=True)
    # gears/motor lumped: remaining 20 % of the mass on the shaft axis inside the case
    add(f"{name}_gearbox", link, place(cyl(5.0, H - 6, (0, 0, z0 + 3), (0, 0, 1))), C["servo"], mass=m * 0.17,
        material="steel", render_only=False)
    if horn:
        h = cyl(P["horn_r"], P["horn_t"], (0, 0, z1 + 1.2), (0, 0, 1))
        h = h.cut(fuse([cyl(1.1, 5, (7.0 * math.cos(a), 7.0 * math.sin(a), z1), (0, 0, 1))
                        for a in [k * math.pi / 2 + math.pi / 4 for k in range(4)]] + [cyl(1.6, 6, (0, 0, z1), (0, 0, 1))]))
        add(f"{name}_horn", link, place(h), C["horn"], mass=m * 0.03, material="Al")


# =========================================================================== BASE (round body)
wall = P["wall"]
# --- outer puck, split at the equator into a belly shell and a lid, ember bumper band between them
puck = cyl(RB, P["body_h"], (0, 0, ZB), (0, 0, 1))
puck = fillet_circles(puck, 13.0, lambda e: True)
inner = cyl(RB - wall, P["body_h"] - 2 * wall, (0, 0, ZB + wall), (0, 0, 1))
inner = fillet_circles(inner, 11.0, lambda e: True)
shell = puck.cut(inner)
rh = P["rim_h"] / 2
lower = shell.common(box(-200, 200, -200, 200, ZB - 1, -rh))
upper = shell.common(box(-200, 200, -200, 200, rh, ZT + 1))
# belly: horn holes for the six coxa servos + vents
holes = []
for a in P["leg_angles_deg"]:
    ca, sa = math.cos(math.radians(a)), math.sin(math.radians(a))
    holes.append(cyl(11.0, 10, (P["r_coxa"] * ca, P["r_coxa"] * sa, ZB - 2), (0, 0, 1)))
lower = cut(lower, holes)
add("shell_belly", "base_link", lower, C["body"], note="printed lower shell (PETG/PLA)")
# lid: shallow concentric grooves + the cradle pedestal boss + an LED window
lid_tools = []
for rr in (58.0, 66.0):
    ring = cyl(rr + 0.8, 3, (0, 0, ZT - 0.6), (0, 0, 1)).cut(cyl(rr - 0.8, 3, (0, 0, ZT - 0.6), (0, 0, 1)))
    lid_tools.append(ring.common(box(-200, -24, -200, 200, ZT - 1, ZT + 2)))
upper = cut(upper, lid_tools)
add("shell_lid", "base_link", upper, C["body3"], note="printed lid; cradle pedestal screws through it")
# ember bumper band at the equator (TPU), slightly proud
band = cyl(RB + P["rim_proud"], P["rim_h"], (0, 0, -rh), (0, 0, 1)).cut(cyl(RB - wall - 0.6, P["rim_h"] + 2, (0, 0, -rh - 1), (0, 0, 1)))
band = fillet_circles(band, 1.4, lambda e: e.Curve.Radius > RB)
add("rim_bumper", "base_link", band, C["ember"], material="TPU", note="ember TPU bumper band")
# little grip notches on the band at the front (orientation cue) and the power switch at the rear
notch = fuse([rot_z(box(RB - 0.5, RB + 3, -1.0, 1.0, -rh - 1, rh + 1), d) for d in (-6, 0, 6)])
PARTS[-1]["shape"] = PARTS[-1]["shape"].cut(notch)
sw = rbox(-RB - 3.2, -RB + 3.0, -9, 9, -2.5, 2.5, 1.6, "x")
add("power_switch", "base_link", sw.cut(box(-RB - 2, -RB + 5, -6, 6, -1.0, 1.0)).fuse(box(-RB - 3.6, -RB - 2.0, 1.5, 5.5, -1.6, 1.6)),
    C["servo2"], mass=3.0, material="PA", note="slide power switch, rear")

# --- belly pod (battery tray) under the shell
pz0, pz1 = ZB - P["pod_h"], ZB + 2.0
pod = rbox(-P["pod_x"] / 2, P["pod_x"] / 2, -P["pod_y"] / 2, P["pod_y"] / 2, pz0, pz1, 16.0, "z")
try:
    pod = pod.makeFillet(5.0, [e for e in pod.Edges if abs(e.BoundBox.ZMax - pz0) < 1e-3 and abs(e.BoundBox.ZMin - pz0) < 1e-3])
except Exception:
    pass
pod_in = rbox(-P["pod_x"] / 2 + 2, P["pod_x"] / 2 - 2, -P["pod_y"] / 2 + 2, P["pod_y"] / 2 - 2, pz0 + 2, pz1 + 1, 14.0, "z")
pod = pod.cut(pod_in)
pod = pod.cut(fuse([box(-P["pod_x"] / 2 + 14 + 9 * k, -P["pod_x"] / 2 + 17 + 9 * k, -P["pod_y"] / 2 + 12, P["pod_y"] / 2 - 12,
                        pz0 - 1, pz0 + 3) for k in range(6)]))                  # vent slots
add("belly_pod", "base_link", pod, C["body2"], note="battery tray / skid plate")
bat = rbox(-34, 34, -28.5, 28.5, pz0 + 2.2, pz0 + 2.2 + 18.6, 8.0, "y", soft=1.2)
add("battery_3s", "base_link", bat, C["battery"], mass=P["battery_mass"], material="Li-ion",
    note="3S1P 18650 11.1 V 3000 mAh")

# --- the six coxa servos inside the shell: shaft down at r_coxa, case long axis radial (inward)
z_case_bottom = ZB + wall + 0.3
for i, a in enumerate(P["leg_angles_deg"]):
    def place_coxa(sh, a=a):
        s = sh.copy()
        s.rotate(V(0, 0, 0), V(1, 0, 0), 180)                 # shaft points down (-z), y flips
        s.translate(V(0, 0, z_case_bottom - 0.5))              # case bottom face (was top) on the floor
        s.rotate(V(0, 0, 0), V(0, 0, 1), a)
        s.translate(V(P["r_coxa"] * math.cos(math.radians(a)), P["r_coxa"] * math.sin(math.radians(a)), 0))
        return s
    servo("base_link", f"coxa_servo{i}", place_coxa)
# z of the coxa horn underside (bottom of the horn after flipping) -> check against z_coxa
Z_HORN = (z_case_bottom - 0.5) - (-0.5 + 1.2 + P["horn_t"])   # horn underside after the flip
P["z_coxa"] = Z_HORN                                                    # coxa joint origin height

# --- electronics deck above the servos: ESP32-S3 DevKitC-1, bus servo adapter, buck, IMU
dz = ZB + wall + 0.3 + P["servo_H"] + 1.5
deck = cyl(64.0, 2.0, (0, 0, dz), (0, 0, 1))
deck = deck.cut(fuse([cyl(9.0, 4, (40 * math.cos(math.radians(a)), 40 * math.sin(math.radians(a)), dz - 1), (0, 0, 1))
                      for a in P["leg_angles_deg"]]))
add("deck", "base_link", deck, C["body2"])
dt = dz + 2.0
add("esp32s3_devkit", "base_link", box(-34.5, 34.5, -13.0, 13.0, dt + 3, dt + 4.6), C["pcb"], mass=9.0, material="FR4",
    note="ESP32-S3-DevKitC-1 N16R8")
add("esp32s3_module", "base_link", box(5, 23, -9, 9, dt + 4.6, dt + 7.8), C["metal"], mass=2.5, material="steel")
add("bus_adapter", "base_link", box(-24, 8, 16, 40, dt + 3, dt + 4.6), C["pcb_blue"], mass=8.0, material="FR4",
    note="half-duplex bus servo adapter (1 Mbaud)")
add("buck_mp1584", "base_link", box(-12, 10, -38, -21, dt + 3, dt + 4.6), C["pcb_blue"], mass=3.0, material="FR4",
    note="MP1584 12 V -> 5 V 3 A")
add("imu_mpu6050", "base_link", box(-8, 8, -10.5, 10.5, dt + 0.2, dt + 1.8), C["pcb_blue"], mass=2.5, material="FR4", note="MPU-6050 at the body centre")
IMU_Z = dt + 1.0
add("standoffs", "base_link", fuse([cyl(2.5, 3, (sx * 30, sy * 9, dt), (0, 0, 1)) for sx in (-1, 1) for sy in (-1, 1)]),
    C["metal"], mass=2.0, material="Al")
add("wiring_harness", "base_link", fuse([cyl(2.0, 40, (40 * math.cos(math.radians(a)) * 0.6, 40 * math.sin(math.radians(a)) * 0.6, dz - 30),
                                              (0, 0, 1)) for a in P["leg_angles_deg"][::2]]),
    "#2C2C2E", mass=45.0, material="Cu/PVC", note="servo daisy chain + power (lumped)")
add("fasteners_misc", "base_link", Part.makeSphere(4.0, V(0, 0, 0)), C["metal"], mass=30.0, material="steel",
    note="M2/M3 screws, nuts, bearings (lumped at the centre)")

# --- phone cradle: pedestal + knuckle hinge (axis y) + ember tray holding the phone landscape
hz, px = P["hinge_z"], P["phone_x"]
ped = cyl(24.0, hz - 7.0 - (ZT - 0.5), (0, 0, ZT - 0.5), (0, 0, 1))
ped = fillet_circles(ped, 2.0, lambda e: e.BoundBox.ZMax > ZT + 1)
knuck = fuse([rbox(-6.5, 6.5, sy * 15.5 - 5, sy * 15.5 + 5, hz - 8.0, hz, 2.0, "y").fuse(cyl(6.5, 10, (0, sy * 15.5 - 5, hz), (0, 1, 0)))
              for sy in (-1, 1)])
add("cradle_pedestal", "base_link", fuse([ped, knuck]).cut(cyl(1.6, 60, (0, -30, hz), (0, 1, 0))), C["body2"],
    note="pedestal with friction hinge, phone tilt -20..+35 deg")
add("tilt_knob", "base_link", cyl(7.0, 5, (0, 20.5, hz), (0, 1, 0)).fuse(cyl(1.5, 45, (0, -22, hz), (0, 1, 0))), C["servo2"],
    mass=4.0, material="steel", note="M3 thumbscrew = hinge pin")

ph, pw, pt = P["phone_h"], P["phone_w"], P["phone_t"]
xb = px + pt / 2.0          # phone back (rear camera) faces +x (forward)
xs = px - pt / 2.0          # screen faces -x (rear, towards the user)
zb = hz + 11.0              # phone bottom edge (landscape)
fr = 2.4
cam_c = (ph / 2 - 16.0, zb + pw - 16.0)    # (y, z) of the camera module centre (portrait top -> +y)


def tilt(sh):
    s = sh.copy()
    s.rotate(V(0, 0, hz), V(0, 1, 0), P["phone_tilt_deg"])
    return s


tray_in = rbox(xs - 0.2, xb + 0.2, -ph / 2 - 0.2, ph / 2 + 0.2, zb, zb + 90, 9.0, "x")
tray = rbox(xs - fr, xb + 1.6, -ph / 2 - fr, ph / 2 + fr, zb - fr - 1.5, zb + 24.0, 7.0, "x")
ends = fuse([rbox(xs - fr, xb + 1.6, sy * (ph / 2 + fr) - (12 if sy > 0 else 0), sy * (ph / 2 + fr) + (0 if sy > 0 else 12),
                  zb + 10, zb + pw + fr, 7.0, "x") for sy in (-1, 1)])
cradle = tray.fuse(ends).cut(tray_in)
cradle = cradle.cut(box(xs - fr - 1, xs + 0.1, -ph / 2 + 9, ph / 2 - 9, zb + 3.0, zb + 90))     # screen side open
cradle = cradle.cut(box(xb - 0.1, xb + 3, -ph / 2 + 20, ph / 2 - 20, zb + 5.0, zb + 90))       # back window
cradle = cradle.cut(rbox(xb - 0.1, xb + 4, cam_c[0] - 16, cam_c[0] + 16, cam_c[1] - 16, cam_c[1] + 16, 6.0, "x"))  # camera
cradle = cradle.cut(box(xs - 4, xb + 4, -7, 7, zb - 6, zb + 0.5))                                 # port slot
yoke = rbox(-6.5, 6.5, -10, 10, hz - 2, zb - fr - 1.0, 3.0, "y").fuse(cyl(6.5, 20, (0, -10, hz), (0, 1, 0)))
yoke = yoke.cut(cyl(1.6, 30, (0, -15, hz), (0, 1, 0)))
cradle = soften(cradle.fuse(yoke).removeSplitter(), 0.5)
add("phone_cradle", "base_link", tilt(cradle), C["ember"], note="ember PLA tilt cradle, landscape, rear camera forward")
phone = rbox(xs, xb, -ph / 2, ph / 2, zb, zb + pw, 10.5, "x")
phone = soften(phone, 1.2)
screen = rbox(xs - 0.15, xs + 0.05, -ph / 2 + 1.6, ph / 2 - 1.6, zb + 1.6, zb + pw - 1.6, 9.0, "x")
bump = rbox(xb, xb + 1.6, cam_c[0] - 14.5, cam_c[0] + 14.5, cam_c[1] - 14.5, cam_c[1] + 14.5, 5.0, "x")
lens_pos = [(cam_c[0] + 6.8 * k, cam_c[1] + 6.8 * k) for k in (-1, 1)]
lenses = fuse([cyl(5.6, 1.2, (xb + 1.6, yy, zz), (1, 0, 0)) for yy, zz in lens_pos])
glass = fuse([cyl(3.6, 0.3, (xb + 2.75, yy, zz), (1, 0, 0)) for yy, zz in lens_pos])
add("iphone13", "base_link", tilt(phone), C["phone"], mass=P["phone_mass"] - 6.0, material="phone",
    note="iPhone 13 146.7x71.5x7.65 mm, 174 g, landscape, screen to the rear")
add("iphone13_screen", "base_link", tilt(screen), C["screen"], mass=4.0, material="glass")
add("iphone13_cam_bump", "base_link", tilt(bump.fuse(lenses)), "#3A3D44", mass=2.0, material="glass")
add("iphone13_lens_glass", "base_link", tilt(glass), C["lens"], mass=0.0, render_only=True)
eyes = fuse([rbox(xs - 0.4, xs - 0.15, sy * 26 - 10, sy * 26 + 10, zb + 22, zb + 50, 9.0, "x") for sy in (-1, 1)])
add("face_eyes", "base_link", tilt(eyes), C["eye"], mass=0.0, render_only=True)
add("status_led", "base_link", cyl(2.2, 0.6, (RB - 16, 0, ZT - 0.3), (0, 0, 1)), C["ember"], mass=0.0, render_only=True)

# =========================================================================== LEG links (one leg, link frames)
L, W, H, s = P["servo_L"], P["servo_W"], P["servo_H"], P["servo_shaft"]
SHIFT_Y = (H + 1.0) / 2.0          # servo placed shaft-along-+y is shifted so its case is centred on y = 0
HORN_Y = SHIFT_Y + 0.7 + P["horn_t"] - 0.5 + 0.5   # +y face of the horn  (= 21.7)
PL0, PL1 = HORN_Y + 0.2, HORN_Y + 3.4              # side-plate y span (outside the horn / idler)
CASE_Y = H / 2.0                                    # case half-length along y (17.5)


def shaft_y(sh, at):
    """Servo frame (shaft +z) -> shaft along +y through point `at`, case centred on y = 0."""
    t = sh.copy()
    t.rotate(V(0, 0, 0), V(1, 0, 0), -90)
    t.translate(V(at[0], SHIFT_Y + at[1], at[2]))
    return t


# ---- coxa link: printed bracket under the coxa horn, carries the femur servo (shaft along +y)
fdz, cl = P["femur_dz"], P["coxa_len"]
servo("leg_coxa", "femur_servo", lambda sh: shaft_y(sh, (cl, 0, fdz)))
case_x0 = cl + s - L
case_ztop = fdz + W / 2
plate = rbox(-13.0, cl + s + 3.0, -15.0, 15.0, case_ztop + 0.15, 0.0, 12.0, "z")
plate = plate.fuse(cyl(13.0, -case_ztop - 0.15, (0, 0, case_ztop + 0.15), (0, 0, 1)))
plate = plate.cut(cyl(1.6, 10, (0, 0, -5), (0, 0, 1)))
web = rbox(case_x0 - 4.0, case_x0 - 0.2, -14.0, 14.0, fdz - W / 2 + 2.0, 0.0, 2.0, "x")
outer_web = rbox(cl + s + 0.2, cl + s + 3.0, -14.0, 14.0, fdz - 4.0, 0.0, 1.4, "x")
coxa_br = soften(fuse([plate, web, outer_web]), 0.8)
add("coxa_bracket", "leg_coxa", coxa_br, C["body"], note="printed coxa bracket")
Z_COXA_TOP = 0.0

# ---- femur link: fork on the femur servo (plates |y| in [PL0, PL1]) -> bridge -> top/bottom clamp plates
#      around the tibia servo case (|y| <= 17.5), so the tibia fork at the knee is free to use |y| in [PL0, PL1]
fl = P["femur_len"]
servo("leg_femur", "tibia_servo", lambda sh: shaft_y(sh, (fl, 0, 0)))
forks = [link_plate(0.0, 30.0, 14.0, 13.0, y0, y1, hole0=2.0) for y0, y1 in ((PL0, PL1), (-PL1, -PL0))]
bridge = rbox(27.0, 40.0, -PL1, PL1, -15.5, 15.5, 4.0, "x")
bridge = bridge.cut(rbox(26.0, 41.0, -CASE_Y + 3, CASE_Y - 3, -9.0, 9.0, 3.0, "x"))
clamp = [rbox(37.0, fl + s + 2.5, -CASE_Y + 1.0, CASE_Y - 1.0, zs * (W / 2 + 0.2), zs * (W / 2 + 3.2), 6.0, "z")
         for zs in (1, -1)]
clamp = [c if True else c for c in clamp]
fem = fuse(forks + [bridge] + [c if c.Volume > 0 else c for c in clamp])
fem = fem.cut(fuse([rbox(48.0, 72.0, -9.0, 9.0, -30, 30, 6.0, "z")]))          # lightening window in the clamps
fem = soften(fem, 0.6)
add("femur_link", "leg_femur", fem, C["body"], note="printed femur: fork + bridge + tibia-servo clamp")
add("femur_idler", "leg_femur", cyl(5.0, 4.4, (0, -CASE_Y - 4.4 + 0.2, 0), (0, 1, 0)), C["metal"], mass=3.0,
    material="steel", note="idler bearing on the femur servo back")
add("femur_cap", "leg_femur", cyl(9.0, 1.4, (0, PL1, 0), (0, 1, 0)), C["ember"], note="ember hub cap")

# ---- tibia link: fork on the knee + lofted crab-leg shank, ember tip, rubber foot cap
tl, fr_ = P["tibia_len"], P["foot_r"]
tforks = [link_plate(0.0, 26.0, 12.5, 11.0, y0, y1) for y0, y1 in ((PL0, PL1), (-PL1, -PL0))]
add_idler = cyl(5.0, 4.4, (0, -CASE_Y - 4.4 + 0.2, 0), (0, 1, 0))
sections = [(19.0, 0.0, 15.5, 12.0), (42.0, 3.5, 12.6, 10.6), (68.0, 3.8, 9.6, 8.4), (90.0, 1.6, 7.2, 6.6)]
try:
    shank = Part.makeLoft([ellipse_wire(*sct) for sct in sections], True, False)
except Exception as e:
    print("loft failed", e)
    shank = fuse([cyl(rz, 25, (x, 0, zc), (1, 0, 0)) for x, zc, ry, rz in sections[:-1]])
root = rbox(17.0, 30.0, -PL1, PL1, -10.0, 10.0, 4.0, "y")
try:
    ridge = Part.makeLoft([ellipse_wire(26.0, 9.5, 1.6, 1.0), ellipse_wire(46.0, 13.2, 2.2, 1.6),
                           ellipse_wire(70.0, 11.4, 1.8, 1.4), ellipse_wire(88.0, 7.6, 1.0, 0.8)], True, False)
except Exception:
    ridge = None
tib = fuse(tforks + [root, shank] + ([ridge] if ridge is not None else []))
tib = soften(tib, 0.5)
add("tibia_shank", "leg_tibia", tib, C["body"], note="printed tibia, crab-leg profile")
add("tibia_idler", "leg_tibia", add_idler.translate(V(0, 0, 0)) or add_idler, C["metal"], mass=3.0, material="steel")
add("knee_cap", "leg_tibia", cyl(8.5, 1.4, (0, PL1, 0), (0, 1, 0)), C["ember"], note="ember knee cap")
tip = Part.makeLoft([ellipse_wire(89.0, 1.6, 7.2, 6.6), ellipse_wire(99.0, 0.7, 6.5, 6.1), ellipse_wire(tl - 6.0, 0.0, 5.7, 5.7)],
                    True, False)
add("tibia_tip", "leg_tibia", tip, C["ember"], note="ember tapered tip")
cap = Part.makeSphere(fr_, V(tl, 0, 0)).fuse(Part.makeCone(5.5, fr_, 7.0, V(tl - 7.0, 0, 0), V(1, 0, 0)))
add("foot_cap", "leg_tibia", cap, C["rubber"], material="TPU", note="TPU foot cap (contact sphere r = foot_r)")

# =========================================================================== mass properties
def gprops(shape):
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


def printed_mass(shape, rho):
    Vv, _, _, A = gprops(shape)
    shell = min(Vv, A * P["shell"])
    return rho * (shell + P["infill"] * (Vv - shell))


for p in PARTS:
    if p["render_only"]:
        p["mass"] = 0.0
    elif p["mass"] is None:
        rho = P["tpu_density"] if p["material"] == "TPU" else P["pla_density"]
        p["mass"] = printed_mass(p["shape"], rho)


def link_props(link):
    ps = [p for p in PARTS if p["link"] == link and p["mass"] > 0]
    m = sum(p["mass"] for p in ps)
    G = {id(p): gprops(p["shape"]) for p in ps}
    com = [sum(p["mass"] * G[id(p)][1][i] for p in ps) / m for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p in ps:
        Vv, c, Ic, _ = G[id(p)]; k = p["mass"] / Vv
        d = [c[0] - com[0], c[1] - com[1], c[2] - com[2]]
        d2 = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += k * Ic[i][j] + p["mass"] * ((d2 if i == j else 0.0) - d[i] * d[j])
    I_si = [[I[i][j] * 1e-9 for j in range(3)] for i in range(3)]
    return dict(mass_kg=m / 1000.0, com_m=[c / 1000.0 for c in com],
                inertia_kg_m2=dict(ixx=I_si[0][0], iyy=I_si[1][1], izz=I_si[2][2],
                                   ixy=I_si[0][1], ixz=I_si[0][2], iyz=I_si[1][2]))


LINKS = ["base_link", "leg_coxa", "leg_femur", "leg_tibia"]
links = {l: link_props(l) for l in LINKS}
n_leg = len(P["leg_angles_deg"])
leg_mass = sum(links[l]["mass_kg"] for l in LINKS[1:])
M = links["base_link"]["mass_kg"] + n_leg * leg_mass

# whole-robot CoM in the stretched (all-zero) pose and in the nominal standing pose is computed by
# export_models.py / the sim (it needs FK); here the base + leg masses are summarised.
breakdown = {}
for p in PARTS:
    if p["mass"] <= 0:
        continue
    key = p["name"]
    for pre in ("coxa_servo", "femur_servo", "tibia_servo"):
        if key.startswith(pre):
            key = pre
    mult = n_leg if p["link"] != "base_link" else 1
    breakdown[key] = round(breakdown.get(key, 0.0) + p["mass"] * mult, 2)

tilt_r = math.radians(P["phone_tilt_deg"])


def tilt_pt(x, y, z):
    dx, dz = x, z - hz
    return [dx * math.cos(tilt_r) + dz * math.sin(tilt_r), y, hz - dx * math.sin(tilt_r) + dz * math.cos(tilt_r)]


phone_c = tilt_pt(px, 0.0, zb + pw / 2)
rear_cam = tilt_pt(xb + 1.6, lens_pos[1][0], lens_pos[1][1])
mp = dict(
    units="SI (kg, m, kg m^2); inertia about each link's CoM, axes = link axes",
    frame=("base_link origin = body centre (half-way up the shell), x forward (rear camera), y left, z up. "
           "Leg links are identical for all six legs (legN_coxa is rotated by leg_angles_deg[N] about z)."),
    params={k: v for k, v in P.items()},
    links=links,
    total=dict(mass_kg=M, leg_mass_kg=leg_mass, n_legs=n_leg,
               stretched_tip_radius_m=P["stretched_tip_radius"] / 1000.0,
               stretched_diameter_m=2 * P["stretched_tip_radius"] / 1000.0),
    kinematics=dict(
        leg_angles_deg=P["leg_angles_deg"],
        coxa_joint_xyz_m=[P["r_coxa"] / 1000.0, 0.0, P["z_coxa"] / 1000.0],
        femur_joint_xyz_m=[P["coxa_len"] / 1000.0, 0.0, P["femur_dz"] / 1000.0],
        tibia_joint_xyz_m=[P["femur_len"] / 1000.0, 0.0, 0.0],
        foot_xyz_m=[P["tibia_len"] / 1000.0, 0.0, 0.0], foot_radius_m=P["foot_r"] / 1000.0,
        axes=dict(coxa=[0, 0, 1], femur=[0, -1, 0], tibia=[0, 1, 0]),
        check=dict(z_horn_underside_mm=Z_HORN, coxa_bracket_top_mm=Z_COXA_TOP),
    ),
    frames=dict(
        imu_link=dict(xyz_m=[0.0, 0.0, IMU_Z / 1000.0], note="MPU-6050 on the deck at the body centre"),
        phone_link=dict(xyz_m=[c / 1000.0 for c in phone_c], tilt_deg=P["phone_tilt_deg"],
                        note="phone centre; landscape, screen faces -x (rear), top tilted forward by tilt_deg"),
        phone_rear_camera=dict(xyz_m=[c / 1000.0 for c in rear_cam], pitch_down_deg=P["phone_tilt_deg"],
                               note="iPhone 13 rear wide camera; looks along +x pitched down by the tilt"),
        hinge=dict(xyz_m=[0.0, 0.0, hz / 1000.0], axis=[0, 1, 0]),
    ),
    parts_g=breakdown,
)

# =========================================================================== outputs
os.makedirs(os.path.join(BUILD, "parts"), exist_ok=True)
os.makedirs(os.path.join(ROBOT, "meshes"), exist_ok=True)
with open(os.path.join(HERE, "mass_properties.json"), "w") as f:
    json.dump(mp, f, indent=2)

doc = App.newDocument("Crab")
try:
    import Spreadsheet  # noqa: F401
    sp = doc.addObject("Spreadsheet::Sheet", "Params")
    for i, (k, v) in enumerate(P.items()):
        sp.set(f"A{i + 1}", k); sp.set(f"B{i + 1}", str(v))
except Exception:
    pass
groups = {l: doc.addObject("App::DocumentObjectGroup", l) for l in LINKS}
for p in PARTS:
    o = doc.addObject("Part::Feature", p["name"])
    o.Shape = p["shape"]
    for prop, val in (("Link", p["link"]), ("Colour", p["color"]), ("Material", p["material"]), ("Note", p["note"])):
        o.addProperty("App::PropertyString", prop, "Crab"); setattr(o, prop, str(val))
    o.addProperty("App::PropertyFloat", "MassGrams", "Crab"); o.MassGrams = float(p["mass"])
    groups[p["link"]].addObject(o)
doc.recompute()
doc.saveAs(os.path.join(HERE, "Crab.FCStd"))

manifest = []
for i, p in enumerate(PARTS):
    fine = p["name"].startswith(("shell", "rim", "phone", "iphone", "face", "tibia", "foot"))
    msh = MeshPart.meshFromShape(Shape=p["shape"], LinearDeflection=0.2 if fine else 0.3, AngularDeflection=0.3)
    fn = f"{i:03d}_{p['name']}.stl"
    msh.write(os.path.join(BUILD, "parts", fn))
    manifest.append(dict(file=fn, name=p["name"], link=p["link"], color=p["color"], mass_g=round(p["mass"], 2),
                         render_only=p["render_only"], material=p["material"]))
with open(os.path.join(BUILD, "parts.json"), "w") as f:
    json.dump(manifest, f, indent=1)


def link_mesh(link, out, lin, ang):
    m = Mesh.Mesh()
    for p in PARTS:
        if p["link"] == link and not p["render_only"]:
            m.addMesh(MeshPart.meshFromShape(Shape=p["shape"], LinearDeflection=lin, AngularDeflection=ang))
    mat = App.Matrix(); mat.scale(0.001, 0.001, 0.001)
    m.transform(mat)
    m.write(out)
    return m.CountFacets


nf = {}
for link, fn in (("base_link", "base_link.stl"), ("leg_coxa", "coxa.stl"), ("leg_femur", "femur.stl"), ("leg_tibia", "tibia.stl")):
    nf[fn] = link_mesh(link, os.path.join(ROBOT, "meshes", fn), 0.8 if link == "base_link" else 0.5, 0.6)

print("CRAB mass %.1f g (base %.1f g, leg %.1f g x %d)  stretched diameter %.1f mm  facets %s"
      % (M * 1000, links["base_link"]["mass_kg"] * 1000, leg_mass * 1000, n_leg, 2 * P["stretched_tip_radius"], nf))
print("checks: horn underside z = %.2f mm (z_coxa param %.2f); coxa bracket top in coxa frame = %.2f mm (should be 0)"
      % (Z_HORN, P["z_coxa"], Z_COXA_TOP))
for l, v in links.items():
    print(l, round(v["mass_kg"] * 1000, 1), "g", [round(c * 1000, 2) for c in v["com_m"]],
          {k: "%.3e" % x for k, x in v["inertia_kg_m2"].items()})
