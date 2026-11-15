"""Rover 6 - parametric FreeCAD model: six flat drum wheels on a rocker-bogie with servo hips and 4 steered corners.

Run headless:   freecadcmd robots/rover6/cad/build_rover6.py
(Optional env:  ROVER6_GEOM='{"wheel_d": 84, ...}', ROVER6_BOGIE=rear)

Dimensions and the kinematic tree live in rover6_geometry.py (shared with export_models.py and the sim), so the CAD,
URDF and MJCF always agree.  Frame: base_link origin on the centreline at the hip axis, x forward (mast / camera),
y left, z up, millimetres.

Each link TYPE is modelled once in its own link frame on the LEFT side (base, rocker, bogie, steer, wheel) and
mirrored (y -> -y) for the right side.  Outputs (next to this file unless noted):
  Rover6.FCStd                        parametric document (all 15 links placed at zero pose)
  mass_properties.json                per link type + all 15 links, frames, BOM masses
  build/parts/*.stl + build/parts.json   per-part render meshes in LINK frames (scratch, for render.py)
  ../meshes/{base_link,rocker_*,bogie_*,steer_*,wheel_*}.stl   link meshes in METRES (URDF/MJCF visuals)

Masses: purchased parts use datasheet masses (robot.yaml components), printed parts use volume x PLA/TPU density x
(shell + infill) fraction; inertias from the OCC solids, combined per link with the parallel-axis theorem.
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
if not os.path.exists(os.path.join(HERE, "build_rover6.py")):
    HERE = os.path.join(os.getcwd(), "robots", "rover6", "cad")
sys.path.insert(0, HERE)
import rover6_geometry as G  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "parts", "tt_motor"))
import tt_motor as TT  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "parts", "sts3215"))
import sts3215 as STS  # noqa: E402

ROBOT = os.path.dirname(HERE)
BUILD = os.environ.get("ROVER6_BUILD", os.path.join(HERE, "build"))
P = G.P
R = G.wheel_r()
TREE = G.tree()
FRONT_BOGIE = bool(P["bogie_front"])

C = dict(  # colours (sRGB hex) - Perceptx design language (warm grey + ember)
    body="#B9B3A8", body2="#A8A196", deck="#C4BEB3", ember="#FF5B1F", tire="#2B2A29", motor="#3B3C3F",
    motor_cap="#1C1C1E", metal="#A9AEB3", brass="#B89B5E", pcb="#1F2A24", pcb_blue="#1D3557",
    pcb_green="#1E5B3A", chip="#111111", battery="#2E4A6B", phone="#2A2C31", screen="#070708",
    eye="#FFF4E8", lens="#0E0F12", lamp="#FFF1DA", servo="#2B2D31", horn="#D9DCE0",
)

C.update(TT.COLORS)

PARTS = []   # dict(name, link(type), shape, color, mass, material, render_only, note)


def add(name, link, shape, color, mass=None, material="PLA", note="", render_only=False):
    PARTS.append(dict(name=name, link=link, shape=shape, color=color, mass=mass, material=material,
                      note=note, render_only=render_only))


# ----------------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, h, base, d):
    return Part.makeCylinder(r, h, V(*base), V(*d))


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


def fuse(shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    return s.removeSplitter()


def cut(s, tools):
    for t in tools:
        s = s.cut(t)
    return s


def hull2d(circles, n=36):
    pts = []
    for (cx, cz, r) in circles:
        for k in range(n):
            a = 2 * math.pi * k / n
            pts.append((cx + r * math.cos(a), cz + r * math.sin(a)))
    pts = sorted(set((round(x, 4), round(z, 4)) for x, z in pts))

    def crs(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and crs(lo[-2], lo[-1], p) <= 0:
            lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and crs(hi[-2], hi[-1], p) <= 0:
            hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def xz_plate(circles, y0, y1, n=36):
    """Extrude the hull of circles (x, z, r) between y0 and y1."""
    pts = hull2d(circles, n)
    w = Part.makePolygon([V(x, y0, z) for x, z in pts] + [V(pts[0][0], y0, pts[0][1])])
    return Part.Face(w).extrude(V(0, y1 - y0, 0))


def slot_xz(p0, p1, r, y0, y1):
    return xz_plate([(p0[0], p0[1], r), (p1[0], p1[1], r)], y0, y1, 24)


def rot_y(shape, deg, centre):
    s = shape.copy()
    s.rotate(V(*centre), V(0, 1, 0), deg)
    return s


def node(name):
    return next(n for n in TREE if n["name"] == name)


# Feetech STS3215 serial bus servo: the shared model in robots/parts/sts3215 (no ears; it is screwed through the
# eight 2 mm self-tapping holes in its output and idler faces).  Rover 6 uses the 7.4 V variant on its 2S pack.
SERVO = STS.VARIANTS[P["servo_variant"]]
SERVO_NOTE = SERVO["name"]
SCREW_D = 2.2                        # clearance hole for the ST2.0 case screws
SAD_T, SAD_W = 3.0, 2.6              # steering saddle: plate thickness on the idler face, flank wall thickness
FIT = 0.3                            # printed part to servo case


def sts3215(name, link, pl, note):
    """One servo placed by pl = STS.place(...).  Without horns here: the steering horn is a part of the steer link
    (steer_horn) and the hip horn is drawn with the hip servo; no rear horn is fitted on this robot."""
    for nm, sh, col, mass, mat in STS.parts(pl, horn=False, rear_horn=False):
        add(f"{name}_{nm if nm != 'connector' else 'conn'}", link, sh,
            {"case": C["servo"], "caps": C["motor_cap"], "connector": STS.COLORS["sts_conn"]}[nm], mass=mass,
            material=mat, note=note if nm == "case" else "")


def idler_plate(x0, x1, half_w):
    """Printed plate that sits on the idler-face rails of a servo (servo local frame): window for the board cover,
    the two bus plugs and their cables, a hole for the rear boss, four holes for the ST2.0 screws."""
    z0, z1 = STS.Z_BOTTOM_RAIL - SAD_T, STS.Z_BOTTOM_RAIL
    pl = rbox(x0, x1, -half_w, half_w, z0, z1, 2.0, "z")
    tools = [rbox(-30.2, -11.2, -STS.CONN_Y - 0.6, STS.CONN_Y + 0.6, z0 - 1, z1 + 1, 1.0, "z"),
             cyl(4.2, SAD_T + 2, (0, 0, z0 - 1), (0, 0, 1))]
    tools += [cyl(SCREW_D / 2, SAD_T + 2, (x, y, z0 - 1), (0, 0, 1)) for x, y, _ in STS.mount_holes("bottom")]
    return cut(pl, tools)


def screw_heads(pl, pts, direction, d=3.8, h=1.3):
    """Pan heads of the ST2.0 screws at local points pts, standing out along local `direction` (+1 / -1 in z)."""
    return pl(fuse([cyl(d / 2, h, (x, y, z if direction > 0 else z - h), (0, 0, 1)) for x, y, z in pts]))


# =========================================================================== BASE LINK (body)
L0, L1 = -P["body_l"] / 2, P["body_l"] / 2
HW = P["body_w"] / 2
Z0 = P["body_z0"]
Z1 = Z0 + P["body_h"]
DECK_T = 2.4
ZD = Z1 - DECK_T
CR = P["corner_r"]
WALL = P["wall"]

HIP_Y = HW - 4.5                                # |y| of the hip horn's outer face (the rocker sleeve bolts on here)
HIP_ARM = 6.0                                   # hip cradle flank thickness
HIP_BOLTS = [(hx, hz) for hx in (-29.0, 24.0) for hz in (-(STS.W / 2 + FIT + HIP_ARM / 2), STS.W / 2 + FIT + HIP_ARM / 2)]
outer = rbox(L0, L1, -HW, HW, Z0, ZD, CR, "z")
try:
    outer = outer.makeFillet(5.0, [e for e in outer.Edges if abs(e.BoundBox.ZMax - Z0) < 1e-6 and abs(e.BoundBox.ZMin - Z0) < 1e-6])
except Exception:
    pass
inner = rbox(L0 + WALL, L1 - WALL, -HW + WALL, HW - WALL, Z0 + WALL, ZD + 5, CR - WALL, "z")
shell = outer.cut(inner)
# hip bosses outside the side walls (6806 thin bearing seats) + inner ribs around the hip servos
hip_out = []
for sy in (-1, 1):
    hip_out.append(cyl(24.0, 10.0, (0, sy * HW, 0), (0, sy, 0)))
    hip_out.append(rbox(-38, 31, sy * (HW - WALL), sy * (HW - 6.0), -21, 21, 3.0, "y"))       # pad the hip cradle bolts to
shell = fuse([shell] + hip_out)
tools = []
for sy in (-1, 1):
    tools.append(cyl(21.0, 9.0, (0, sy * (HW + 2.0), 0), (0, sy, 0)))              # bearing seat
    tools.append(cyl(15.6, 30.0, (0, sy * (HW - 12.0), 0), (0, sy, 0)))             # sleeve bore through the wall
    for hx, hz in HIP_BOLTS:                                                        # 4 x M3 from outside into the hip cradle
        tools.append(cyl(1.7, 12.0, (hx, sy * (HW - 8.0), hz), (0, sy, 0)))
for k in range(4):                                                                  # rear cooling slots
    zz = Z0 + 18 + 8 * k
    tools.append(box(L0 - 1, L0 + WALL + 1, -36, 36, zz, zz + 3.5))
shell = cut(shell, tools)
add("body_shell", "base", shell, C["body"], note="printed PLA tub, 2 mm walls, hip bearing seats")
for sy in (-1, 1):
    brg = cyl(21.0, 7.0, (0, sy * (HW + 2.0), 0), (0, sy, 0)).cut(cyl(15.0, 20, (0, sy * HW, 0), (0, sy, 0)))
    add(f"hip_bearing_{'l' if sy > 0 else 'r'}", "base", brg, C["metal"], mass=14.0, material="steel",
        note="6806-2RS thin bearing 30x42x7 (hip)")
    # hip servo inside the tub, output along +-y at the hip axis, case running back.  It sits in a printed U cradle:
    # a plate on its idler face (4 x ST2.0 x 6 from the idler side, on the bench) with two flanks along the case
    # sides that reach the pad on the tub wall, where 4 x M3 x 10 from OUTSIDE the tub go into heat-set inserts.
    sd = "l" if sy > 0 else "r"
    hp = STS.place((0, sy * HIP_Y, 0), (0, sy, 0), (-1, 0, 0))
    sts3215(f"hip_servo_{sd}", "base", hp, SERVO_NOTE + " hip servo (rocker), id " + ("1" if sy > 0 else "2"))
    add(f"hip_servo_{sd}_horn", "base", hp(STS.solids()["horn"]), C["horn"], mass=3.0, material="aluminium",
        note="STS3215 output horn (25T), M3 x 6 centre screw")
    z_pad = STS.HORN_FACE - (HIP_Y - (HW - 6.0))             # servo-local z of the pad's inner face
    yw = STS.W / 2 + FIT
    cradle = fuse([idler_plate(-STS.FAR - FIT, STS.NEAR + FIT, yw + HIP_ARM)]
                  + [rbox(-STS.FAR - FIT, 28.5, s2 * yw, s2 * (yw + HIP_ARM), STS.Z_BOTTOM_RAIL - SAD_T, z_pad, 1.5, "y")
                     for s2 in (-1, 1)])
    cradle = cut(cradle, [cyl(2.0, 6.0, (hx, hz, z_pad - 5.5), (0, 0, 1)) for hx, hz in HIP_BOLTS])   # insert pockets
    add(f"hip_cradle_{sd}", "base", hp(cradle), C["body2"],
        note="printed hip servo cradle: plate on the servo's idler face + two flanks bolted to the tub wall")
    add(f"hip_cradle_{sd}_screws", "base", fuse([
        screw_heads(hp, [(x, y, z - SAD_T) for x, y, z in STS.mount_holes("bottom")], -1),
        hp(fuse([cyl(2.75, 2.0, (hx, hz, z_pad + 6.0), (0, 0, 1)).fuse(cyl(1.5, 10.0, (hx, hz, z_pad - 4.0), (0, 0, 1)))
                 for hx, hz in HIP_BOLTS]))]), C["metal"], mass=3.0, material="steel",
        note="4 x ST2.0 x 6 self-tapping (cradle to servo) + 4 x M3 x 10 and heat-set inserts (tub wall to cradle)")

# top deck with a hatch seam, vents and the status window
deck = rbox(L0, L1, -HW, HW, ZD, Z1, CR, "z")
try:
    deck = deck.makeFillet(1.6, [e for e in deck.Edges if abs(e.BoundBox.ZMin - Z1) < 1e-6 and abs(e.BoundBox.ZMax - Z1) < 1e-6])
except Exception:
    pass
EH = (-52.0, 62.0)
deck = deck.cut(rbox(EH[0] - 1.2, EH[1] + 1.2, -66.2, 66.2, ZD - 1, Z1 + 1, 10.0, "z"))
add("top_deck", "base", deck, C["deck"], note="printed lid")
eh = rbox(EH[0], EH[1], -65, 65, ZD, Z1 + 0.6, 9.0, "z")
eh = cut(eh, [rbox(EH[0] + 12 + 9 * k, EH[0] + 16 + 9 * k, -42, 42, ZD - 1, Z1 + 2, 2.0, "z") for k in range(7)])
add("electronics_hatch", "base", eh, C["body2"], note="electronics hatch, vents over the drivers")
add("status_window", "base", rbox(EH[1] - 18, EH[1] - 7, -5, 5, Z1 + 0.6, Z1 + 1.2, 2.5, "z"), C["ember"], mass=0.3)
for xx in (EH[0] + 6, EH[1] - 6):
    for yy in (-58.0, 58.0):
        add(f"screw_{xx:+.0f}_{yy:+.0f}", "base", cyl(2.4, 0.5, (xx, yy, Z1 + 0.6), (0, 0, 1)), C["metal"], mass=0.0,
            render_only=True)

# rear battery pod (Curiosity's RTG, in spirit): finned box on the rear deck holding the 2S pack
PX0, PX1, PZ1 = L0 - 10.0, L0 + 62.0, Z1 + 30.0
pod = rbox(PX0, PX1, -32, 32, Z1, PZ1, 8.0, "x", soft=1.0)
pod = pod.cut(rbox(PX0 + 2.4, PX1 - 2.4, -29.6, 29.6, Z1 - 1, PZ1 - 2.4, 6.0, "x"))
fins = [rbox(PX0 + 6, PX1 - 6, yy - 1.2, yy + 1.2, PZ1 - 1, PZ1 + 6.0, 1.0, "x") for yy in (-24, -12, 0, 12, 24)]
add("battery_pod", "base", fuse([pod] + fins), C["body2"], note="printed rear battery pod with cooling fins")
add("battery_pod_cap", "base", rbox(PX0 - 2.0, PX0 + 0.5, -26, 26, Z1 + 4, PZ1 - 4, 5.0, "x", soft=0.6), C["ember"], mass=2.0)
add("battery_2s", "base", rbox(PX0 + 4, PX1 - 4, -20, 20, Z1 + 2, Z1 + 22, 4.0, "x", soft=1.0), C["battery"],
    mass=P["battery_mass"], material="Li-ion", note="2S1P 18650 7.4 V 3000 mAh pack")
sw = rbox(L0 - 2.5, L0 + 0.5, 46, 66, Z0 + 14, Z0 + 28, 2.5, "x")
add("kill_switch", "base", sw, C["ember"], mass=3.0, material="PA", note="KCD1 rocker, main power")
add("usb_c", "base", rbox(L0 - 0.8, L0 + 0.5, -66, -56, Z0 + 18, Z0 + 22, 1.5, "x"), C["motor_cap"], mass=0.0, render_only=True)
# deck antenna (Curiosity's high-gain antenna, here the Wi-Fi / BLE antenna cover)
ant = cyl(16.0, 3.0, (-30, -58, Z1 + 14), (0, 0, 1)).fuse(cyl(3.0, 14.0, (-30, -58, Z1), (0, 0, 1)))
add("antenna_disc", "base", soften(ant, 0.6), C["ember"], note="printed antenna cover on a post (ESP32-S3 external antenna)")

# front face: headlights + ember light bar
for sy in (-1, 1):
    bez = cyl(8.0, 2.0, (L1 - 0.5, sy * 50.0, Z0 + 52.0), (1, 0, 0)).cut(cyl(5.8, 5, (L1, sy * 50.0, Z0 + 52.0), (1, 0, 0)))
    add(f"headlight_bezel_{'l' if sy > 0 else 'r'}", "base", bez, C["motor_cap"], mass=0.5)
    add(f"headlight_{'l' if sy > 0 else 'r'}", "base", cyl(5.8, 1.0, (L1 - 0.5, sy * 50.0, Z0 + 52.0), (1, 0, 0)), C["lamp"],
        mass=0.5, note="warm-white LED")
add("front_bar", "base", rbox(L1 - 1.0, L1 + 1.2, -28, 28, Z0 + 20, Z0 + 24, 2.0, "x"), C["ember"], mass=0.5)

# --- mast + landscape phone head (rear camera forward, screen faces back toward the user)
mx, mh = P["mast_x"], P["mast_h"]
mast = cyl(11.0, mh, (mx, 0, Z1), (0, 0, 1))
mast = mast.fuse(Part.makeCone(20.0, 11.0, 12.0, V(mx, 0, Z1), V(0, 0, 1)))
add("mast", "base", soften(mast, 0.8), C["body"], note="printed mast tube, cable inside")
add("mast_collar", "base", cyl(12.5, 5.0, (mx, 0, Z1 + mh - 14), (0, 0, 1)), C["ember"], mass=1.5)
pw, ph, pt = P["phone_h"], P["phone_w"], P["phone_t"]    # landscape: long side along y, short side up
tilt = P["phone_tilt"]
piv = (mx, 0.0, Z1 + mh)                         # head hinge on the mast top
pb = Z1 + mh + 12.0                              # phone bottom edge (before tilt)
xs, xb = mx - pt / 2, mx + pt / 2                # screen (rear, -x) / back (front, +x, cameras)
wall = 2.6
frame_o = rbox(xs - 1.6, xb + 3.0, -pw / 2 - wall, pw / 2 + wall, pb - wall, pb + ph + wall, 9.0, "x")
frame_i = rbox(xs - 0.25, xb + 0.25, -pw / 2 - 0.25, pw / 2 + 0.25, pb - 0.25, pb + ph + 0.25, 8.0, "x")
frame = frame_o.cut(frame_i)
frame = frame.cut(rbox(xs - 5, xs + 0.1, -pw / 2 + 4.0, pw / 2 - 4.0, pb + 4.0, pb + ph - 4.0, 6.0, "x"))   # screen opening
cam_c = (pb + ph - 16.0, pw / 2 - 16.0)          # rear camera module (z, y): top corner on the robot's left
frame = frame.cut(rbox(xb - 1, xb + 5, cam_c[1] - 17, cam_c[1] + 17, cam_c[0] - 17, cam_c[0] + 17, 6.0, "x"))
frame = frame.cut(rbox(xb + 0.2, xb + 5, -pw / 2 + 14, pw / 2 - 52, pb + 10, pb + ph - 10, 5.0, "x"))         # back window
frame = frame.cut(box(xs - 3, xb + 1, -12, 12, pb + ph - 1, pb + ph + 5))                                     # top slot (buttons free)
neck = rbox(mx - 9, mx + 9, -15, 15, Z1 + mh - 2, pb, 4.0, "z")
knuckle = cyl(7.0, 32, (mx, -16, Z1 + mh), (0, 1, 0))
head = fuse([frame, neck, knuckle])
add("phone_head", "base", rot_y(head, tilt, piv), C["ember"], note="ember PLA head frame, landscape; rear camera clear, screen faces the user")
add("head_pin", "base", rot_y(cyl(3.0, 36, (mx, -18, Z1 + mh), (0, 1, 0)), tilt, piv), C["metal"], mass=2.0, material="steel")
phone = soften(rbox(xs, xb, -pw / 2, pw / 2, pb, pb + ph, 10.5, "x"), 1.2)
screen = rbox(xs - 0.15, xs + 0.05, -pw / 2 + 1.6, pw / 2 - 1.6, pb + 1.6, pb + ph - 1.6, 9.0, "x")
bump = rbox(xb, xb + 1.6, cam_c[1] - 14.5, cam_c[1] + 14.5, cam_c[0] - 14.5, cam_c[0] + 14.5, 5.0, "x")
lens_pos = [(cam_c[1] + 6.8 * k, cam_c[0] - 6.8 * k) for k in (-1, 1)]
lenses = fuse([cyl(5.6, 1.4, (xb + 1.6, y, z), (1, 0, 0)) for y, z in lens_pos])
glass = fuse([cyl(3.6, 1.6, (xb + 1.6, y, z), (1, 0, 0)) for y, z in lens_pos])
add("iphone13", "base", rot_y(phone, tilt, piv), C["phone"], mass=P["phone_mass"] - 6.0, material="phone",
    note="iPhone 13 146.7x71.5x7.65, 174 g, LANDSCAPE, back (camera) forward")
add("iphone13_screen", "base", rot_y(screen, tilt, piv), C["screen"], mass=4.0, material="glass")
add("iphone13_cam_bump", "base", rot_y(bump.fuse(lenses), tilt, piv), "#33363C", mass=2.0, material="glass")
add("iphone13_lenses", "base", rot_y(glass, tilt, piv), C["lens"], mass=0.0, render_only=True)
pcz = pb + ph / 2
eyes = fuse([rbox(xs - 0.35, xs - 0.15, s * 30 - 13, s * 30 + 13, pcz - 14, pcz + 16, 9.0, "x") for s in (-1, 1)])
add("face_eyes", "base", rot_y(eyes, tilt, piv), C["eye"], mass=0.0, render_only=True)

# --- inside: electronics tray
zf = Z0 + WALL
tray = rbox(-60, 70, -46, 46, zf, zf + 2, 6.0, "z")
add("electronics_tray", "base", tray, C["body2"], note="printed tray with standoffs")
zt = zf + 2 + 6.0
add("esp32s3_devkit", "base", rbox(-52, 11, -12.75, 12.75, zt, zt + 1.6, 1.0, "z"), C["pcb"], mass=9.0, material="FR4",
    note="ESP32-S3-DevKitC-1 N16R8")
add("esp32s3_module", "base", box(-24, -6, -9, 9, zt + 1.6, zt + 4.8), C["metal"], mass=2.0, material="steel")
for k, (xx, yy) in enumerate(((22.0, -32.0), (22.0, 32.0), (48.0, 0.0))):
    add(f"tb6612_{k}", "base", box(xx, xx + 21, yy - 10, yy + 10, zt, zt + 1.6), C["pcb_blue"], mass=2.0, material="FR4",
        note="TB6612FNG dual H-bridge (2 wheels)")
    add(f"tb6612_{k}_chip", "base", box(xx + 6, xx + 15, yy - 4, yy + 4, zt + 1.6, zt + 2.8), C["chip"], mass=0.2, material="FR4")
add("servo_bus_board", "base", box(-52, -30, 20, 36, zt, zt + 1.6), C["pcb_green"], mass=3.0, material="FR4",
    note="half-duplex servo bus buffer (74HC126) + 3-pin bus headers")
add("mp1584_buck", "base", box(-28, -6, 24, 41, zt, zt + 1.6), C["pcb_green"], mass=3.0, material="FR4", note="MP1584 7.4->5 V")
add("mp1584_coil", "base", box(-22, -14, 28, 36, zt + 1.6, zt + 5.6), "#202022", mass=1.0, material="ferrite")
add("imu_gy521", "base", rbox(-10.5, 10.5, -40, -24, zf + 2, zf + 3.6, 1.0, "z"), C["pcb_blue"], mass=2.5, material="FR4",
    note="MPU-6050")
IMU_XYZ = (0.0, -32.0, zf + 3.6)
add("standoffs", "base", fuse([cyl(2.6, 6.0, (x, y, zf + 2), (0, 0, 1)) for x in (-48, 8, 26, 64) for y in (-9, 9)]),
    C["brass"], mass=3.0, material="brass")
add("wiring_harness", "base", fuse([cyl(2.5, 150, (-75, 0, zf + 10), (1, 0, 0)), cyl(2.0, 120, (-60, -70, zf + 4), (1, 0, 0)),
                                    cyl(2.0, 120, (-60, 70, zf + 4), (1, 0, 0)), cyl(2.0, 50, (mx - 10, 0, zf + 4), (0, 0, 1))]),
    "#2C2C2E", mass=30.0, material="Cu/PVC", note="6 motor leads + servo bus + power + mast USB")
add("fasteners_misc", "base", Part.makeSphere(4.0, V(0, 0, zf + 10)), C["metal"], mass=20.0, material="steel",
    note="M3 screws, heat inserts (lumped)")

# =========================================================================== shared corner pieces
T_PL = P["plate_t"] / 2
WW = P["wheel_w"]
AXZ = G.axle_z()                     # wheel axle z in the base frame
HORN_Z = R + P["horn_above"]                   # steering horn face above the wheel centre (bracket top plate below it)


HORN_F = HORN_Z - 1.5                # outer face of the steering horn = top of the steer bracket's plate
SAD_TOP = HORN_F - STS.HORN_FACE - STS.Z_BOTTOM_RAIL + SAD_T     # top of the saddle above the wheel centre
PAD_L, PAD_H, FLANGE_T = 28.0, 20.0, 6.0    # the arm's end pad / the saddle's flange on it


def corner_pad(sx_, sz_, long_sign):
    """(x0, x1, z0, z1) of the arm end pad the steering saddle bolts to, in the arm's link frame."""
    xe = sx_ - long_sign * (STS.FAR + FIT + SAD_W)           # the saddle's end towards the hip
    x0, x1 = sorted((xe, xe + long_sign * PAD_L))
    return x0, x1, sz_ + SAD_TOP - PAD_H, sz_ + SAD_TOP


def corner_box(link, name, sx_, sy_, sz_, long_sign, arm_y):
    """Steering servo + its printed saddle, in a link frame where the steer axis is at (sx_, sy_) and the wheel
    centre at height sz_.  long_sign: the servo case runs towards -x (+1 = towards the hip for a front corner).

    The servo hangs output down.  The saddle is a plate on the servo's idler face (now on top), fixed with
    4 x ST2.0 x 6 driven straight down from above, with two walls down the case flanks and one round the far end.
    A beam at plate level joins it to a flange that lies on the outboard face of the arm's end pad: 2 x M3 x 14
    through the pad into heat-set inserts in the flange.  Printed plate side down, no supports."""
    pl = STS.place((sx_, sy_, sz_ + HORN_F), (0, 0, -1), (-long_sign, 0, 0))
    sts3215(f"{name}_servo", link, pl, f"{SERVO_NOTE} steering servo ({name})")
    yw = STS.W / 2 + FIT
    zt, zb = STS.Z_BOTTOM_RAIL - SAD_T, -9.0                # servo-local z of the saddle top / the wall ends
    sad = fuse([idler_plate(-STS.FAR - FIT - SAD_W, STS.NEAR + 0.5, yw + SAD_W)]
               + [box(-STS.FAR - FIT - SAD_W, STS.NEAR - 3.0, s2 * yw, s2 * (yw + SAD_W), zt, zb) for s2 in (-1, 1)]
               + [box(-STS.FAR - FIT - SAD_W, -STS.FAR - FIT, -yw - SAD_W, yw + SAD_W, zt, zb)])
    sad = pl(sad)
    x0, x1, z0, z1 = corner_pad(sx_, sz_, long_sign)
    yi = sy_ - yw - SAD_W                                   # the saddle's inboard wall, outer face
    beam = box(x0, x1, arm_y, yi + 1.0, z1 - 8.0, z1)
    flange = rbox(x0, x1, arm_y, arm_y + FLANGE_T, z0, z1, 2.0, "y")
    gus = Part.Face(Part.makePolygon([V(x0, arm_y + FLANGE_T, z1 - 8.0), V(x0, arm_y + FLANGE_T + 10.0, z1 - 8.0),
                                      V(x0, arm_y + FLANGE_T, z0 + 2.0), V(x0, arm_y + FLANGE_T, z1 - 8.0)])).extrude(V(x1 - x0, 0, 0))
    part = fuse([sad, beam, flange, gus])
    bolts = [((x0 + x1) / 2 + dx, z0 + 6.0) for dx in (-8.0, 8.0)]
    part = cut(part, [cyl(2.0, FLANGE_T - 0.8, (bx, arm_y - 0.1, bz), (0, 1, 0)) for bx, bz in bolts])   # insert pockets
    add(f"{name}_collar", link, part, C["ember"],
        note="printed steering servo saddle + beam + flange: 4 x ST2.0 into the servo's idler face, 2 x M3 to the arm")
    add(f"{name}_collar_screws", link, fuse([
        screw_heads(pl, [(x, y, z - SAD_T) for x, y, z in STS.mount_holes("bottom")], -1)]
        + [cyl(2.75, 3.0, (bx, arm_y - 2 * T_PL - 3.0, bz), (0, 1, 0)).fuse(cyl(1.5, 2 * T_PL + 5.0, (bx, arm_y - 2 * T_PL, bz), (0, 1, 0)))
           for bx, bz in bolts]), C["metal"], mass=2.0, material="steel",
        note="4 x ST2.0 x 6 self-tapping (saddle to servo) + 2 x M3 x 14 and heat-set inserts (arm to saddle)")
    return bolts


def arm_pad(sx_, sz_, long_sign):
    x0, x1, z0, z1 = corner_pad(sx_, sz_, long_sign)
    return rbox(x0, x1, -T_PL, T_PL, z0, z1, 3.0, "y"), ((x0 + x1) / 2, (z0 + z1) / 2)


TT_OUT = WW / 2 + P["tt_gap"]         # |y| of the TT housing's wheel-side face from the wheel centre
TT_MNT = TT_OUT + TT.THICK           # |y| of its mounting face (nub side), where the printed mount plate sits
MNT_T = 3.0                          # mount plate thickness


def tt_drive(link, name, cx, cy, cz, encoder_at):
    """Upright dual-shaft TT gear motor driving the wheel at (cx, cy, cz) from its inboard side (-y on the left):
    the outboard stub carries the wheel hub, the inboard stub a 20-slot encoder disc read by a slotted opto sensor
    at `encoder_at` = (dx, dz) from the shaft.  Returns the y of the mounting face."""
    ym = cy - TT_MNT
    for nm, sh, col, mass, mat in TT.parts(TT.upright((cx, ym, cz), -1)):
        add(f"{name}_tt_{nm}", link, sh, C[col], mass=mass, material=mat,
            note="TT gear motor 1:%d, dual shaft, 3-6 V (yellow), 30.6 g" % P["motor_ratio"] if nm == "housing" else "")
    bolts = fuse([cyl(1.5, TT.THICK + MNT_T + 5.0, (cx + sx * TT.HOLE_DX, ym - MNT_T - 2.5, cz + TT.HOLE_DY), (0, 1, 0))
                  .fuse(cyl(2.7, 2.5, (cx + sx * TT.HOLE_DX, ym + TT.THICK, cz + TT.HOLE_DY), (0, 1, 0))) for sx in (-1, 1)])
    add(f"{name}_tt_bolts", link, bolts, C["metal"], mass=3.0, material="steel", note="2 x M3 x 25 + nyloc nuts")
    yd = ym - MNT_T - 2.2                                # disc plane, on the inboard stub
    disc = cyl(11.0, 1.2, (cx, yd - 1.2, cz), (0, 1, 0)).fuse(cyl(4.0, 4.0, (cx, yd - 2.6, cz), (0, 1, 0)))
    disc = cut(disc, [cyl(1.0, 6, (cx + 8.6 * math.cos(2 * math.pi * k / 20), yd - 3, cz + 8.6 * math.sin(2 * math.pi * k / 20)),
                          (0, 1, 0)) for k in range(20)])
    add(f"{name}_encoder_disc", link, disc, C["motor_cap"], mass=1.0, material="ABS", note="20-slot encoder disc on the inner shaft stub")
    dx, dz = encoder_at
    n = math.hypot(dx, dz); ux, uz = dx / n, dz / n      # sensor fork straddles the disc rim
    sen = box(-6.0, 6.0, yd - 5.2, ym - MNT_T, 6.0, 15.0).cut(box(-7, 7, yd - 2.0, yd + 0.8, 5.0, 12.5))
    sen.rotate(V(0, 0, 0), V(0, 1, 0), math.degrees(math.atan2(ux, uz)))
    sen.translate(V(cx, 0, cz))
    add(f"{name}_encoder_sensor", link, sen, C["pcb_blue"], mass=2.0, material="FR4", note="slotted opto speed sensor (LM393 module)")
    return ym


# =========================================================================== ROCKER (left, link frame at the hip)
rk = node("left_rocker_link")
bg = node("left_bogie_link")
rc = next(n for n in TREE if n["parent"] == "left_rocker_link" and n["kind"] == "steer")
cx_, cy_, cz_ = rc["xyz"]                                # rocker corner steer axis / wheel centre (rocker frame)
bx_, by_, bz_ = bg["xyz"]                                # bogie pivot (rocker frame)
sgn = -1 if cx_ < 0 else 1                               # the rocker's corner is behind (-1) or in front (+1)
rpad, (rpx, rpz) = arm_pad(cx_, cz_, sgn)
arms = [xz_plate([(0, 0, 15.0), (rpx, rpz, 9.0)], -T_PL, T_PL, 40),
        xz_plate([(0, 0, 15.0), (bx_, bz_, 11.0)], -T_PL, T_PL, 40)]
HUB_R, SLV_R, SLV_BORE = 20.0, 15.0, 10.0       # rocker hub / hip sleeve (30 mm = the 6806 bore) / its open bore
hub = cyl(HUB_R, 12.0 + T_PL, (0, -12.0, 0), (0, 1, 0))
rocker = fuse(arms + [hub, rpad])
tools = [slot_xz((sgn * 40.0, rpz * 0.3), (rpx * 0.72, rpz * 0.72), 3.0, -8, 8),
         slot_xz((bx_ * 0.36, bz_ * 0.36), (bx_ * 0.7, bz_ * 0.7), 2.6, -8, 8),
         cyl(4.1, 40, (bx_, -20, bz_), (0, 1, 0)), cyl(SLV_R + 0.05, 40, (0, -20, 0), (0, 1, 0))]
tools += [cyl(1.7, 8.0, (0, -8.5, sz * 13.5), (0, 0, sz)) for sz in (-1, 1)]          # 2 radial M3 into the sleeve
rocker = soften(cut(rocker, tools), 0.8)
RY = P["rocker_y"]
slv0 = HIP_Y - RY                                # the hip horn's outer face in the rocker frame (y)
sleeve = cyl(SLV_R, T_PL - slv0, (0, slv0, 0), (0, 1, 0)).cut(cyl(SLV_BORE, T_PL - slv0, (0, slv0 + 3.0, 0), (0, 1, 0)))
hp_r = STS.place((0, slv0, 0), (0, 1, 0), (-1, 0, 0))
sleeve = cut(sleeve, [cyl(1.7, 5.0, (hp_r.pt(h)[0], slv0 - 1, hp_r.pt(h)[2]), (0, 1, 0)) for h in STS.horn_holes()]
             + [cyl(3.5, 5.0, (0, slv0 - 1, 0), (0, 1, 0))]
             + [cyl(1.25, 4.0, (0, -8.5, sz * 12.0), (0, 0, sz)) for sz in (-1, 1)])
add("rocker_frame", "rocker", rocker, C["ember"], note="printed PLA rocker (hip hub + two arms + pad for the steering saddle), ember")
add("hip_shaft", "rocker", sleeve, C["body2"], material="PETG",
    note="printed hip sleeve, 30 mm OD: closed end bolts to the hip servo horn with 4 x M3 x 8 driven through its open "
         "20 mm bore, runs in the 6806, carries the rocker hub (2 radial M3)")
add("bogie_bolt", "rocker", cyl(4.0, 30.0, (bx_, -8.0, bz_), (0, 1, 0)).fuse(cyl(6.5, 4.0, (bx_, -12.0, bz_), (0, 1, 0))),
    C["motor_cap"], mass=14.0, material="steel", note="M8 x 35 shoulder bolt + nyloc (bogie pivot)")
rb = corner_box("rocker", "rocker_corner", cx_, cy_, cz_, sgn, T_PL)
PARTS[[p["name"] for p in PARTS].index("rocker_frame")]["shape"] = cut(rocker, [cyl(1.7, 30, (bx, -15, bz), (0, 1, 0)) for bx, bz in rb])

# =========================================================================== BOGIE (left, link frame at its pivot)
bc = next(n for n in TREE if n["parent"] == "left_bogie_link" and n["kind"] == "steer")
bm = next(n for n in TREE if n["parent"] == "left_bogie_link" and n["kind"] == "wheel")
fx_, fy_, fz_ = bc["xyz"]                                # bogie corner steer axis / wheel centre (bogie frame)
mxw, myw, mzw = bm["xyz"]                                # middle wheel centre (bogie frame)
sgb = 1 if fx_ > 0 else -1
bpad, (bpx, bpz) = arm_pad(fx_, fz_, sgb)
legs = [xz_plate([(0, 0, 12.0), (mxw, mzw + 2.0, 9.5)], -T_PL, T_PL, 40),
        xz_plate([(0, 0, 12.0), (bpx, bpz, 9.0)], -T_PL, T_PL, 40)]
bhub = cyl(12.5, 2 * T_PL + 2.0, (0, -T_PL - 1.0, 0), (0, 1, 0))
bog = fuse(legs + [bhub, bpad])
bog = cut(bog, [slot_xz((mxw * 0.3, mzw * 0.3), (mxw * 0.66, mzw * 0.66), 2.8, -8, 8),
                slot_xz((bpx * 0.36, bpz * 0.36), (bpx * 0.66, bpz * 0.66), 2.8, -8, 8),
                cyl(8.0, 30, (0, -15, 0), (0, 1, 0))])
# middle wheel: the leg ends in a foot that is the TT motor's mount plate; a pocket on its inboard side clears the
# encoder disc (inboard = -y on the left)
YM_B = myw - TT_MNT
foot = rbox(mxw - 12.5, mxw + 12.5, -T_PL, YM_B, mzw - 14.0, mzw + 32.0, 4.0, "y")
bog = fuse([bog, foot])
bog = cut(bog, [box(mxw - 21.0, mxw + 13.5, -T_PL - 1.0, YM_B - MNT_T, mzw - 15.0, mzw + 15.5),
                cyl(4.3, 30, (mxw, -15, mzw), (0, 1, 0)), cyl(2.2, 30, (mxw, -15, mzw + TT.NUB[0]), (0, 1, 0))]
          + [cyl(1.6, 30, (mxw + sx * TT.HOLE_DX, -15, mzw + TT.HOLE_DY), (0, 1, 0)) for sx in (-1, 1)])
add("bogie_frame", "bogie", soften(bog, 0.8), C["ember"], note="printed PLA bogie (with the pad for the steering saddle), ember")
add("bogie_bearings", "bogie", cyl(8.0, 10.0, (0, -5.0, 0), (0, 1, 0)).fuse(cyl(9.0, 1.0, (0, -6.0, 0), (0, 1, 0))).cut(
    cyl(4.0, 20, (0, -10, 0), (0, 1, 0))), C["metal"], mass=8.0, material="steel", note="2 x F688ZZ flanged bearing 8x16x5")
bb = corner_box("bogie", "bogie_corner", fx_, fy_, fz_, sgb, T_PL)
_bf = PARTS[[p["name"] for p in PARTS].index("bogie_frame")]
_bf["shape"] = cut(_bf["shape"], [cyl(1.7, 30, (bx, -15, bz), (0, 1, 0)) for bx, bz in bb])
tt_drive("bogie", "middle", mxw, myw, mzw, (-1.0, 0.0))

# =========================================================================== STEER (left, link frame at the wheel centre)
YM_S = -TT_MNT                                           # the motor's mounting face (inboard of the wheel)
top = rbox(-12.5, 12.5, YM_S - MNT_T, 11.0, HORN_F - 4.5, HORN_F, 5.0, "z")
leg = rbox(-12.5, 12.5, YM_S - MNT_T, YM_S, -14.0, HORN_F, 4.0, "y")
bracket = fuse([top, leg])
bracket = cut(bracket, [cyl(4.3, 12, (0, YM_S - 6, 0), (0, 1, 0)), cyl(2.2, 12, (0, YM_S - 6, TT.NUB[0]), (0, 1, 0))]
              + [cyl(1.6, 12, (sx * TT.HOLE_DX, YM_S - 6, TT.HOLE_DY), (0, 1, 0)) for sx in (-1, 1)])
bracket = soften(bracket, 0.8)
sp = STS.place((0, 0, HORN_F), (0, 0, -1), (-1, 0, 0))
hh = [sp.pt(h) for h in STS.horn_holes()]
bracket = cut(bracket, [cyl(1.7, 6.0, (x, y, HORN_F - 5.0), (0, 0, 1)) for x, y, _ in hh]            # 4 x M3 into the horn
              + [Part.makeCone(3.2, 1.7, 1.7, V(x, y, HORN_F - 4.5), V(0, 0, 1)) for x, y, _ in hh]   # countersunk from below
              + [cyl(3.5, 6.0, (0, 0, HORN_F - 5.0), (0, 0, 1))])                                    # the horn's M3 x 6 centre screw
add("steer_bracket", "steer", bracket, C["body2"],
    note="printed L bracket: top plate bolts to the servo horn (4 x M3 x 8 countersunk, from below), TT motor mount plate down the inside of the wheel")
add("steer_horn", "steer", sp(STS.solids()["horn"]), C["horn"], mass=3.0, material="aluminium",
    note="STS3215 output horn, 19.2 mm disc, 25T, 4 x M3 on a 14 mm circle")
tt_drive("steer", "corner", 0.0, 0.0, 0.0, (0.0, -1.0))

# =========================================================================== WHEEL (left, link frame at the axle centre)
r_t = R - 1.0                     # tyre carcass radius (grousers reach R)
r_h = R - 6.0                     # hub rim radius
tyre = cyl(r_t, WW, (0, -WW / 2, 0), (0, 1, 0)).cut(cyl(r_h - 0.01, WW + 2, (0, -WW / 2 - 1, 0), (0, 1, 0)))
try:
    tyre = tyre.makeFillet(2.0, [e for e in tyre.Edges if e.Curve.TypeId == "Part::GeomCircle" and abs(e.Curve.Radius - r_t) < 1e-3])
except Exception:
    pass
lugs = []
NL = 24
for k in range(NL):                     # low Curiosity-style chevron grousers (1 mm): the tread stays flat
    a = 360.0 * k / NL
    for sgn_ in (-1, 1):
        lug = box(-1.0, 1.0, 0.0, WW / 2 - 3.0, r_t - 0.6, R)
        if sgn_ < 0:
            lug = lug.mirror(V(0, 0, 0), V(0, 1, 0))
        sh = lug.copy()
        sh.rotate(V(0, 0, 0), V(0, 0, 1), sgn_ * 28.0)
        sh.rotate(V(0, 0, 0), V(0, 1, 0), a)
        lugs.append(sh)
tyre = tyre.fuse(lugs).removeSplitter()
tyre = tyre.common(cyl(R, WW, (0, -WW / 2, 0), (0, 1, 0)))
add("tyre", "wheel", tyre, C["tire"], material="TPU", note="TPU 95A flat tread, 1 mm chevron grousers")
rim = cyl(r_h, WW, (0, -WW / 2, 0), (0, 1, 0)).cut(cyl(r_h - 3.0, WW + 2, (0, -WW / 2 - 1, 0), (0, 1, 0)))
# deep-dish drum: the web is on the MOTOR (inboard) side, 2 mm inside the rim edge, and the hub boss reaches back to
# the TT housing over the shaft stub (5.4 mm double-D, M2.5 screw from the open outboard side)
web0 = -WW / 2 + 2.0
face = cyl(r_h, 4.0, (0, web0, 0), (0, 1, 0))
for k in range(6):
    a = 2 * math.pi * k / 6
    face = face.cut(cyl(6.5, 8.0, (19.0 * math.cos(a), web0 - 2.0, 19.0 * math.sin(a)), (0, 1, 0)))
hb0 = -(TT_OUT - TT.BOSS - 0.3)
hubb = cyl(8.0, 13.0, (0, hb0, 0), (0, 1, 0)).cut(cyl(2.75, 40, (0, -30, 0), (0, 1, 0)))
add("hub", "wheel", soften(fuse([rim, face, hubb]), 0.4), C["ember"], note="printed PLA deep-dish drum hub, web + double-D boss on the motor side")
add("hub_cap", "wheel", cyl(4.5, 1.5, (0, hb0 + 13.0, 0), (0, 1, 0)).fuse(cyl(2.4, 1.0, (0, hb0 + 14.5, 0), (0, 1, 0))),
    C["motor_cap"], mass=1.0, material="steel", note="M2.5 screw + washer into the TT shaft")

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
        if p["material"] == "TPU":      # tyres: 2 walls each side (1.6 mm) + 25 % gyroid
            Vv, _, _, A = gprops(p["shape"])
            sh = min(Vv, A * 1.6)
            p["mass"] = rho * (sh + 0.25 * (Vv - sh))
        else:
            p["mass"] = printed_mass(p["shape"], rho)


def type_props(t):
    ps = [p for p in PARTS if p["link"] == t and p["mass"] > 0]
    m = sum(p["mass"] for p in ps)
    Gp = {p["name"]: gprops(p["shape"]) for p in ps}
    com = [sum(p["mass"] * Gp[p["name"]][1][i] for p in ps) / m for i in range(3)]
    I = [[0.0] * 3 for _ in range(3)]
    for p in ps:
        Vv, c, Ic, _ = Gp[p["name"]]; k = p["mass"] / Vv
        d = [c[0] - com[0], c[1] - com[1], c[2] - com[2]]; d2 = sum(x * x for x in d)
        for i in range(3):
            for j in range(3):
                I[i][j] += k * Ic[i][j] + p["mass"] * ((d2 if i == j else 0.0) - d[i] * d[j])
    Isi = [[I[i][j] * 1e-9 for j in range(3)] for i in range(3)]
    return dict(mass_kg=m / 1000.0, com_m=[c / 1000.0 for c in com],
                inertia_kg_m2=dict(ixx=Isi[0][0], iyy=Isi[1][1], izz=Isi[2][2], ixy=Isi[0][1], ixz=Isi[0][2], iyz=Isi[1][2]))


KINDS = ("base", "rocker", "bogie", "steer", "wheel")
types = {t: type_props(t) for t in KINDS}
types["wheel"]["rotor_reflected_kg_m2"] = P["motor_rotor_reflected"]


def rotp(pt, deg, c):
    a = math.radians(deg); x, z = pt[0] - c[0], pt[2] - c[2]
    return (c[0] + x * math.cos(a) + z * math.sin(a), pt[1], c[2] - x * math.sin(a) + z * math.cos(a))


phone_c = rotp((mx, 0, pb + ph / 2), tilt, piv)
cam_p = rotp((xb + 3.0, lens_pos[1][0], lens_pos[1][1]), tilt, piv)
top_p = rotp((xs, 0, pb + ph + wall), tilt, piv)
frames = dict(
    imu_link=dict(xyz_m=[c / 1000.0 for c in IMU_XYZ], note="MPU-6050 on the electronics tray, x fwd, z up"),
    phone_link=dict(xyz_m=[c / 1000.0 for c in phone_c], rpy=[0.0, math.radians(tilt), 0.0],
                    note="phone geometric centre (landscape); x = out of the back (camera side), tilted nose-down"),
    phone_camera_link=dict(xyz_m=[c / 1000.0 for c in cam_p], rpy=[0.0, math.radians(tilt), 0.0],
                           note="iPhone 13 rear wide camera (approx +-3 mm); x = optical axis, looks forward and down"),
    overall_height_mm=top_p[2] + P["hip_h"],
)
breakdown = {}
for p in PARTS:
    if p["mass"] <= 0:
        continue
    key = p["link"] + ":" + p["name"].split("_")[0]
    breakdown[key] = round(breakdown.get(key, 0.0) + p["mass"], 2)

from export_models import assemble_mp  # noqa: E402  (pure numpy; expands the 5 types onto the 15 links)
mp = assemble_mp(types, frames, breakdown, source="cad")
mp["bom_counts"] = dict(tt_motor=6, sts3215=6, tyres=6, rockers=2, bogies=2, steer_brackets=4, hip_bearings_6806=2,
                        f688zz=4, m8_shoulder_bolts=2, steering_saddles=4, hip_cradles=2, hip_sleeves=2,
                        st2_x6_self_tapping=24, m3_heat_set_inserts=16)
mp["servo"] = dict(model="robots/parts/sts3215", variant=SERVO["key"], part_number=SERVO["part_number"],
                   case_mm=[STS.L, STS.W, STS.H], shaft_from_end_mm=STS.NEAR, mass_g=STS.MASS_G,
                   stall_nm=SERVO["stall_nm"], no_load_rad_s=SERVO["no_load_rad_s"], stall_a=SERVO["stall_a"],
                   rated_v=SERVO["rated_v"])
os.makedirs(os.path.join(BUILD, "parts"), exist_ok=True)
os.makedirs(os.path.join(ROBOT, "meshes"), exist_ok=True)
with open(os.path.join(HERE, "mass_properties.json"), "w") as f:
    json.dump(mp, f, indent=1)


# =========================================================================== outputs
def mirrored(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


VARIANTS = [("base", "base_link", False)] + [(k, f"{k}_{s}", s == "right") for k in KINDS[1:] for s in ("left", "right")]
manifest = dict(variants={}, tree=TREE, params=P)
for t, vname, mir in VARIANTS:
    lst = []
    msh_all = Mesh.Mesh()
    for i, p in enumerate([q for q in PARTS if q["link"] == t]):
        sh = mirrored(p["shape"]) if mir else p["shape"]
        fine = t == "base" and p["name"].startswith(("iphone", "phone", "face", "body", "top", "mast"))
        msh = MeshPart.meshFromShape(Shape=sh, LinearDeflection=0.2 if fine else 0.3, AngularDeflection=0.4)
        fn = f"{vname}_{i:02d}_{p['name']}.stl"
        msh.write(os.path.join(BUILD, "parts", fn))
        lst.append(dict(file=fn, name=p["name"], color=p["color"], mass_g=round(p["mass"], 2)))
        if not p["render_only"]:
            msh_all.addMesh(MeshPart.meshFromShape(Shape=sh, LinearDeflection={"base": 0.6, "wheel": 0.7}.get(t, 0.45),
                                                   AngularDeflection=0.6 if t != "wheel" else 0.8))
    manifest["variants"][vname] = lst
    mat = App.Matrix(); mat.scale(0.001, 0.001, 0.001)
    msh_all.transform(mat)
    msh_all.write(os.path.join(ROBOT, "meshes", vname + ".stl"))
    print(f"mesh {vname}: {msh_all.CountFacets} facets")
with open(os.path.join(BUILD, "parts.json"), "w") as f:
    json.dump(manifest, f, indent=1)

doc = App.newDocument("Rover6")
try:
    import Spreadsheet  # noqa: F401
    sp = doc.addObject("Spreadsheet::Sheet", "Params")
    for i, (k, v) in enumerate(P.items()):
        sp.set(f"A{i + 1}", k); sp.set(f"B{i + 1}", str(v))
except Exception:
    pass
cache = {}
for n in TREE:
    t = n["kind"]; mir = n["side"] < 0
    grp = doc.addObject("App::DocumentObjectGroup", n["name"])
    for p in [q for q in PARTS if q["link"] == t]:
        if p["render_only"]:
            continue
        key = (p["name"], t, mir)
        if key not in cache:
            cache[key] = mirrored(p["shape"]) if mir else p["shape"]
        o = doc.addObject("Part::Feature", (n["name"] + "_" + p["name"])[:60])
        o.Shape = cache[key]
        o.Placement = App.Placement(V(*n["abs"]), App.Rotation())
        o.addProperty("App::PropertyString", "Colour", "Rover6"); o.Colour = p["color"]
        o.addProperty("App::PropertyFloat", "MassGrams", "Rover6"); o.MassGrams = float(p["mass"])
        grp.addObject(o)
doc.recompute()
doc.saveAs(os.path.join(HERE, "Rover6.FCStd"))

tot = mp["total"]
print("ROVER6 mass %.1f g  CoM(base) = (%.1f, %.1f, %.1f) mm  CoM height %.1f mm  hip height %.1f mm"
      % (tot["mass_kg"] * 1000, *(c * 1000 for c in tot["com_m"]), tot["com_height_above_ground_m"] * 1000,
         tot["base_origin_height_m"] * 1000))
for t, v in types.items():
    print(t, round(v["mass_kg"] * 1000, 1), "g", [round(c * 1000, 2) for c in v["com_m"]],
          {k: "%.2e" % x for k, x in v["inertia_kg_m2"].items()})
print("overall height %.0f mm" % frames["overall_height_mm"])
