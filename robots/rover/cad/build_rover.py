"""Rover - parametric FreeCAD model (physics-first), 16 wheels on double inverted-V bogies.

Run headless:   freecadcmd robots/rover/cad/build_rover.py
(Optional env:  ROVER_PAIR_LAYOUT=tandem|dual, ROVER_TRACK=<mm>, ROVER_GEOM='{"apex_h": 52, ...}')

Dimensions and the kinematic tree live in rover_geometry.py (shared with export_models.py), so the
CAD, URDF and MJCF always agree.  Frame: base_link origin on the centreline at the bogie-pivot height,
x forward (mast / camera), y left, z up, millimetres.

Each link TYPE is modelled once in its own link frame on the LEFT side (base, bogie, pair, wheel) and
mirrored (y -> -y) for the right side.  Outputs (next to this file unless noted):
  Rover.FCStd                        parametric document (all 29 links placed at zero pose)
  mass_properties.json               per link type + all 29 links, frames, BOM masses
  build/parts/*.stl + build/parts.json   per-part render meshes in LINK frames (scratch, for render.py)
  ../meshes/{base_link,bogie_*,pair_*,wheel_*}.stl   link meshes in METRES (URDF/MJCF visuals)

Masses: purchased parts use datasheet masses (robot.yaml components), printed parts use
volume x PLA/TPU density x (shell + infill) fraction; inertias from the OCC solids, combined per
link with the parallel-axis theorem.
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
if not os.path.exists(os.path.join(HERE, "build_rover.py")):
    HERE = os.path.join(os.getcwd(), "robots", "rover", "cad")
sys.path.insert(0, HERE)
import rover_geometry as G  # noqa: E402
sys.path.insert(0, os.path.join(os.path.dirname(os.path.dirname(HERE)), "parts", "tt_motor"))
import tt_motor as TT  # noqa: E402

ROBOT = os.path.dirname(HERE)
BUILD = os.environ.get("ROVER_BUILD", os.path.join(HERE, "build"))
P = G.P
R = G.wheel_r()
TANDEM = P["pair_layout"] == "tandem"
TIE = G.tie_on()

C = dict(  # colours (sRGB hex) - Flamy design language
    body="#B9B3A8", body2="#A8A196", deck="#C4BEB3", ember="#FF5B1F", tire="#2B2A29", motor="#3B3C3F",
    motor_cap="#1C1C1E", metal="#A9AEB3", brass="#B89B5E", pcb="#1F2A24", pcb_blue="#1D3557",
    pcb_green="#1E5B3A", chip="#111111", battery="#2E4A6B", phone="#2A2C31", screen="#070708",
    eye="#FFF4E8", lens="#0E0F12", lamp="#FFF1DA", rubber="#222222",
)

C.update(TT.COLORS)

PARTS = []   # dict(name, link(type), shape, color, mass, material, render_only, note)


def add(name, link, shape, color, mass=None, material="PLA", note="", render_only=False, attach=None, dyn=False):
    """attach: tree link a base part really rides on (render.py moves it with that link's pose);
    dyn: part of the bogie-tie cable run, redrawn from the joint angles in posed renders."""
    PARTS.append(dict(name=name, link=link, shape=shape, color=color, mass=mass, material=material,
                      note=note, render_only=render_only, attach=attach, dyn=dyn))


# ----------------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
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
    """Convex hull of circles [(x, z, r)] -> list of (x, z) points (CCW)."""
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


# =========================================================================== BASE LINK (body)
L0, L1 = -P["body_l"] / 2, P["body_l"] / 2
HW = P["body_w"] / 2
Z0 = P["body_z0"]
Z1 = Z0 + P["body_h"]           # top of the deck
DECK_T = 2.4
ZD = Z1 - DECK_T                # deck underside = shell rim
CR = P["corner_r"]
WALL = P["wall"]

outer = rbox(L0, L1, -HW, HW, Z0, ZD, CR, "z")
try:
    outer = outer.makeFillet(6.0, [e for e in outer.Edges if abs(e.BoundBox.ZMax - Z0) < 1e-6 and abs(e.BoundBox.ZMin - Z0) < 1e-6])
except Exception:
    pass
inner = rbox(L0 + WALL, L1 - WALL, -HW + WALL, HW - WALL, Z0 + WALL, ZD + 5, CR - WALL, "z")
shell = outer.cut(inner)
# pivot bosses on the inside of the side walls + floor ribs (stiffen the bogie pivots)
bx = P["bogie_spacing"] / 2
bosses_in = []
for sx in (-1, 1):
    for sy in (-1, 1):
        bosses_in.append(cyl(11.0, 8.0, (sx * bx, sy * (HW - WALL), 0), (0, -sy, 0)))
        bosses_in.append(box(sx * bx - 3, sx * bx + 3, -HW + 1, HW - 1, Z0 + 1, Z0 + 8))
shell = fuse([shell] + bosses_in)
# cooling slots on the rear face and pivot holes
tools = [cyl(3.2, 30, (sx * bx, -HW - 10, 0), (0, 1, 0)) for sx in (-1, 1)]
tools += [cyl(3.2, 30, (sx * bx, HW - 20, 0), (0, 1, 0)) for sx in (-1, 1)]
for k in range(5):
    zz = Z0 + 18 + 7 * k
    tools.append(box(L0 - 1, L0 + WALL + 1, -40, 40, zz, zz + 3))
shell = cut(shell, tools)
add("body_shell", "base", shell, C["body"], note="printed PLA tub, 2 mm walls, rounded")

# outer pivot pads (raised discs on the side walls) + flanged bearings + pins
BY = P["bogie_y"]
for sx in (-1, 1):
    for sy in (-1, 1):
        if not TANDEM:
            # dual: the bogie plane sits over the dual gap (y = track/2), so each bogie turns on a printed
            # OUTRIGGER boss from the side wall; an M8 shoulder bolt runs through it into a nut in the tub
            y_end = BY - 7.4                              # outrigger face, against the bogie bearing
            L_o = y_end - HW
            org = Part.makeCone(15.0, 10.5, L_o, V(sx * bx, sy * HW, 0), V(0, sy, 0))
            org = org.fuse(rbox(sx * bx - 24, sx * bx + 24, min(sy * HW, sy * (HW + 3.0)), max(sy * HW, sy * (HW + 3.0)),
                                -10, 10, 8.0, "y"))
            ribs = [box(sx * bx - 1.6, sx * bx + 1.6, min(sy * HW, sy * (HW + L_o * 0.75)), max(sy * HW, sy * (HW + L_o * 0.75)),
                        -14.0, -6.0)]
            org = fuse([org] + ribs).cut(cyl(4.1, L_o + 10, (sx * bx, sy * (HW - 5), 0), (0, sy, 0)))
            add(f"outrigger_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}", "base", soften(org, 0.8), C["body2"],
                note="printed bogie outrigger boss, 45 mm, M8 bolt through")
            bolt = cyl(4.0, BY + 6.0 - (HW - 4), (sx * bx, sy * (HW - 4), 0), (0, sy, 0)).fuse(
                cyl(6.5, 4.0, (sx * bx, sy * (BY + 6.4), 0), (0, sy, 0)))
            bolt = bolt.cut(cyl(2.4, 3, (sx * bx, sy * (BY + 8.6), 0), (0, sy, 0)))
            add(f"bogie_bolt_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}", "base", bolt, C["motor_cap"], mass=24.0,
                material="steel", note="M8 x 60 shoulder bolt + nut (bogie pivot)")
            continue
        pad = cyl(14.0, 3.0, (sx * bx, sy * HW, 0), (0, sy, 0))
        pad = pad.fuse(rbox(sx * bx - 22, sx * bx + 22, min(sy * HW, sy * (HW + 1.5)), max(sy * HW, sy * (HW + 1.5)),
                            -9, 9, 8.0, "y"))
        pad = pad.cut(cyl(5.5, 10, (sx * bx, sy * (HW - 2), 0), (0, sy, 0)))
        add(f"pivot_pad_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}", "base", pad, C["body2"])
        brg = cyl(9.0, 1.2, (sx * bx, sy * (HW + 3.0), 0), (0, sy, 0)).fuse(cyl(7.0, 3.0, (sx * bx, sy * HW, 0), (0, sy, 0)))
        brg = brg.cut(cyl(3.0, 10, (sx * bx, sy * (HW - 2), 0), (0, sy, 0)))
        add(f"pivot_bearing_{'f' if sx > 0 else 'r'}{'l' if sy > 0 else 'r'}", "base", brg, C["metal"], mass=4.0,
            material="steel", note="F688ZZ flanged bearing 8x16x5")

# top deck with recessed seam, hatches and vents
deck = rbox(L0, L1, -HW, HW, ZD, Z1, CR, "z")
try:
    deck = deck.makeFillet(1.6, [e for e in deck.Edges if abs(e.BoundBox.ZMin - Z1) < 1e-6 and abs(e.BoundBox.ZMax - Z1) < 1e-6])
except Exception:
    pass
BH = (-172.0, -62.0)          # battery hatch x range
EH = (-48.0, 102.0)           # electronics hatch x range
seams = [rbox(BH[0] - 1.2, BH[1] + 1.2, -62.2, 62.2, Z1 - 0.8, Z1 + 1, 10.0, "z"),
         rbox(EH[0] - 1.2, EH[1] + 1.2, -64.2, 64.2, Z1 - 0.8, Z1 + 1, 10.0, "z")]
deck = cut(deck, [rbox(a - 1.2, b + 1.2, -lim, lim, ZD - 1, Z1 + 1, 10.0, "z")      # hatch openings
                  for (a, b), lim in zip((BH, EH), (62.2, 64.2))])
add("top_deck", "base", deck, C["deck"], note="printed lid, two hatches")
# battery hatch: raised pad with an ember pull tab
bh = rbox(BH[0], BH[1], -61, 61, ZD, Z1 + 0.6, 9.0, "z")
add("battery_hatch", "base", bh, C["body2"], note="battery bay hatch")
tab = rbox(BH[0] + 6, BH[0] + 20, -12, 12, Z1 + 0.6, Z1 + 3.0, 3.0, "z", soft=0.8)
add("battery_tab", "base", tab, C["ember"], mass=1.0)
# electronics hatch: vent field + status window
eh = rbox(EH[0], EH[1], -63, 63, ZD, Z1 + 0.6, 9.0, "z")
vents = [rbox(EH[0] + 14 + 9 * k, EH[0] + 18 + 9 * k, -40, 40, ZD - 1, Z1 + 2, 2.0, "z") for k in range(9)]
eh = cut(eh, vents)
add("electronics_hatch", "base", eh, C["body2"], note="electronics bay hatch, vents over the drivers")
add("status_window", "base", rbox(EH[1] - 22, EH[1] - 10, -5, 5, Z1 + 0.6, Z1 + 1.2, 2.5, "z"), C["ember"], mass=0.3)
# screws (render-light) at hatch corners
for (a, b), lim in ((BH, 54.0), (EH, 56.0)):
    for xx in (a + 7, b - 7):
        for yy in (-lim, lim):
            add(f"screw_{xx:+.0f}_{yy:+.0f}", "base", cyl(2.4, 0.5, (xx, yy, Z1 + 0.6), (0, 0, 1)), C["metal"], mass=0.0,
                render_only=True)

# front face: headlights + ember light bar; rear: tail bar, kill switch, USB-C
for sy in (-1, 1):
    bez = cyl(9.0, 2.0, (L1 - 0.5, sy * 52.0, 22.0), (1, 0, 0)).cut(cyl(6.5, 5, (L1, sy * 52.0, 22.0), (1, 0, 0)))
    add(f"headlight_bezel_{'l' if sy > 0 else 'r'}", "base", bez, C["motor_cap"], mass=0.5)
    add(f"headlight_{'l' if sy > 0 else 'r'}", "base", cyl(6.5, 1.0, (L1 - 0.5, sy * 52.0, 22.0), (1, 0, 0)), C["lamp"],
        mass=0.5, note="warm-white LED")
add("front_bar", "base", rbox(L1 - 1.0, L1 + 1.2, -30, 30, 2, 6, 2.0, "x"), C["ember"], mass=0.5)
add("tail_bar", "base", rbox(L0 - 1.2, L0 + 1.0, -60, 60, 46, 49, 1.5, "x"), C["ember"], mass=0.5)
sw = rbox(L0 - 2.5, L0 + 0.5, 50, 72, 4, 18, 2.5, "x")
add("kill_switch", "base", sw, C["ember"], mass=3.0, material="PA", note="KCD1 rocker, main power")
add("usb_c", "base", rbox(L0 - 0.8, L0 + 0.5, -76, -66, 8, 12, 1.5, "x"), C["motor_cap"], mass=0.0, render_only=True)

# --- mast + phone cradle + iPhone 13 (rear camera forward, screen faces back/up)
mx = P["mast_x"]; mh = P["mast_h"]
mast = rbox(mx - 13, mx + 13, -16, 16, Z1, Z1 + mh, 9.0, "z")
mast = mast.cut(rbox(mx - 14, mx + 14, -6, 6, Z1 + 14, Z1 + mh - 14, 5.0, "x"))   # lightening window
foot = rbox(mx - 24, mx + 24, -26, 26, Z1, Z1 + 4, 10.0, "z", soft=1.0)
add("mast", "base", soften(mast, 1.0).fuse(foot), C["body"], note="printed mast, cable inside")
add("mast_collar", "base", rbox(mx - 14.5, mx + 14.5, -17.5, 17.5, Z1 + mh - 8, Z1 + mh - 3, 9.5, "z"), C["ember"], mass=1.5)
ph, pw, pt = P["phone_h"], P["phone_w"], P["phone_t"]
tilt = P["phone_tilt"]
piv = (mx, 0.0, Z1 + mh)                         # cradle hinge on the mast head
pb = Z1 + mh + 8.0                               # phone bottom (before tilt)
pc = (mx, 0.0, pb + ph / 2)                      # phone centre (before tilt)
xs, xb = mx - pt / 2, mx + pt / 2                # screen (rear) / back (front, camera)
wall = 2.6
cup_o = rbox(xs - wall, xb + wall, -pw / 2 - wall, pw / 2 + wall, pb - 2.4, pb + 14.0, 9.0, "x")
cup_i = rbox(xs - 0.25, xb + 0.25, -pw / 2 - 0.25, pw / 2 + 0.25, pb, pb + 40, 8.0, "x")
cup = cup_o.cut(cup_i)
cup = cup.cut(box(xs - wall - 1, xs + 0.1, -pw / 2 + 7, pw / 2 - 7, pb + 2.0, pb + 40))       # open over the screen
cup = cup.cut(box(xb - 0.1, xb + wall + 1, -pw / 2 + 7, pw / 2 - 7, pb + 6.0, pb + 40))       # and over the back
cup = cup.cut(cyl(6.0, 30, (mx, 0, pb - 10), (0, 0, 1)))                                       # lightning port
rails = []
for s in (1, -1):
    yi, yo = s * (pw / 2 + 0.25), s * (pw / 2 + wall)
    g = rbox(xs - wall, xb + wall, min(yi, yo), max(yi, yo), pb + 8, pb + 84, 3.0, "y")
    lips = [box(xs - wall, xs, min(yi, yi - s * 3.2), max(yi, yi - s * 3.2), pb + 8, pb + 84),          # screen side
            box(xb, xb + wall, min(yi, yi - s * 4.5), max(yi, yi - s * 4.5), pb + 8, pb + 84)]        # camera side
    rails.append(soften(fuse([g] + lips), 0.6))
spine = rbox(xb, xb + 3.0, -12, 12, pb - 2.4, pb + 34, 6.0, "x")                   # short: camera stays clear
knuckle = cyl(7.0, 30, (mx, -15, Z1 + mh), (0, 1, 0)).fuse(box(mx - 7, mx + 7, -15, 15, Z1 + mh, pb))
cradle = fuse([cup, spine, knuckle] + rails)
add("phone_cradle", "base", rot_y(cradle, tilt, piv), C["ember"], note="ember PLA cradle; rear camera clear, screen faces the user")
add("cradle_pin", "base", rot_y(cyl(3.0, 34, (mx, -17, Z1 + mh), (0, 1, 0)), tilt, piv), C["metal"], mass=2.0, material="steel")
phone = soften(rbox(xs, xb, -pw / 2, pw / 2, pb, pb + ph, 10.5, "x"), 1.2)
screen = rbox(xs - 0.15, xs + 0.05, -pw / 2 + 1.6, pw / 2 - 1.6, pb + 1.6, pb + ph - 1.6, 9.0, "x")
cam_c = (pb + ph - 16.0, -(pw / 2 - 16.0))      # rear camera module centre (z, y): top-left seen from the back
bump = rbox(xb, xb + 1.6, cam_c[1] - 14.5, cam_c[1] + 14.5, cam_c[0] - 14.5, cam_c[0] + 14.5, 5.0, "x")
lens_pos = [(cam_c[1] + 6.8 * k, cam_c[0] - 6.8 * k) for k in (-1, 1)]
lenses = fuse([cyl(5.6, 1.4, (xb + 1.6, y, z), (1, 0, 0)) for y, z in lens_pos])
glass = fuse([cyl(3.6, 1.6, (xb + 1.6, y, z), (1, 0, 0)) for y, z in lens_pos])
add("iphone13", "base", rot_y(phone, tilt, piv), C["phone"], mass=P["phone_mass"] - 6.0, material="phone",
    note="iPhone 13 146.7x71.5x7.65, 174 g, portrait, back (camera) forward")
add("iphone13_screen", "base", rot_y(screen, tilt, piv), C["screen"], mass=4.0, material="glass")
add("iphone13_cam_bump", "base", rot_y(bump.fuse(lenses), tilt, piv), "#33363C", mass=2.0, material="glass")
add("iphone13_lenses", "base", rot_y(glass, tilt, piv), C["lens"], mass=0.0, render_only=True)
eyes = fuse([rbox(xs - 0.35, xs - 0.15, s * 15 - 6, s * 15 + 6, pc[2] + 12, pc[2] + 32, 5.5, "x") for s in (-1, 1)])
add("face_eyes", "base", rot_y(eyes, tilt, piv), C["eye"], mass=0.0, render_only=True)

# --- inside: battery bay (rear) and electronics bay (middle); floor at Z0 + WALL
zf = Z0 + WALL
bat = rbox(-160, -88, -41, 41, zf + 6, zf + 26, 6.0, "x", soft=1.0)
add("battery_2s", "base", bat, C["battery"], mass=P["battery_mass"], material="Li-ion", note="2S1P 18650 7.4 V 3000 mAh pack")
add("battery_cradle", "base", fuse([rbox(-164, -84, -44, 44, zf, zf + 6, 5.0, "z").cut(rbox(-156, -92, -36, 36, zf - 1, zf + 4, 4.0, "z")),
                                    box(-164, -162, -44, 44, zf, zf + 18), box(-86, -84, -44, 44, zf, zf + 18)]),
    C["body2"], note="printed battery cradle")
add("battery_strap", "base", fuse([box(-128, -120, -42, 42, zf + 26, zf + 27.2), box(-128, -120, -42.5, -41, zf + 6, zf + 27),
                                   box(-128, -120, 41, 42.5, zf + 6, zf + 27)]), C["motor_cap"], mass=3.0, material="nylon")
tray = rbox(-50, 104, -52, 52, zf, zf + 2, 6.0, "z")
tray = cut(tray, [rbox(-30, 18, -8, 8, zf - 1, zf + 3, 4.0, "z"), rbox(28, 66, -26, 26, zf - 1, zf + 3, 4.0, "z")])
add("electronics_tray", "base", tray, C["body2"], note="printed tray with standoffs")
zt = zf + 2 + 6.0   # PCBs on 6 mm standoffs
add("esp32s3_devkit", "base", rbox(-40, 23, -12.75, 12.75, zt, zt + 1.6, 1.0, "z"), C["pcb"], mass=9.0, material="FR4",
    note="ESP32-S3-DevKitC-1 N16R8")
add("esp32s3_module", "base", box(-12, 6, -9, 9, zt + 1.6, zt + 4.8), C["metal"], mass=2.0, material="steel")
for k, yy in enumerate((-36.0, 36.0)):
    add(f"tb6612_{k}", "base", box(40, 61, yy - 10, yy + 10, zt, zt + 1.6), C["pcb_blue"], mass=2.0, material="FR4",
        note="TB6612FNG dual H-bridge (2 channels: front + rear bogie of one side)")
    add(f"tb6612_{k}_chip", "base", box(46, 55, yy - 4, yy + 4, zt + 1.6, zt + 2.8), C["chip"], mass=0.2, material="FR4")
add("mp1584_buck", "base", box(70, 92, -8.5, 8.5, zt, zt + 1.6), C["pcb_green"], mass=3.0, material="FR4", note="MP1584 7.4->5 V")
add("mp1584_coil", "base", box(76, 84, -4, 4, zt + 1.6, zt + 5.6), "#202022", mass=1.0, material="ferrite")
imu_z = zt
add("imu_gy521", "base", rbox(-10.5, 10.5, 30, 46, zf + 2, zf + 3.6, 1.0, "z"), C["pcb_blue"], mass=2.5, material="FR4",
    note="MPU-6050")
IMU_XYZ = (0.0, 38.0, zf + 3.6)
add("standoffs", "base", fuse([cyl(2.6, 6.0, (x, y, zf + 2), (0, 0, 1)) for x in (-36, 19, 44, 57) for y in (-9, 9)]),
    C["brass"], mass=3.0, material="brass")
add("wiring_harness", "base", fuse([cyl(2.5, 120, (-60, 0, zf + 10), (1, 0, 0)), cyl(2.0, 150, (-75, -70, zf + 4), (1, 0, 0)),
                                    cyl(2.0, 150, (-75, 70, zf + 4), (1, 0, 0)), cyl(2.0, 60, (mx - 10, 0, zf + 4), (0, 0, 1))]),
    "#2C2C2E", mass=32.0, material="Cu/PVC", note="16 motor leads + power + mast USB")
add("fasteners_misc", "base", Part.makeSphere(4.0, V(0, 0, zf + 10)), C["metal"], mass=22.0, material="steel",
    note="M3 screws, heat inserts (lumped)")

# --- bogie tie (per side): cable post on each bogie lever, sheave on a post from the rear corner of the tub,
#     Dyneema cable with an M3 turnbuckle and a soft extension spring in series (README design note 7)
def rod(a, b, r):
    a, b = V(*a), V(*b)
    return Part.makeCylinder(r, (b - a).Length, a, b - a)


if TIE:
    TY = P["tie_y"]
    for sname, sy in G.SIDES:
        t = G.tie_points(sy)
        sl = sname[0]
        for fb, sx, z in (("front", 1, P["tie_arm_f"]), ("rear", -1, P["tie_arm_r"])):
            x = sx * bx
            y_in, y_out = TY - 3.0, BY + 5.5                         # |y|: inner end .. outboard of the lever
            post = cyl(1.5, y_out - y_in, (x, sy * y_in, z), (0, sy, 0)).fuse(cyl(2.8, 1.8, (x, sy * y_out, z), (0, sy, 0)))
            add(f"tie_post_{fb}_{sl}", "base", post, C["metal"], mass=1.4, material="steel", attach=f"{sname}_{fb}_bogie_link",
                note=f"M3 x 25 screw + nyloc in the {'outer' if fb == 'front' else 'inner'} lever hole: cable post")
        px, pz, pr = t["pulley"][0], t["pulley"][2], t["pulley_r"]
        y0 = HW - 8.0                                                   # starts inside the tub corner wall
        spost = cyl(5.0, TY - 3.0 - y0, (px, sy * y0, pz), (0, sy, 0)).fuse(
            Part.makeCone(9.0, 5.0, 12.0, V(px, sy * y0, pz), V(0, sy, 0)))
        spost = spost.cut(cyl(1.25, 60, (px, sy * (y0 - 10), pz), (0, sy, 0)))
        add(f"tie_sheave_post_{sl}", "base", soften(spost, 0.6), C["body2"], note="printed sheave post, M3 tapped, from the tub corner")
        shv = fuse([cyl(pr, 4.0, (px, sy * (TY - 2.0), pz), (0, sy, 0)),
                    cyl(pr + 2.2, 0.9, (px, sy * (TY - 2.0), pz), (0, sy, 0)),
                    cyl(pr + 2.2, 0.9, (px, sy * (TY + 1.1), pz), (0, sy, 0))]).cut(cyl(1.6, 30, (px, sy * (TY - 10), pz), (0, sy, 0)))
        add(f"tie_sheave_{sl}", "base", shv, C["ember"], note="printed sheave, groove radius = (arm_f - arm_r)/2, on the M3 axle")
        add(f"tie_axle_{sl}", "base", cyl(1.5, TY + 2.0 - y0, (px, sy * y0, pz), (0, sy, 0)).fuse(cyl(2.8, 1.6, (px, sy * (TY + 2.0), pz), (0, sy, 0))),
            C["metal"], mass=1.0, material="steel", note="M3 x 35 screw: sheave axle")
        A, P1, P2, B = t["A"], t["P1"], t["P2"], t["B"]
        xs0, xs1 = -50.0, 0.0                                           # spring (stretched) on strand 1
        xt0, xt1 = 70.0, 86.0                                           # turnbuckle on strand 1
        za = lambda x: P1[2] + (A[2] - P1[2]) * (x - P1[0]) / (A[0] - P1[0])
        pt = lambda x: (x, sy * TY, za(x))
        cab = Part.makeCompound([rod(P1, pt(xs0), 0.5), rod(pt(xs1), pt(xt0), 0.5), rod(pt(xt1), A, 0.5), rod(P2, B, 0.5)])
        add(f"tie_cable_{sl}", "base", cab, "#E9E4D8", mass=0.3, material="UHMWPE", dyn=True,
            note="0.5 mm Dyneema cable, front post -> sheave -> rear post")
        coils = [rod(pt(xs0 + 0.5 + 1.85 * k), pt(xs0 + 1.05 + 1.85 * k), 2.0) for k in range(27)]   # open coils (render)
        core = rod(pt(xs0), pt(xs1), 1.5)
        add(f"tie_spring_{sl}", "base", Part.makeCompound(coils + [core]), C["metal"], mass=1.0, material="steel", dyn=True,
            note="extension spring 0.1 N/mm (0.4 mm music wire, 4 mm OD, ~55 coils), 30 mm pre-stretch = 3 N")
        add(f"tie_turnbuckle_{sl}", "base", rod(pt(xt0), pt(xt1), 2.0), C["brass"], mass=1.5, material="brass", dyn=True,
            note="M3 turnbuckle: sets the cable preload")

# =========================================================================== BOGIE (left, link frame at the apex)
LS = P["leg_span"] / 2
AH = P["apex_h"]
dyb = P["beam_y"] - P["bogie_y"]             # pair plate offset from the bogie plane
HP = P["pair_pivot_h"]
GAP = P["dual_gap"]
DO = G.dual_offset()                           # tyre centre off the carrier centre (dual)
CAP_Y = DO - P["wheel_w"] / 2 - 18.5           # N20 end-cap face, off the carrier centre (dual)
TAB_T = 5.0                                    # leg-end lug thickness (y) that runs between the two end caps
DROP = 16.0                                    # leg main web stops this far above the roll pin
LX = LS if TANDEM else LS - P["leg_boss_in"]     # leg end x (dual: the boss beside the carrier)
legs = []
if TANDEM:
    for sx in (-1, 1):
        legs.append(xz_plate([(0, 0, 12.0), (sx * LS, -AH, 8.5)], -5.0, 5.0, 40))
else:
    # dual: the main web ends DROP above the pin; a thin lug drops into the slot between the two N20 end
    # caps and ends in a boss along x that carries the roll pin (on the axle line when pair_pivot_h = 0)
    # each leg ends in a boss on the axle line, on the apex side of its carrier (the upright TT motor fills the
    # carrier centre); the roll pin is pressed into the boss and runs outwards into the carrier's roll tube
    for sx in (-1, 1):
        legs.append(xz_plate([(0, 0, 12.0), (sx * LX, -AH, 5.5)], -5.0, 5.0, 40))
        legs.append(cyl(5.0, 12.0, (min(sx * (LX - 6.0), sx * (LX + 6.0)), 0, -AH), (1, 0, 0)))
hub = cyl(13.0, 12.0, (0, -6, 0), (0, 1, 0))
if TIE:
    # bogie-tie lever: a web up from the hub with two 3 mm cable-post holes, r = tie_arm_r and tie_arm_f, so one
    # printed part serves all four bogies (front bogies take the post in the outer hole, rear ones in the inner)
    legs.append(xz_plate([(0, 0, 9.0), (0, P["tie_arm_f"], 4.6)], -4.0, 4.0, 32))
bogie = fuse(legs + [hub])
# lightening slots in the legs, bores
tools = []
for sx in (-1, 1):
    a = (sx * LX * 0.30, -AH * 0.30); b = (sx * LX * 0.70, -AH * 0.70)
    tools.append(slot_xz(a, b, 3.2, -6, 6))
tools += [cyl(8.0, 20, (0, -10, 0), (0, 1, 0))]
if TIE:
    tools += [cyl(1.55, 20, (0, -10, z), (0, 1, 0)) for z in (P["tie_arm_r"], P["tie_arm_f"])]
if TANDEM:
    tools += [cyl(2.0, 20, (sx * LS, -10, -AH), (0, 1, 0)) for sx in (-1, 1)]
else:
    tools += [cyl(1.45, 14, (min(sx * (LX - 7.0), sx * (LX + 7.0)), 0, -AH), (1, 0, 0)) for sx in (-1, 1)]
bogie = cut(bogie, tools)
bogie = soften(bogie, 0.8)
add("bogie_frame", "bogie", bogie, C["ember"], note="printed PLA inverted-V bogie, ember")
if TANDEM:
    add("bogie_bearing", "bogie", cyl(9.5, 1.4, (0, 6, 0), (0, 1, 0)).fuse(cyl(8.0, 5, (0, -6, 0), (0, 1, 0))).cut(
        cyl(4.0, 10, (0, -8, 0), (0, 1, 0))), C["metal"], mass=0.0, render_only=True)
    add("bogie_bolt", "bogie", cyl(6.5, 3.2, (0, 7.4, 0), (0, 1, 0)).fuse(cyl(4.0, 20, (0, -12, 0), (0, 1, 0))),
        C["motor_cap"], mass=6.0, material="steel", note="M8 shoulder bolt + nut")
    for sx in (-1, 1):
        pin = cyl(2.0, 5.0 + dyb + 4.0, (sx * LS, -5.5, -AH), (0, 1, 0)).fuse(cyl(4.2, 1.6, (sx * LS, -6.6, -AH), (0, 1, 0)))
        add(f"pair_pin_{'f' if sx > 0 else 'r'}", "bogie", pin, C["metal"], mass=1.5, material="steel", note="M4 pivot pin")
else:
    # F688ZZ flanged bearing pressed into the hub (outer race turns with the bogie; bolt is in base_link)
    add("bogie_bearing", "bogie", cyl(9.0, 1.2, (0, -7.2, 0), (0, 1, 0)).fuse(cyl(8.0, 5, (0, -6, 0), (0, 1, 0))).fuse(
        cyl(8.0, 5, (0, 1, 0), (0, 1, 0))).cut(cyl(4.0, 20, (0, -10, 0), (0, 1, 0))), C["metal"], mass=8.0,
        material="steel", note="2 x F688ZZ flanged bearing 8x16x5")
    for sx in (-1, 1):
        pin = cyl(1.5, 25.0, (min(sx * (LX - 6.0), sx * (LX + 19.0)), 0, -AH), (1, 0, 0))
        add(f"roll_pin_{'f' if sx > 0 else 'r'}", "bogie", pin, C["metal"], mass=1.2, material="steel",
            note="3 mm x 25 steel roll pin, pressed into the leg boss, runs in the carrier tube")

# =========================================================================== PAIR BEAM (left, link frame at its pivot)
HP = P["pair_pivot_h"]
offs = G.wheel_offsets()
wy = offs[0][1] + (P["track"] / 2 - P["beam_y"])       # wheel centre y in the pair frame (tandem)
y_face = wy - P["wheel_w"] / 2                          # wheel inner face
N20_GB, N20_MOT, N20_CAP = 9.0, 15.0, 4.0
if TANDEM:
    ax = [o[0] for o in offs]
    beam = xz_plate([(ax[0], -HP, 8.5), (0, 0, 9.0), (ax[1], -HP, 8.5)], -3.0, 3.0, 40)
    beam = beam.cut(slot_xz((ax[1] * 0.45, -HP * 0.5 - 1), (ax[0] * 0.45, -HP * 0.5 - 1), 2.6, -4, 4))
    pods = []
    for xw in ax:
        pod = rbox(xw - 8.0, xw + 8.0, y_face - 1.0 - N20_GB - 8.0, y_face - 1.0, -HP - 7.5, -HP + 7.5, 3.0, "y")
        pods.append(pod)
    beam = fuse([beam] + pods)
    beam = beam.cut(cyl(2.1, 20, (0, -10, 0), (0, 1, 0)))
    beam = soften(beam, 0.6)
    add("pair_beam", "pair", beam, C["body2"], note="printed beam + 2 N20 motor pods")
    add("pair_bushing", "pair", cyl(5.0, 7.4, (0, -3.7, 0), (0, 1, 0)).cut(cyl(2.1, 10, (0, -5, 0), (0, 1, 0))), C["brass"],
        mass=1.0, material="brass", note="oilite bushing 4x8")
    for i, xw in enumerate(ax):
        y0 = y_face - 1.0
        gb = box(xw - 6, xw + 6, y0 - N20_GB, y0, -HP - 5, -HP + 5)
        mot = box(xw - 6, xw + 6, y0 - N20_GB - N20_MOT, y0 - N20_GB, -HP - 5, -HP + 5)
        mot = mot.makeFillet(2.5, edges_parallel(mot, "y"))
        capb = box(xw - 5.5, xw + 5.5, y0 - N20_GB - N20_MOT - N20_CAP, y0 - N20_GB - N20_MOT, -HP - 4.5, -HP + 4.5)
        tabs = fuse([box(xw + d - 0.8, xw + d + 0.8, y0 - N20_GB - N20_MOT - N20_CAP - 2.0, y0 - N20_GB - N20_MOT - N20_CAP, -HP - 1, -HP + 1)
                     for d in (-3.0, 3.0)])
        add(f"n20_{i}_gearbox", "pair", gb, C["brass"], mass=4.0, material="brass")
        add(f"n20_{i}_motor", "pair", mot, C["metal"], mass=7.0, material="steel", note="N20 6 V gearmotor")
        add(f"n20_{i}_cap", "pair", capb.fuse(tabs), C["motor_cap"], mass=1.0, material="PA")
        add(f"n20_{i}_shaft", "pair", cyl(1.5, 9.0, (xw, y0, -HP), (0, 1, 0)), C["metal"], mass=0.0, render_only=True)
else:   # dual: lorry-style twin wheels on ONE dual-shaft TT gear motor; the carrier rolls about x on the axle line
    # left link frame at the roll axis; +y = outboard.  The motor stands upright in the gap, housing centred (y = 0),
    # nub face inboard; OUTER tyre on the +y shaft stub, INNER tyre on the -y stub.
    zc = -HP                                        # axle line
    HT = TT.THICK / 2
    for nm, sh, col, mass, mat in TT.parts(TT.upright((0, -HT, zc), -1)):
        add(f"tt_{nm}", "pair", sh, C[col], mass=mass, material=mat,
            note="TT gear motor 1:%d, dual shaft, 3-6 V (yellow), 30.6 g: drives both tyres of the set" % P["motor_ratio"]
            if nm == "housing" else "")
    PT = 3.0                                        # mount plate on the nub face
    plate = rbox(-TT.WIDTH / 2, TT.WIDTH / 2, -HT - PT, -HT, zc - 13.0, zc + 27.0, 3.0, "y")
    tubes, walls = [], []
    X0, TL = TT.WIDTH / 2 + 0.4, 13.0               # roll tubes fore and aft of the gearbox, on the axle line
    for sx in (-1, 1):
        tubes.append(cyl(5.0, TL, (min(sx * X0, sx * (X0 + TL)), 0, zc), (1, 0, 0)))
        x0, x1 = sorted((sx * (X0 - 0.1), sx * (X0 + 3.0)))
        walls.append(box(x0, x1, -HT - PT, 5.0, zc - 5.0, zc + 5.0))
    car = fuse([plate] + tubes + walls)
    car = cut(car, [cyl(2.65, TL + 2, (min(sx * (X0 + 1.0), sx * (X0 + TL + 1.0)) - (1 if sx < 0 else 0), 0, zc), (1, 0, 0)) for sx in (-1, 1)]
              + [cyl(4.3, 12, (0, -HT - PT - 4, zc), (0, 1, 0)), cyl(2.2, 12, (0, -HT - PT - 4, zc + TT.NUB[0]), (0, 1, 0))]
              + [cyl(1.6, 12, (sx * TT.HOLE_DX, -HT - PT - 4, zc + TT.HOLE_DY), (0, 1, 0)) for sx in (-1, 1)])
    car = soften(car, 0.5)
    add("dual_carrier", "pair", car, C["body2"], note="printed carrier: TT motor mount plate + roll tubes fore and aft (one part fits all 8)")
    for sx in (-1, 1):
        bs = []
        for xa in (X0 + 1.0, X0 + TL - 3.0):
            bs.append(cyl(2.6, 3.0, (min(sx * xa, sx * (xa + 3.0)), 0, zc), (1, 0, 0)))
        bs.append(cyl(3.4, 0.6, (min(sx * (X0 + TL), sx * (X0 + TL + 0.6)), 0, zc), (1, 0, 0)))
        bu = fuse(bs).cut(cyl(1.5, 80, (-40, 0, zc), (1, 0, 0)))
        add(f"roll_bushing_{'f' if sx > 0 else 'r'}", "pair", bu, C["brass"], mass=1.0, material="brass",
            note="2 x 3x5x3 oilite bushing (the tube on the leg side carries the roll pin)")
    bolts = fuse([cyl(1.5, TT.THICK + PT + 4.5, (sx * TT.HOLE_DX, -HT - PT - 2.2, zc + TT.HOLE_DY), (0, 1, 0))
                  .fuse(cyl(2.7, 2.2, (sx * TT.HOLE_DX, HT, zc + TT.HOLE_DY), (0, 1, 0))) for sx in (-1, 1)])
    add("tt_bolts", "pair", bolts, C["metal"], mass=3.0, material="steel", note="2 x M3 x 25 + nyloc nuts")

# =========================================================================== WHEEL (left, link frame at the axle centre)
WW = P["wheel_w"]
r_t = R - 1.6                 # tyre carcass radius (lugs reach R)
r_h = R - 7.0                 # hub radius
tyre = cyl(r_t, WW, (0, -WW / 2, 0), (0, 1, 0)).cut(cyl(r_h - 0.01, WW + 2, (0, -WW / 2 - 1, 0), (0, 1, 0)))
try:
    tyre = tyre.makeFillet(3.0, [e for e in tyre.Edges if e.Curve.TypeId == "Part::GeomCircle" and abs(e.Curve.Radius - r_t) < 1e-3])
except Exception:
    pass
lugs = []
NL = 18
for k in range(NL):
    a = 360.0 * k / NL
    for sgn in (-1, 1):   # chevron: two angled blocks meeting near the centre line
        lug = box(-1.6, 1.6, 0.0, WW / 2 - 1.5, r_t - 1.0, R)
        if sgn < 0:
            lug = lug.mirror(V(0, 0, 0), V(0, 1, 0))
        sh = lug.copy()
        # shear the block into a chevron by rotating it about the radial axis
        sh.rotate(V(0, 0, 0), V(0, 0, 1), sgn * 22.0)
        sh.rotate(V(0, 0, 0), V(0, 1, 0), a)
        lugs.append(sh)
tyre = tyre.fuse(lugs).removeSplitter()
tyre = tyre.common(cyl(R, WW, (0, -WW / 2, 0), (0, 1, 0)))
add("tyre", "wheel", tyre, C["tire"], material="TPU", note="TPU 95A chevron tread")
if TANDEM:
    HW_ = 16.0
    hub = cyl(r_h, HW_, (0, -HW_ / 2, 0), (0, 1, 0))
    hub = hub.cut(cyl(r_h - 2.5, HW_ - 5.0, (0, -HW_ / 2 + 2.5, 0), (0, 1, 0)).cut(cyl(6.0, HW_, (0, -HW_ / 2, 0), (0, 1, 0))))
    for k in range(6):
        a = 2 * math.pi * k / 6 + math.pi / 6
        hub = hub.cut(cyl(3.6, HW_ + 2, (12.0 * math.cos(a), -HW_ / 2 - 1, 12.0 * math.sin(a)), (0, 1, 0)))
    hub = hub.cut(cyl(1.55, HW_ + 2, (0, -HW_ / 2 - 1, 0), (0, 1, 0)))
    add("hub", "wheel", hub, C["ember"], note="printed PLA hub, ember")
    add("hubcap", "wheel", cyl(5.0, 2.0, (0, HW_ / 2, 0), (0, 1, 0)).fuse(cyl(3.0, 1.0, (0, HW_ / 2 + 2, 0), (0, 1, 0))),
        C["motor_cap"], mass=1.0, material="steel", note="M2 screw + cap")
else:
    # symmetric hub: a 9.2 mm deep cup each side (the N20 gearbox sits in the motor-side cup), a 2 mm web with
    # a 3 mm D-bore in the middle, 6 lightening holes in the rim.  Symmetric, so the same wheel mesh is the
    # outer and the inner tyre of every dual set.
    HW_ = WW - 2.0
    hub = cyl(r_h, HW_, (0, -HW_ / 2, 0), (0, 1, 0))
    for sg in (1, -1):
        hub = hub.cut(cyl(9.2, HW_ / 2 - 1.0 + 0.5, (0, sg * 1.0, 0), (0, sg, 0)))
        hub = hub.cut(cyl(r_h - 2.2, HW_ / 2 - 2.6 + 0.5, (0, sg * 2.6, 0), (0, sg, 0)).cut(
            cyl(11.4, HW_, (0, -HW_ / 2, 0), (0, 1, 0))))
    for k in range(6):
        a = 2 * math.pi * k / 6 + math.pi / 6
        hub = hub.cut(cyl(2.6, HW_ + 2, (15.4 * math.cos(a), -HW_ / 2 - 1, 15.4 * math.sin(a)), (0, 1, 0)))
    # a boss each side reaches the TT housing over the shaft stub (5.4 mm double-D); symmetric, so the same wheel is
    # the outer and the inner tyre: the boss on the far side stands 7 mm proud of the tyre like a hub cap
    BL = DO - (TT.THICK / 2 + TT.BOSS + 0.4)
    hub = hub.fuse(cyl(6.0, 2 * BL, (0, -BL, 0), (0, 1, 0)))
    hub = hub.cut(cyl(2.75, 2 * BL + 2, (0, -BL - 1, 0), (0, 1, 0)))
    add("hub", "wheel", soften(hub, 0.4), C["ember"], note="printed PLA hub, ember, symmetric: double-D boss each side")
    add("shaft_clip", "wheel", cyl(2.4, 1.0, (0, 0.5, 0), (0, 1, 0)), C["metal"], mass=0.4, material="steel",
        note="M2.5 x 12 screw into the TT shaft end (inside the boss)")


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


types = {t: type_props(t) for t in ("base", "bogie", "pair", "wheel")}
types["wheel"]["rotor_reflected_kg_m2"] = P["motor_rotor_reflected"] / 2

# frames (mm -> m), all in base_link
def rotp(pt, deg, c):
    a = math.radians(deg); x, z = pt[0] - c[0], pt[2] - c[2]
    return (c[0] + x * math.cos(a) + z * math.sin(a), pt[1], c[2] - x * math.sin(a) + z * math.cos(a))


phone_c = rotp(pc, tilt, piv)
cam_p = rotp((xb + 3.0, lens_pos[1][0], lens_pos[1][1]), tilt, piv)      # main (wide) lens
top_p = rotp((mx, 0, pb + ph), tilt, piv)
frames = dict(
    imu_link=dict(xyz_m=[c / 1000.0 for c in IMU_XYZ], note="MPU-6050 on the electronics tray, x fwd, z up"),
    phone_link=dict(xyz_m=[c / 1000.0 for c in phone_c], rpy=[0.0, math.radians(tilt), 0.0],
                    note="phone geometric centre; x = out of the back (camera side), tilted nose-down by phone_tilt"),
    phone_camera_link=dict(xyz_m=[c / 1000.0 for c in cam_p], rpy=[0.0, math.radians(tilt), 0.0],
                           note="iPhone 13 rear wide camera (approx +-3 mm); x = optical axis, looks forward and down"),
    overall_height_mm=top_p[2] + G.apex_ground_z(),
)
breakdown = {}
for p in PARTS:
    if p["mass"] <= 0:
        continue
    key = p["link"] + ":" + p["name"].split("_")[0]
    breakdown[key] = round(breakdown.get(key, 0.0) + p["mass"], 2)

sys.path.insert(0, HERE)
from export_models import assemble_mp  # noqa: E402  (pure numpy; expands the 4 types onto 29 links)
mp = assemble_mp(types, frames, breakdown, source="cad")
mp["bom_counts"] = (dict(n20=16, tyres=16, bogies=4, pair_beams=8, flanged_bearings=4, bushings=8) if TANDEM else
                    dict(tt_motor=8, tyres=16, bogies=4, dual_carriers=8, flanged_bearings=8, roll_bushings=32, roll_pins=8,
                         m8_shoulder_bolts=4, **(dict(tie_cables=2, tie_springs=2, tie_sheaves=2, tie_posts=4) if TIE else {})))
os.makedirs(os.path.join(BUILD, "parts"), exist_ok=True)
os.makedirs(os.path.join(ROBOT, "meshes"), exist_ok=True)
with open(os.path.join(HERE, "mass_properties.json"), "w") as f:
    json.dump(mp, f, indent=1)


# =========================================================================== outputs
def mirrored(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


VARIANTS = [("base", "base_link", False), ("bogie", "bogie_left", False), ("bogie", "bogie_right", True),
            ("pair", "pair_left", False), ("pair", "pair_right", True), ("wheel", "wheel_left", False),
            ("wheel", "wheel_right", True)]
manifest = dict(variants={}, tree=G.tree(), params=P)
for t, vname, mir in VARIANTS:
    lst = []
    msh_all = Mesh.Mesh()
    for i, p in enumerate([q for q in PARTS if q["link"] == t]):
        sh = mirrored(p["shape"]) if mir else p["shape"]
        fine = t == "base" and p["name"].startswith(("iphone", "phone", "face", "body", "top", "mast"))
        msh = MeshPart.meshFromShape(Shape=sh, LinearDeflection=0.2 if fine else 0.3, AngularDeflection=0.4)
        fn = f"{vname}_{i:02d}_{p['name']}.stl"
        msh.write(os.path.join(BUILD, "parts", fn))
        lst.append(dict(file=fn, name=p["name"], color=p["color"], mass_g=round(p["mass"], 2), attach=p["attach"], dyn=p["dyn"]))
        if not p["render_only"] and not p["dyn"] and not p["attach"]:   # tie cable / posts move with the bogies: not in base_link.stl
            msh_all.addMesh(MeshPart.meshFromShape(Shape=sh, LinearDeflection={"base": 0.6, "wheel": 0.8}.get(t, 0.45),
                                                   AngularDeflection=0.6 if t != "wheel" else 0.9))
    manifest["variants"][vname] = lst
    mat = App.Matrix(); mat.scale(0.001, 0.001, 0.001)
    msh_all.transform(mat)
    msh_all.write(os.path.join(ROBOT, "meshes", vname + ".stl"))
    print(f"mesh {vname}: {msh_all.CountFacets} facets")
with open(os.path.join(BUILD, "parts.json"), "w") as f:
    json.dump(manifest, f, indent=1)

# FreeCAD document: every link placed at its zero-pose location, grouped per link
doc = App.newDocument("Rover")
try:
    import Spreadsheet  # noqa: F401
    sp = doc.addObject("Spreadsheet::Sheet", "Params")
    for i, (k, v) in enumerate(P.items()):
        sp.set(f"A{i + 1}", k); sp.set(f"B{i + 1}", str(v))
except Exception:
    pass
cache = {}
for n in G.tree():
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
        o.addProperty("App::PropertyString", "Colour", "Rover"); o.Colour = p["color"]
        o.addProperty("App::PropertyFloat", "MassGrams", "Rover"); o.MassGrams = float(p["mass"])
        grp.addObject(o)
doc.recompute()
doc.saveAs(os.path.join(HERE, "Rover.FCStd"))

tot = mp["total"]
print("ROVER mass %.1f g  CoM(base) = (%.1f, %.1f, %.1f) mm  CoM height %.1f mm  base origin %.1f mm"
      % (tot["mass_kg"] * 1000, *(c * 1000 for c in tot["com_m"]), tot["com_height_above_ground_m"] * 1000,
         tot["base_origin_height_m"] * 1000))
for t, v in types.items():
    print(t, round(v["mass_kg"] * 1000, 1), "g", [round(c * 1000, 2) for c in v["com_m"]],
          {k: "%.2e" % x for k, x in v["inertia_kg_m2"].items()})
