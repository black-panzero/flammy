"""Flamy 1 body shell - parametric FreeCAD model of a printed two-half body for the TT DC drive.

    freecadcmd robots/flamy_dc/cad/body/build_body.py                    # option A: phone locked in the latched holder
    FLAMY_HEAD=magsafe freecadcmd robots/flamy_dc/cad/body/build_body.py # option B: MagSafe puck (phone lifts off)

Environment (all optional):
    FLAMY_HEAD     = lock (default) | magsafe
    FLAMY_BORE_FIT = mm added to the wheel's D-bore radius and flat (default -0.05 = tight; print the fit gauge first)
    FLAMY_BATTERY  = 2s18650 (default) | 3s18650 | 2s21700
    FLAMY_TAIL     = up (default, stowed) | down (parked pose: writes a second render set only)

Frame: origin at the axle centre, x forward (screen side), y left, z up, millimetres - the same frame as
robots/flamy/cad/build_flamy.py.  The neck and the phone holder are NOT redrawn here: they are read from the current
Flamy 1 model (../Flamy_TT.FCStd, written by build_flamy.py) and stood on the new roof, so the head stays one design.

Outputs (in this folder):
    Flamy1_Body_<head>.FCStd, flamy1_body_<head>.step     the assembly
    parts/*.step                                           every printed part as a STEP solid (robot frame)
    print/*.stl                                            every printed part, already turned to its print orientation
    body_report_<head>.json                                masses, centre of mass, checks, print table
    ../build/body_<head>[_taildown]/ + .json               scratch part meshes for render_body.py (git-ignored)

Design rules: no glue anywhere; every printed part prints without supports in the orientation it is exported in
(the report lists the unsupported overhang area per part); the two shell halves meet on the x = 0 plane (the plane
through the wheel axis) and are pulled together by 4 x M3 x 20 from the front, 2 left + 2 right.
"""
import json
import math
import os

import FreeCAD as App
import Part
import MeshPart

V = App.Vector
HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
if not os.path.exists(os.path.join(HERE, "build_body.py")):
    HERE = os.path.join(os.getcwd(), "robots", "flamy_dc", "cad", "body")
CAD = os.path.dirname(HERE)                                   # robots/flamy_dc/cad
REF_FCSTD = os.path.join(CAD, "Flamy_TT.FCStd")
REF_MP = os.path.join(CAD, "mass_properties.json")

HEAD = os.environ.get("FLAMY_HEAD", "lock").strip().lower()
if HEAD not in ("lock", "magsafe"):
    raise SystemExit("FLAMY_HEAD must be 'lock' or 'magsafe'")
FIT = float(os.environ.get("FLAMY_BORE_FIT", -0.05))
BATTERY = os.environ.get("FLAMY_BATTERY", "2s18650").strip().lower()
TAIL = os.environ.get("FLAMY_TAIL", "up").strip().lower()
# Boards: PCB length x width in mm (sold modules differ by supplier: measure yours and override with
# FLAMY_BOARD_MCU / _DRIVER / _IMU / _BUCK = "length,width").  Each board clips into a cradle sized from these.
BOARD_SIZES = dict(
    mcu=dict(esp32s3=(62.74, 25.4), esp32=(51.6, 28.3)),          # ESP32-S3-DevKitC-1 (Espressif drawing) | DevKit V1 30-pin
    driver=dict(drv8833=(18.5, 16.0), drv8833_pololu=(20.3, 12.7), drv8833_adafruit=(26.7, 17.8), tb6612=(20.5, 20.5)),
    imu=dict(gy521=(21.0, 16.0)),
    buck=dict(lm2596=(43.2, 21.0), mp1584=(22.0, 17.0)),
    bms=dict(bms2s=(47.0, 16.0), hx2s=(36.0, 8.0)),                                    # 2S protection board
)
BOARD_PICK = dict(mcu=os.environ.get("FLAMY_MCU", "esp32s3"), driver=os.environ.get("FLAMY_DRIVER", "drv8833"),
                  imu="gy521", buck=os.environ.get("FLAMY_BUCK", "lm2596"), bms=os.environ.get("FLAMY_BMS", "hx2s"))
BOARD = {}
for _k, _v in BOARD_PICK.items():
    if _v not in BOARD_SIZES[_k]:
        raise SystemExit("FLAMY_%s must be one of %s" % (_k.upper(), ", ".join(BOARD_SIZES[_k])))
    BOARD[_k] = BOARD_SIZES[_k][_v]
    _o = os.environ.get("FLAMY_BOARD_" + _k.upper())
    if _o:
        BOARD[_k] = tuple(float(x) for x in _o.split(","))
BATTERIES = {   # holder length (y), width (x), height, mass g, label
    "2s18650": (77.0, 41.0, 21.0, 104.0, "2 x 18650 in a 77 x 41 x 21 holder, 7.4 V"),
    "3s18650": (77.0, 61.5, 21.0, 152.0, "3 x 18650 in a 77 x 61.5 x 21 holder, 11.1 V"),
    "2s21700": (77.6, 47.0, 24.5, 150.0, "2 x 21700 in a 77.6 x 47 x 24.5 holder, 7.4 V"),
}
if BATTERY not in BATTERIES:
    raise SystemExit("FLAMY_BATTERY must be one of %s" % ", ".join(BATTERIES))

# --------------------------------------------------------------------------- parameters
P = dict(
    # TT gear motor: measured on the three CAD models in "motor cad" (see docs/BODY_SHELL.md for the comparison)
    tt_w=22.5, tt_t=18.8,                    # gearbox width (across the shaft) / thickness (along the shaft)
    tt_below=11.25, tt_gb_top=37.2,          # gearbox end below the shaft / gearbox-to-can step above it
    tt_can_top=54.0, tt_can_r=9.9, tt_can_proud=1.2,   # motor can end above the shaft; can radius; proud of the inner face
    tt_tab=(5.0, 3.0, 4.95),                 # screw tab under the gearbox end: width, thickness, length
    tt_shaft_d=5.4, tt_shaft_flat=3.7, tt_shaft_len=9.0, tt_collar=(3.6, 1.1),   # double-D shaft; collar radius, height
    tt_nub_z=11.2, tt_nub_d=3.8, tt_nub_h=2.0,         # locating nub on the output face, towards the can
    tt_hole_z=20.6, tt_hole_x=8.8, tt_hole_d=3.0,      # 2 x M3 through holes
    tt_mass=30.6,
    # body shell
    bd=42.0, bw=62.0, zb=-30.0, zt=95.0, rb=18.0, rt=26.0,   # half depth, half width, bottom, top, corner radii (front view)
    wall=2.4, edge_c=3.0, edge_r=14.0,       # wall; front/back edge = 45 deg chamfer then an arc (prints without support)
    gap=0.2,                                 # running clearance around bought parts
    # wheel
    wheel_d=100.0, wheel_w=22.0, wheel_gap=1.5, tyre_t=4.0,
    tyre_in=3.3, tyre_out=1.7, tyre_c=1.5,   # tyre band: inset from the wheel's inner / outer face, shoulder chamfer
    bore_fit=FIT,
    # shelves and battery bay
    s1_z=4.1, s2_z=57.0, shelf_t=2.4,      # shelf_high: 3 mm over the motor cans, 25 mm of headroom above the ESP32 pins
    # tail: a parking leg in a centre slot on the back, on an MG90S whose axis is parallel to the wheel axle.
    # pivot (x, z) from the axle.  The MG90S cannot lift the body (0.18 N m against 0.95), so the leg only props the
    # parked robot: it is either stowed (up the back) or fully down, and its length is worked out below so that the
    # body then leans back `tail_park_deg` with the foot `tail_over_deg` past the point under the servo axis.  The
    # floor force then runs within a few mm of the axis and pushes the leg towards a hard stop in the body,
    # `tail_stop_deg` further on.
    tail_px=-33.0, tail_pz=18.0, tail_w=8.0, tail_d=7.0, tail_park_deg=10.0, tail_over_deg=4.0, tail_stop_deg=3.0,
    # head
    head_dx=12.0,                            # the reference neck stands at x = -10; here the pan axis is at x = +2
)
BD, BW, ZB, ZT, RB, RT, T = P["bd"], P["bw"], P["zb"], P["zt"], P["rb"], P["rt"], P["wall"]
GBF = BW - T                                 # gearbox output face |y| (it lies against the inside of the side wall)
GIN = GBF - P["tt_t"]                        # gearbox inner face |y|
FIN_OUT = GIN - P["gap"]; FIN_IN = FIN_OUT - 1.8          # keeper fin
RW = P["wheel_d"] / 2.0
Y_WIN = BW + P["wheel_gap"]; Y_WOUT = Y_WIN + P["wheel_w"]
PETG, TPU = 1.27e-3, 1.21e-3                 # g/mm^3
C = dict(shell="#F1EFEA", shell2="#E4E1DA", graphite="#34363A", tyre="#2B2A29", ember="#FF5B1F", metal="#A9AEB3",
         tt_yellow="#E8B420", pcb="#1F2A24", pcb_blue="#1D3557", pcb_green="#1E5B3A", battery="#2E4A6B",
         servo="#27408B", phone="#2A2C31", screen="#070708", eye="#FFF4E8", neck="#C9C6BF", magnet="#8C9096", stalk="#34363A")

PARTS = []


def add(name, shape, color, mass=None, rho=None, k=0.92, explode=(0, 0, 0), group="body", printed=None, link="base_link",
        note="", render_only=False, material=None):
    """mass in g for bought parts; rho (g/mm^3) x volume x k for printed ones (k = wall/infill fill factor)."""
    if mass is None:
        mass = rho * sum(s.Volume for s in shape.Solids) * k if rho else 0.0
    PARTS.append(dict(name=name, shape=shape, color=color, mass=mass, explode=explode, group=group, printed=printed,
                      link=link, note=note, render_only=render_only,
                      material=material or (("TPU" if rho == TPU else "PETG") if rho else "bought")))


# --------------------------------------------------------------------------- helpers
def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


def cyl(r, h, base, d):
    return Part.makeCylinder(r, h, V(*base), V(*d))


def cyl_x(r, x0, x1, y, z):
    x0, x1 = sorted((x0, x1))
    return cyl(r, x1 - x0, (x0, y, z), (1, 0, 0))


def cyl_y(r, y0, y1, x=0.0, z=0.0):
    y0, y1 = sorted((y0, y1))
    return cyl(r, y1 - y0, (x, y0, z), (0, 1, 0))


def cyl_z(r, z0, z1, x, y):
    z0, z1 = sorted((z0, z1))
    return cyl(r, z1 - z0, (x, y, z0), (0, 0, 1))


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


def rr_wire(x, hw, z0, z1, rb, rt):
    """Rounded rectangle in the plane x = const: half width hw, z0..z1, bottom / top corner radii."""
    def arc(cy, cz, r, a0, a1):
        p = [V(x, cy + r * math.cos(math.radians(a)), cz + r * math.sin(math.radians(a))) for a in (a0, (a0 + a1) / 2.0, a1)]
        return Part.Arc(p[0], p[1], p[2]).toShape()

    def line(a, b):
        return Part.makeLine(V(x, a[0], a[1]), V(x, b[0], b[1]))
    e = [line((-hw + rb, z0), (hw - rb, z0)), arc(hw - rb, z0 + rb, rb, -90, 0), line((hw, z0 + rb), (hw, z1 - rt)),
         arc(hw - rt, z1 - rt, rt, 0, 90), line((hw - rt, z1), (-hw + rt, z1)), arc(-hw + rt, z1 - rt, rt, 90, 180),
         line((-hw, z1 - rt), (-hw, z0 + rb)), arc(-hw + rb, z0 + rb, rb, 180, 270)]
    return Part.Wire(e)


def outline(x, ins):
    return rr_wire(x, BW - ins, ZB + ins, ZT - ins, max(RB - ins, 0.8), max(RT - ins, 0.8))


def half_solid(s, base=0.0):
    """One half (s = +1 front, -1 rear) of the body envelope, shrunk by `base` (base = wall gives the cavity).
    Edge towards the face: 45 deg chamfer, then an arc that ends tangent to the side - no overhang steeper than
    45 deg when the half is printed face down."""
    R = P["edge_r"] - base; c = P["edge_c"]; face = BD - base
    k45 = math.cos(math.radians(45.0))
    w0 = outline(s * face, base + c + R * (1 - k45))
    w1 = outline(s * (face - c), base + R * (1 - k45))
    ws = [w1]
    for psi in (56.25, 67.5, 78.75, 90.0):
        ws.append(outline(s * (face - c - R * k45 + R * math.cos(math.radians(psi))), base + R * (1 - math.sin(math.radians(psi)))))
    de = c + R * k45
    cham = Part.makeLoft([w0, w1], True, True)
    try:
        arc = Part.makeLoft(ws, True, False)
        if not arc.isValid():
            raise ValueError
    except Exception:
        arc = Part.makeLoft(ws, True, True)
    prism = Part.Face(outline(s * (face - de), base)).extrude(V(-s * (face - de), 0, 0))
    return fuse([prism, arc, cham])


def ring(ins0, ins1, x0, x1):
    """Band between two outlines (ins0 < ins1), from x0 to x1."""
    a = Part.Face(outline(x0, ins0)).extrude(V(x1 - x0, 0, 0))
    b = Part.Face(outline(x0 - 1.0, ins1)).extrude(V(x1 - x0 + 2.0, 0, 0))
    return a.cut(b)


def dd_bore(fit, y0, y1):
    """Double-D bore along y for the TT shaft: round d + 2 fit, flats flat + 2 fit apart (flat normals along x)."""
    r = P["tt_shaft_d"] / 2.0 + fit; f = P["tt_shaft_flat"] / 2.0 + fit
    return cyl_y(r, y0, y1).common(box(-f, f, y0 - 1, y1 + 1, -r - 1, r + 1))


def mg90s():
    """MG90S: spline along +z, tab underside at z = 0, shaft axis at x = y = 0 (as in build_flamy.py)."""
    case = box(-16.9, 5.9, -6.1, 6.1, -15.9, 6.7)
    tabs = cut(box(-21.55, 10.55, -6.1, 6.1, 0.0, 2.5), [cyl_z(1.1, -1, 4, -5.5 + sx * 13.9, 0) for sx in (-1, 1)])
    return fuse([case, tabs, cyl_z(5.9, 6.7, 10.7, 0, 0)]), cyl_z(2.4, 10.7, 13.9, 0, 0)


def mirror_y(shape):
    return shape.mirror(V(0, 0, 0), V(0, 1, 0))


# =========================================================================== TT motor (reference solid)
def tt_motor(sy):
    gb = box(-P["tt_w"] / 2, P["tt_w"] / 2, GIN, GBF, -P["tt_below"], P["tt_gb_top"])
    tw, tt_, tl = P["tt_tab"]
    yc = GBF - P["tt_t"] / 2.0
    tab = box(-tw / 2, tw / 2, yc - tt_ / 2, yc + tt_ / 2, -P["tt_below"] - tl, -P["tt_below"])
    collar = cyl_y(P["tt_collar"][0], GBF, GBF + P["tt_collar"][1])
    nub = cyl_y(P["tt_nub_d"] / 2.0, GBF, GBF + P["tt_nub_h"], z=P["tt_nub_z"])
    shaft = dd_bore(0.0, GBF + P["tt_collar"][1], GBF + P["tt_shaft_len"]).fuse(cyl_y(P["tt_shaft_d"] / 2, GBF, GBF + P["tt_collar"][1]))
    body = fuse([gb, tab, collar, nub])
    body = cut(body, [cyl_y(P["tt_hole_d"] / 2.0, GIN - 1, GBF + 1, x=sx * P["tt_hole_x"], z=P["tt_hole_z"]) for sx in (-1, 1)])
    ycan = GBF - P["tt_t"] / 2.0 - 0.7                       # the can sits 0.7 mm towards the inner face
    can = cyl_z(P["tt_can_r"], P["tt_gb_top"], P["tt_can_top"] - 5.0, 0.0, ycan).fuse(cyl_z(7.8, P["tt_can_top"] - 5.0, P["tt_can_top"], 0.0, ycan))
    out = [body, can, shaft]
    return [mirror_y(s) for s in out] if sy < 0 else out


for sy, nm in ((1, "L"), (-1, "R")):
    b, c_, sh = tt_motor(sy)
    add(f"motor_{nm}", b, C["tt_yellow"], mass=13.0, explode=(0, sy * 34, 0), group="drive", note="TT gear motor 1:48, gearbox")
    add(f"motor_{nm}_can", c_, C["metal"], mass=P["tt_mass"] - 13.0, explode=(0, sy * 34, 0), group="drive")
    add(f"motor_{nm}_shaft", sh, "#F4F4F0", mass=0.0, explode=(0, sy * 34, 0), group="drive", render_only=True)

# =========================================================================== shell halves
OUT = {s: half_solid(s) for s in (1, -1)}
CAV = {s: half_solid(s, T) for s in (1, -1)}
CAVC = half_solid(1, T + 0.35).fuse(half_solid(-1, T + 0.35))   # what a loose part may fill
NX = -10.0 + P["head_dx"]                      # pan axis x
FACE_IN = BD - T                               # inner face |x|
USB_Y = 10.6 + BOARD["mcu"][1] / 2.0            # ESP32 centre line (shelf_high)


def xfeat(s, y0, y1, z0, z1, x_end):
    """Rib / pillar that grows from the face of half s to |x| = x_end (so it prints as a plain vertical wall)."""
    return box(s * x_end, s * (BD + 1), y0, y1, z0, z1).common(CAV[s])


S1Z, S2Z, ST = P["s1_z"], P["s2_z"], P["shelf_t"]
BOSSES = [(52.0, 76.0), (50.0, -20.5)]         # screw points (|y|, z): 2 left + 2 right
TPX, TPZ, TW, TD = P["tail_px"], P["tail_pz"], P["tail_w"], P["tail_d"]
FOOT_T = 1.6                                    # TPU boot wall
FOOT_R = TD / 2 + FOOT_T
LEGX0, LEGX1 = -BD, -BD + TD                    # the stowed leg: flush with the back
# --- tail kinematics.  phi = angle of the line pivot -> foot centre, from +z towards -x (body frame); joint q = phi - PHI0.
PARK_PITCH = -P["tail_park_deg"]                # body pitch parked on the tail (deg, - = leaning back)
_pr = math.radians(PARK_PITCH)
_h = RW - TPX * math.sin(_pr) + TPZ * math.cos(_pr)                      # servo axis above the floor, parked
TAIL_L = (_h - FOOT_R) / math.cos(math.radians(P["tail_over_deg"]))       # pivot -> foot centre
_off = TPX - (LEGX0 + LEGX1) / 2.0                                       # the stowed leg lies this far behind the pivot
PHI0 = math.atan2(_off, math.sqrt(TAIL_L ** 2 - _off ** 2))
TL = math.sqrt(TAIL_L ** 2 - _off ** 2) + TD / 2                         # pivot height -> top of the leg, stowed
ZTOP = TPZ + TL
Q_DOWN = 180.0 + PARK_PITCH + P["tail_over_deg"] - math.degrees(PHI0)    # joint angle, leg down (parked)
Q_MAX = Q_DOWN + P["tail_stop_deg"]                                      # joint angle on the hard stop
FOOT_C = ((LEGX0 + LEGX1) / 2, ZTOP - TD / 2)                            # foot centre (x, z), stowed


def leg_pt(u, w, q_deg):
    """Body (x, z) of the leg point that is at (TPX + u, TPZ + w) when stowed, with the joint at q_deg."""
    c, s_ = math.cos(math.radians(q_deg)), math.sin(math.radians(q_deg))
    return TPX + u * c - w * s_, TPZ + u * s_ + w * c


def leg_front_x(z, q_deg):
    """x of the leg bar's leading face (its back face when stowed) at height z, joint at q_deg (bar past 90 deg)."""
    c, s_ = math.cos(math.radians(q_deg)), math.sin(math.radians(q_deg))
    u = LEGX0 - TPX
    w = (z - TPZ - u * s_) / c
    return TPX + u * c - w * s_


FLOOR = ZB + T
STOP_Z = FLOOR + 5.0                             # top of the collar round the end of the floor slot
X_STOP = leg_front_x(STOP_Z, Q_MAX)              # the floor slot ends here: the leg bears on the collar's top edge at Q_MAX
# --- tail servo (MG90S): spline towards -y, case towards +y, long side up.  y of the tab underside:
TSV_TAB_Y = TW / 2 + 11.0                       # leg face, 0.3 mm, output boss (10.7 above the tab underside)
TSV_HOLE_Z = (TPZ - 8.4, TPZ + 19.4)            # the two tab holes (27.8 apart, shaft 5.9 from the case end)
TM_ARMS = ((TPZ - 12.5, TPZ - 6.2), (TPZ + 17.2, TPZ + 23.5))   # tail_mount arms / shell bosses (z ranges), clear of the case ends
TM_Y0, TM_Y1, TM_Y2 = TSV_TAB_Y, TSV_TAB_Y + 6.0, TSV_TAB_Y + 12.3   # mount plate y0..y1, its ears and the bosses to y2
TM_X0, TM_X1 = TPX + 6.6, TPX + 10.6            # spine and ears (x); the shell bosses end at TM_X0
ZREC = TPZ + 20.0                               # the back recess (closed behind the leg) starts here; open slot below


def shell_half(s):
    sh = OUT[s].cut(CAV[s])
    feats = []
    for sy in (1, -1):
        # motor seat: keeper fin on the inside, two x-stop ribs and a ledge under the gearbox end
        feats.append(xfeat(s, sy * FIN_IN, sy * FIN_OUT, -14.0, 27.0, 0.0))
        for z0, z1 in ((-9.0, -7.4), (31.0, 32.6)):
            feats.append(xfeat(s, sy * FIN_OUT, sy * GBF, z0, z1, P["tt_w"] / 2 + 0.15))
        feats.append(xfeat(s, sy * FIN_OUT, sy * GBF, -P["tt_below"] - 1.95, -P["tt_below"] - 0.2, 3.2))
        # shelf rails: S1 on the fins (above the battery), S2 on the side walls (above the motor cans)
        for z0, z1 in ((S1Z - 1.9, S1Z - 0.1), (S1Z + ST + 0.1, S1Z + ST + 1.7)):
            feats.append(xfeat(s, sy * (FIN_IN - 3.0), sy * FIN_IN, z0, z1, 0.0))
        for z0, z1 in ((S2Z - 1.9, S2Z - 0.1), (S2Z + ST + 0.1, S2Z + ST + 1.7)):
            feats.append(xfeat(s, sy * (GBF - 4.0), sy * GBF, z0, z1, 2.4 if s > 0 else 0.0))
        # (the pan servo screws into two ribs under the roof, added below)
        pass
        # screw bosses
        for by, bz in BOSSES:
            feats.append(cyl_x(4.6, 0.0, s * (BD + 1), sy * by, bz).common(CAV[s]))
    # pan servo: its tabs lie on the roof, one M2 self-tapping screw into a rib under the roof in each half
    PSX = NX - 5.5 + s * 13.9
    feats.append(xfeat(s, -3.2, 3.2, ZT - T - 7.0, ZT - T, abs(PSX) - 2.2))
    if s < 0:
        # tail servo: two bosses for the tail_mount's ears (M2 self-tapping screws from the front, along x), the
        # channel the stowed leg lies in, and the collar round the end of the floor slot = the leg's hard stop
        feats += [xfeat(s, TM_Y1 + 0.3, TM_Y2, z0, z1, -TM_X0) for z0, z1 in TM_ARMS]
        feats.append(box(-BD + 0.5, -BD + TD + 2.6, -TW / 2 - 2.6, TW / 2 + 2.6, ZREC, ZTOP + FOOT_T + 2.8).common(OUT[s]))
        feats.append(box(-BD + 0.5, -BD + TD + 4.3, -TW / 2 - 4.2, TW / 2 + 4.2, ZTOP - TD / 2 - 12.5, ZTOP + FOOT_T + 2.8).common(OUT[s]))
        feats.append(xfeat(s, -TW / 2 - 3.6, TW / 2 + 3.6, FLOOR - 0.2, STOP_Z, -(X_STOP + 3.0)))
        # alignment tongue: steps 2 mm across the seam inside the front half (top and bottom corners only: the motors
        # and the battery lie against the walls in between)
        tg = ring(T + 0.15, T + 1.35, -3.0, 2.0)
        keep = fuse([box(-4, 3, -BW, BW, 58.0, ZT)] + [box(-4, 3, sy * (GIN + 0.6), sy * BW, ZB, -14.5) for sy in (1, -1)])
        feats.append(tg.common(keep))
    sh = fuse([sh] + feats)

    cuts = []
    for sy in (1, -1):
        cuts.append(cyl_y(6.8, sy * (GBF - 0.6), sy * (BW + 1)))                                    # wheel hub / shaft
        cuts.append(cyl_y(P["tt_nub_d"] / 2 + 0.3, sy * (GBF - 0.6), sy * (BW + 1), z=P["tt_nub_z"]))  # locating nub
        cuts.append(cyl_y(1.7, sy * (GBF - 0.6), sy * (BW + 1), x=s * P["tt_hole_x"], z=P["tt_hole_z"]))  # optional M3 x 25
        tw, tt_, tl = P["tt_tab"]
        cuts.append(box(-tw / 2 - 0.6, tw / 2 + 0.6, sy * (GBF - P["tt_t"] / 2 - 2.2), sy * (GBF - P["tt_t"] / 2 + 2.2),
                        -P["tt_below"] - tl - 0.8, -P["tt_below"] + 0.2))                           # motor screw tab
        for by, bz in BOSSES:
            if s < 0:   # screw from the BACK: M3 x 20, head in a well (the front face stays clean)
                cuts += [cyl_x(1.7, -10.0, 0.1, sy * by, bz), cyl_x(3.2, -BD - 2, -10.0, sy * by, bz)]
            else:       # captive M3 nut in the front half, slid in from the inside
                cuts += [cyl_x(1.7, -0.1, 13.0, sy * by, bz),
                         box(6.2, 8.8, sy * (by - 9.0), sy * (by + 3.3), bz - 2.85, bz + 2.85)]
    cuts.append(cyl_z(0.85, ZT - T - 7.5, ZT + 1, PSX, 0.0))                                                 # pan servo screw
    cuts.append(box(NX - 17.2, NX + 6.2, -6.4, 6.4, ZT - T - 8, ZT + 1))                                     # pan servo drops in from above
    if s > 0:
        cuts.append(fuse([box(30, BD + 1, -23, 23, 69, 79)] + [cyl_x(5.0, 30, BD + 1, sy * 23.0, 74.0) for sy in (1, -1)]))  # visor
        cuts.append(ring(T - 0.02, T + 1.55, -0.1, 2.3))                                            # room for the tongue
        cuts.append(ring(-1.0, 0.5, -0.1, 0.6))                                                     # shadow gap on the seam
    else:
        cuts.append(box(-BD - 1, -BD + TD + 0.6, -TW / 2 - 0.6, TW / 2 + 0.6, ZREC - 0.5, ZTOP + FOOT_T + 0.8))   # recess: the stowed leg lies flush
        cuts.append(box(-BD - 1, -BD + TD + 2.3, -TW / 2 - 2.2, TW / 2 + 2.2, ZTOP - TD / 2 - 10.5, ZTOP + FOOT_T + 0.8))   # ... wider where the TPU boot sits
        cuts.append(box(-BD - 1, X_STOP, -TW / 2 - 0.6, TW / 2 + 0.6, ZB - 1.0, ZREC + 0.5))   # slot down the back and into the floor: the leg swings out and down; its front end is the stop
        cuts += [cyl_x(0.85, TM_X0 - 9.0, TM_X0 + 0.1, (TM_Y1 + TM_Y2) / 2 + 0.15, (z0 + z1) / 2) for z0, z1 in TM_ARMS]   # M2 pilots in the bosses
        cuts.append(box(-BD - 1, -BD + 3, -44.5, -31.5, 64.4, 83.6))                                # KCD1 rocker 19.2 x 13
        cuts.append(box(-BD + 1.6, -FACE_IN + 0.1, -46.5, -29.5, 62.9, 85.1))                       # 1.6 mm panel for its clips
        cuts.append(box(-BD - 1, -BD + 3, USB_Y - 12.5, USB_Y + 12.5, S2Z + ST - 0.6, S2Z + ST + 7.4))   # ESP32 USB, sized for the plug's moulded body (12 x 6.5), not just its tip
        cuts.append(cyl_x(4.1, -BD - 1, -BD + 3, 40.0, 78.0))                                       # 5.5 x 2.1 charge jack
    sh = cut(sh, cuts)
    try:
        return sh.removeSplitter()
    except Exception:
        return sh


FRONT = shell_half(1)
REAR = shell_half(-1)
add("shell_front", FRONT, C["shell"], rho=PETG, explode=(75, 0, 0), printed="face_down_front",
    note="front half; 4 screw wells (2 left, 2 right), visor window")
add("shell_rear", REAR, C["shell"], rho=PETG, explode=(-75, 0, 0), printed="face_down_rear",
    note="rear half; 4 screw wells, two bosses for the tail servo mount, leg slot with its stop, switch, USB and charge openings")

# visor: dark insert plugged in from the inside (flange), ready for a status LED or a distance sensor
vis = fuse([box(FACE_IN - 0.2, BD - 0.4, -22.85, 22.85, 69.15, 78.85)] + [cyl_x(4.85, FACE_IN - 0.2, BD - 0.4, sy * 22.85, 74.0) for sy in (1, -1)] +
           [box(FACE_IN - 2.0, FACE_IN, -25, 25, 67, 81)] + [cyl_x(7.0, FACE_IN - 2.0, FACE_IN, sy * 25.0, 74.0) for sy in (1, -1)])
add("visor", vis, C["graphite"], rho=PETG, explode=(40, 0, 0), printed="flange_down_x")

# =========================================================================== shelves, electronics
# Every board clips into its own cradle: four corner fences, a ledge under each corner, and two sprung hooks on the
# long sides.  No screws, no glue, and no reliance on mounting holes (the ESP32-S3 DevKitC has none; the others
# differ by supplier).  A tie slot on each side of a cradle takes a cable tie for a board that fits loosely.
# The ESP32 sits PINS UP (module down, `lift` clears it): jumper wires plug on from above.
BOARD_GAP = 0.3


def cradle(cx, cy, L, W, z, lift, hooks="side"):
    """Cradle for a PCB L (x) by W (y) centred on (cx, cy); the PCB underside rests at z + lift.
    hooks="side": a sprung hook on each long side.  hooks="end" (boards with pin rows along both long sides): fixed
    lips over the two -x corners and one sprung hook at the +x end - tuck the -x end under the lips, press down."""
    hx, hy = L / 2.0 + BOARD_GAP, W / 2.0 + BOARD_GAP
    top = z + lift + 1.6
    out = []
    for sx in (-1, 1):
        for sy in (-1, 1):
            x0, y0 = cx + sx * hx, cy + sy * hy
            out.append(box(x0, x0 + sx * 1.6, y0 - sy * 5.0, y0 + sy * 1.6, z, top + 0.8))       # fence along y
            out.append(box(x0 - sx * 5.0, x0 + sx * 1.6, y0, y0 + sy * 1.6, z, top + 0.8))       # fence along x
            out.append(box(x0 - sx * 2.6, x0, y0 - sy * 2.6, y0, z, z + lift))                   # ledge under the corner
    if hooks == "end":
        x0 = cx + hx
        out.append(box(x0, x0 + 1.3, cy - 3.0, cy + 3.0, z, top + 1.6))
        out.append(box(x0 - 0.6, x0, cy - 3.0, cy + 3.0, top + 0.25, top + 1.6))
        for sy in (-1, 1):
            y0 = cy + sy * hy
            out.append(box(cx - hx - 1.6, cx - hx + 0.6, y0 - sy * 3.0, y0 + sy * 1.6, top + 0.25, top + 1.6))
        return out
    for sy in (-1, 1):                                                                           # sprung hooks, mid long side
        y0 = cy + sy * hy
        out.append(box(cx - 3.0, cx + 3.0, y0, y0 + sy * 1.3, z, top + 1.6))
        out.append(box(cx - 3.0, cx + 3.0, y0 - sy * 0.6, y0, top + 0.25, top + 1.6))
    return out


def tie_slots(cx, cy, L, W, z0, z1):
    return [box(cx - 2.0, cx + 2.0, cy + sy * (W / 2.0 + 2.4), cy + sy * (W / 2.0 + 4.0), z0, z1) for sy in (-1, 1)]


def pcb(cx, cy, L, W, z, t=1.6):
    return box(cx - L / 2.0, cx + L / 2.0, cy - W / 2.0, cy + W / 2.0, z, z + t)


z1t, z2t = S1Z + ST, S2Z + ST
IMU_L, IMU_W = BOARD["imu"][1], BOARD["imu"][0]              # long side across the body: the IMU sits on the axle line
BK_L, BK_W = BOARD["buck"][1], BOARD["buck"][0]
IMU_C, BK_C = (0.0, 0.0), (FACE_IN - 4.0 - BK_L / 2.0, 0.0)
s1 = box(-FACE_IN + 0.4, FACE_IN - 0.4, -FIN_IN + 0.2, FIN_IN - 0.2, S1Z, z1t)
s1 = cut(s1, [box(-FACE_IN, -30.0, -8, 8, S1Z - 1, z1t + 1), box(-FACE_IN, TPX + 11.0, -TW / 2 - 3.5, TSV_TAB_Y + 17.5, S1Z - 1, z1t + 1), cyl_z(5.0, S1Z - 1, z1t + 1, 0, 28.0), cyl_z(5.0, S1Z - 1, z1t + 1, 0, -28.0)] +
         tie_slots(IMU_C[0], IMU_C[1], IMU_L, IMU_W, S1Z - 1, z1t + 1) + tie_slots(BK_C[0], BK_C[1], BK_L, BK_W, S1Z - 1, z1t + 1))
s1 = s1.common(CAVC)
s1 = fuse([s1] + cradle(IMU_C[0], IMU_C[1], IMU_L, IMU_W, z1t, 2.5) + cradle(BK_C[0], BK_C[1], BK_L, BK_W, z1t, 2.5))
add("shelf_low", s1, C["shell2"], rho=PETG, explode=(0, 0, 0), printed="flat", group="inside",
    note="slides into the rails above the battery: IMU on the axle line, 5 V buck; boards clip into cradles")
add("imu_gy521", pcb(IMU_C[0], IMU_C[1], IMU_L, IMU_W, z1t + 2.5), C["pcb_blue"], mass=2.6, group="inside", note="MPU-6050 (GY-521), %g x %g mm" % BOARD["imu"])
add("buck_5v", fuse([pcb(BK_C[0], BK_C[1], BK_L, BK_W, z1t + 2.5), box(BK_C[0] - 6, BK_C[0] + 6, -6, 6, z1t + 4.1, z1t + 11.5)] +
                    ([cyl_z(4.0, z1t + 4.1, z1t + 15.1, BK_C[0], sy * 15.0) for sy in (-1, 1)] if BOARD["buck"][0] > 40 else [])),
    C["pcb_blue"], mass=12.5, group="inside", note="%s buck -> 5 V for the ESP32 and the three MG90S, %g x %g mm" % ((BOARD_PICK["buck"],) + BOARD["buck"]))

MCU_L, MCU_W = BOARD["mcu"]
DRV_L, DRV_W = BOARD["driver"]
MCU_LIFT = 5.0                                                 # room under the PCB for the module can and the USB socket
MCU_C = (-FACE_IN + 1.4 + MCU_L / 2.0, 10.6 + MCU_W / 2.0)        # USB end against the rear wall
DRV_C = (FACE_IN - 6.0 - DRV_L / 2.0, -GBF + 8.0 + DRV_W / 2.0)   # front right corner, next to the right motor's leads
s2 = box(-FACE_IN + 0.4, FACE_IN - 0.4, -GBF + 0.4, GBF - 0.4, S2Z, z2t)
s2 = cut(s2, [box(-3.4, 2.6, sy * (GBF - 1.7), sy * GBF, S2Z - 1, z2t + 1) for sy in (1, -1)] +                 # tongue
         [box(-6, 6, sy * 44.0, sy * 55.0, S2Z - 1, z2t + 1) for sy in (1, -1)] +                               # motor leads
         [box(-FACE_IN, -30.5, -10, 8.8, S2Z - 1, z2t + 1), box(26.0, FACE_IN, -8, 8, S2Z - 1, z2t + 1)] +      # leg channel, risers to the neck / visor
         tie_slots(MCU_C[0] - 12.0, MCU_C[1], MCU_L, MCU_W, S2Z - 1, z2t + 1) + tie_slots(DRV_C[0], DRV_C[1], DRV_L, DRV_W, S2Z - 1, z2t + 1))
s2 = s2.common(CAVC)
mcu_cr = [c_.cut(box(-FACE_IN - 1, -FACE_IN + 3.2, MCU_C[1] - MCU_W / 2.0 + 3.2, MCU_C[1] + MCU_W / 2.0 - 3.2, z2t, z2t + 20))
          for c_ in cradle(MCU_C[0], MCU_C[1], MCU_L, MCU_W, z2t, MCU_LIFT, hooks="end")]                                   # open towards the USB slot
s2 = fuse([s2] + mcu_cr + cradle(DRV_C[0], DRV_C[1], DRV_L, DRV_W, z2t, 2.5)).common(CAVC.fuse(box(-FACE_IN, FACE_IN, -GBF, GBF, z2t, z2t + 12)).common(CAVC))
zm = z2t + MCU_LIFT
add("shelf_high", s2, C["shell2"], rho=PETG, explode=(0, 0, 0), printed="flat", group="inside",
    note="slides into the rails above the motors: ESP32 (pins up) and motor driver; boards clip into cradles")
add("esp32_devkit", fuse([pcb(MCU_C[0], MCU_C[1], MCU_L, MCU_W, zm),
                          box(MCU_C[0] + MCU_L / 2.0 - 26.0, MCU_C[0] + MCU_L / 2.0 - 1.0, MCU_C[1] - 9.0, MCU_C[1] + 9.0, zm - 3.2, zm),      # module can
                          box(MCU_C[0] - MCU_L / 2.0 - 0.6, MCU_C[0] - MCU_L / 2.0 + 6.8, MCU_C[1] - 9.3, MCU_C[1] + 9.3, zm - 3.3, zm)] +   # USB socket(s)
                         [box(MCU_C[0] - MCU_L / 2.0 + 3.5, MCU_C[0] + MCU_L / 2.0 - 3.5, MCU_C[1] + sy * (MCU_W / 2.0 - 1.3) - 1.25,
                              MCU_C[1] + sy * (MCU_W / 2.0 - 1.3) + 1.25, zm + 1.6, zm + 10.1) for sy in (-1, 1)]),                             # header pins, up
    C["pcb"], mass=10.3, group="inside", note="%s, %g x %g mm, pins up, USB to the rear" % ((BOARD_PICK["mcu"],) + BOARD["mcu"]))
add("drv8833", fuse([pcb(DRV_C[0], DRV_C[1], DRV_L, DRV_W, z2t + 2.5), box(DRV_C[0] - 3.2, DRV_C[0] + 3.2, DRV_C[1] - 2.5, DRV_C[1] + 2.5, z2t + 4.1, z2t + 5.3),
                     cyl_z(4.0, z2t + 4.1, z2t + 11.5, DRV_C[0] - DRV_L / 2.0 + 4.0, DRV_C[1])]), C["pcb_green"], mass=5.7, group="inside",
    note="%s motor driver + 100 uF, %g x %g mm" % ((BOARD_PICK["driver"],) + BOARD["driver"]))
add("power_switch", fuse([box(-BD - 1.5, -BD + 2.0, -45.5, -30.5, 63.4, 84.6), box(-BD + 2.0, -22.0, -44.3, -31.7, 64.6, 83.4)]).cut(REAR),
    C["ember"], mass=4.0, group="inside", note="KCD1 rocker, snaps into the rear panel")

# battery cradle: floor + two sprung fences with lips; long webs reach both ends of the bay.  bat_x trims the CoM.
BL, BWD, BH, BM, BLABEL = BATTERIES[BATTERY]
if BL > 2 * FIN_IN + 1e-6:
    raise SystemExit("battery holder %.1f mm does not fit between the motor fins (%.1f mm)" % (BL, 2 * FIN_IN))
FLAT_X = FACE_IN - P["edge_c"] - (P["edge_r"] - T) * math.cos(math.radians(45.0))   # the floor is flat to here
TRIM_MAX = max(0.0, FLAT_X - BWD / 2.0)


BMS_L, BMS_W = BOARD["bms"]                                    # long side across the body, flat on the cradle floor


def battery_parts(xb):
    hx = BWD / 2.0 + 0.2
    top = FLOOR + 1.2 + BH
    fl = box(xb - hx - 2.0, xb + hx + 2.0, -30, 30, FLOOR, FLOOR + 1.2)
    fences = [box(xb + sx * hx, xb + sx * (hx + 2.0), -30, 30, FLOOR, top + 1.5) for sx in (-1, 1)]
    lips = [box(xb + sx * (hx - 1.0), xb + sx * hx, -30, 30, top + 0.3, top + 1.5) for sx in (-1, 1)]
    # protection board (BMS): a pocket in front of the pack, between the front fence and a low wall
    bx0 = xb + hx + 2.0
    bx1 = bx0 + BMS_W + 0.6
    bms_ok = bx1 + 1.6 <= FLAT_X + 4.0
    wx = {-1: xb - (hx + 2.0), 1: (bx1 + 1.6) if bms_ok else xb + hx + 2.0}        # the front webs start beyond the BMS pocket
    webs = [box(wx[sx], sx * (FACE_IN - 0.3), y - 1.2, y + 1.2, FLOOR, -8.0).common(CAV[sx]) for sx in (-1, 1) for y in (-18.0, 18.0)]
    pocket = [box(bx0, bx1 + 1.6, -BMS_L / 2.0 - 2.0, BMS_L / 2.0 + 2.0, FLOOR, FLOOR + 1.2),
              box(bx1, bx1 + 1.6, -BMS_L / 2.0 - 2.0, BMS_L / 2.0 + 2.0, FLOOR, FLOOR + 5.0)] + \
             [box(bx0, bx1 + 1.6, sy * (BMS_L / 2.0 + 0.4), sy * (BMS_L / 2.0 + 2.0), FLOOR, FLOOR + 5.0) for sy in (-1, 1)] if bms_ok else []
    cr = fuse([fl] + fences + lips + [w for w in webs if w.Volume > 1.0] + pocket).common(CAVC)
    bat = box(xb - BWD / 2.0, xb + BWD / 2.0, -BL / 2.0, BL / 2.0, FLOOR + 1.2, top)
    bms = box(bx0 + 0.3, bx0 + 0.3 + BMS_W, -BMS_L / 2.0, BMS_L / 2.0, FLOOR + 1.2, FLOOR + 4.7) if bms_ok else None
    return cr, bat, bms


# =========================================================================== wheel (left; mirrored for the right)
def wheel():
    yi, yo = Y_WIN, Y_WOUT
    rr = RW - P["tyre_t"]                                        # rim seat radius
    disc = cyl_y(rr, yo - 2.0, yo)
    rim = cyl_y(rr, yi, yo).cut(cyl_y(rr - 3.0, yi - 1, yo - 2.0))
    fl_out = cyl_y(rr + 1.6, yo - 1.5, yo)
    fl_in = cyl_y(rr + 1.6, yi, yi + 1.5).fuse(Part.makeCone(rr + 1.6, rr, 1.6, V(0, yi + 1.5, 0), V(0, 1, 0))).cut(cyl_y(rr - 3.0, yi - 1, yi + 4))
    y_tip = GBF + P["tt_collar"][1] + 0.4                        # hub reaches through the wall to just short of the collar
    hub = cyl_y(6.0, y_tip, yi + 2.5).fuse(cyl_y(8.5, yi, yo - 1.0))
    ribs = []
    for k in range(6):
        r_ = box(7.5, rr - 2.0, yi + 2.5, yo - 1.0, -1.0, 1.0)
        r_.rotate(V(0, 0, 0), V(0, 1, 0), 60.0 * k + 30.0)
        ribs.append(r_)
    w = fuse([disc, rim, fl_out, fl_in, hub] + ribs)
    y_sh = GBF + P["tt_shaft_len"] + 0.3                         # bore bottom (shaft tip + 0.3)
    w = cut(w, [dd_bore(P["bore_fit"], y_tip - 0.1, y_sh),
                Part.makeCone(P["tt_shaft_d"] / 2 + 0.5, P["tt_shaft_d"] / 2, 0.5, V(0, y_tip - 0.01, 0), V(0, 1, 0)),   # lead-in
                cyl_y(1.25, y_sh - 0.1, y_sh + 3.0),             # M2.3 self-tapping screw into the shaft end
                cyl_y(2.7, y_sh + 2.7, yo + 1),                  # screw head well (2.7 mm of plastic under the head)
                cyl_y(8.15, yo - 1.2, yo + 1),                   # cap seat
                cyl_y(38.2, yo - 0.6, yo + 1).cut(cyl_y(37.0, yo - 1, yo + 2))])   # accent groove
    tyre = cyl_y(RW, yi + P["tyre_in"], yo - P["tyre_out"]).cut(cyl_y(rr + 0.15, yi, yo))
    try:
        # 45 deg chamfers, not fillets: one of these edges is on the bed
        tyre = tyre.makeChamfer(P["tyre_c"], [e for e in tyre.Edges if abs(e.BoundBox.XLength - 2 * RW) < 0.01])
    except Exception:
        pass
    grooves = []
    for k in range(36):
        g = box(RW - 0.9, RW + 1, yi + 3.0, yo - 1.4, -0.9, 0.9)
        g.rotate(V(0, 0, 0), V(0, 1, 0), 10.0 * k)
        grooves.append(g)
    tyre = cut(tyre, grooves)
    cap = cyl_y(8.0, yo - 1.2, yo).fuse(cyl_y(2.62, y_sh + 5.0, yo - 1.2)).cut(box(-0.5, 0.5, y_sh + 4, yo - 1.2, -4, 4))
    return w, tyre, cap, y_tip, y_sh


WHEEL, TYRE, CAP, Y_TIP, Y_SH = wheel()
for sy, nm in ((1, "left"), (-1, "right")):
    f = (lambda s_: s_) if sy > 0 else mirror_y
    add(f"{nm}_wheel", f(WHEEL), C["shell"], rho=PETG, k=0.85, explode=(0, sy * 55, 0), group="drive", link=f"{nm}_wheel",
        printed="wheel" if sy > 0 else None, note="disc wheel, double-D bore for the TT shaft; print 2")
    add(f"{nm}_tyre", f(TYRE), C["tyre"], rho=TPU, k=1.0, explode=(0, sy * 85, 0), group="drive", link=f"{nm}_wheel",
        printed="tyre" if sy > 0 else None, note="TPU band, stretched into the rim channel; print 2")
    add(f"{nm}_cap", f(CAP), C["ember"], rho=PETG, k=1.0, explode=(0, sy * 105, 0), group="drive", link=f"{nm}_wheel",
        printed="cap" if sy > 0 else None, note="press-in cap over the shaft screw; print 2")

# =========================================================================== tail (parking leg on the back) + its servo
# MG90S, shaft along y (parallel to the wheel axle), spline towards the centre plane, case to the left of the leg with
# its long side up.  The tab screws of a servo lie along its shaft, here along y, where no screwdriver reaches inside
# the half shell.  So the servo is screwed to a small printed mount on the bench (2 x M2 self-tapping through the
# tabs into the mount's arms), and the mount is screwed to two bosses of the rear half from the front, along x.
sv, spl = mg90s()
for s_ in (sv, spl):
    s_.rotate(V(0, 0, 0), V(0, 0, 1), -90.0)                     # long side: local x -> -y ...
    s_.rotate(V(0, 0, 0), V(1, 0, 0), 90.0)                      # ... -> -z (case up); shaft: local z -> -y
    s_.translate(V(TPX, TSV_TAB_Y, TPZ))
add("tail_servo", sv, C["servo"], mass=12.6, explode=(-38, 0, 0), group="inside",
    note="MG90S, axis parallel to the wheel axle; 2 tab screws into the tail_mount, 5 V rail with the two neck servos")
add("tail_servo_spline", spl, "#B89B5E", mass=0.8, explode=(-38, 0, 0), group="inside")
tm = fuse([box(-FACE_IN + 0.3, TM_X1, TM_Y0, TM_Y1, z0, z1) for z0, z1 in TM_ARMS] +                     # arms behind the tabs
          [box(TM_X0, TM_X1, TM_Y0, TM_Y1, TM_ARMS[0][0], TM_ARMS[1][1])] +                              # spine in front of the case
          [box(TM_X0, TM_X1, TM_Y1, TM_Y2, z0, z1) for z0, z1 in TM_ARMS])                               # ears on the shell bosses
tm = cut(tm, [cyl_y(0.85, TM_Y0 - 1, TM_Y1 + 1, x=TPX, z=zc) for zc in TSV_HOLE_Z] +                      # tab screws (M2 self-tapping)
         [cyl_x(1.15, TM_X0 - 1, TM_X1 + 1, (TM_Y1 + TM_Y2) / 2 + 0.15, (z0 + z1) / 2) for z0, z1 in TM_ARMS])   # M2 clearance
add("tail_mount", tm, C["shell2"], rho=PETG, k=1.0, explode=(-38, 0, 0), group="inside", printed="side_y",
    note="C-shaped mount: the MG90S tabs screw to its arms (2 x M2 x 8), its ears screw to two bosses of the rear half (2 x M2 x 10, from the front)")

# the leg, drawn stowed: a bar up the back, a plate round the pivot that takes the servo's single-arm horn in a recess
# on its +y face (hub 7.8 dia x 4, arm 5 x 2 at the far end of the hub), centre screw from the -y face.
leg = fuse([cyl_y(7.5, -TW / 2, TW / 2, x=TPX, z=TPZ),                                                   # round the horn hub
            box(LEGX0, TPX + 5.0, -TW / 2, TW / 2, TPZ - 4.0, TPZ + 18.5),                               # plate: horn arm slot, crank to the bar
            box(LEGX0, LEGX1, -TW / 2, TW / 2, TPZ - 4.0, ZTOP - TD / 2),                                # the bar, up the back
            cyl_y(TD / 2, -TW / 2, TW / 2, x=(LEGX0 + LEGX1) / 2, z=ZTOP - TD / 2)])
leg = leg.cut(box(LEGX0 - 1, TPX + 12, -TW, TW, TPZ - 12, TPZ).cut(cyl_y(8.5, -TW, TW, x=TPX, z=TPZ)))    # below the pivot: nothing beyond r 8.5
leg = cut(leg, [cyl_y(4.1, -0.2, TW, x=TPX, z=TPZ), box(TPX - 2.7, TPX + 2.7, -0.2, TW, TPZ, TPZ + 16.6),  # horn hub + arm recess (4.2 deep)
                cyl_y(1.3, -TW, 0.0, x=TPX, z=TPZ), cyl_y(2.6, -TW, -TW / 2 + 1.6, x=TPX, z=TPZ)])        # horn screw, head well
foot = cyl_y(FOOT_R, -TW / 2 - FOOT_T, TW / 2 + FOOT_T, x=FOOT_C[0], z=FOOT_C[1]).fuse(
    box(LEGX0 - FOOT_T, LEGX1 + FOOT_T, -TW / 2 - FOOT_T, TW / 2 + FOOT_T, ZTOP - TD / 2 - 9.0, ZTOP - TD / 2)).cut(
    cyl_y(TD / 2 + 0.1, -TW / 2 - 0.1, TW / 2 + 0.1, x=FOOT_C[0], z=FOOT_C[1]).fuse(
        box(LEGX0 - 0.1, LEGX1 + 0.1, -TW / 2 - 0.1, TW / 2 + 0.1, TPZ, ZTOP - TD / 2)))
horn = cyl_y(3.9, 0.0, 4.0, x=TPX, z=TPZ).fuse(box(TPX - 2.5, TPX + 2.5, 0.0, 2.0, TPZ, TPZ + 16.0))


def foot_height(q_deg, pitch_deg):
    """Height of the foot's lowest point above the floor (mm), wheels on the floor."""
    ph, pr = PHI0 + math.radians(q_deg), math.radians(pitch_deg)
    fx, fz = TPX - TAIL_L * math.sin(ph), TPZ + TAIL_L * math.cos(ph)
    return RW - fx * math.sin(pr) + fz * math.cos(pr) - FOOT_R


def foot_ahead_of_axis(q_deg, pitch_deg):
    """World-horizontal distance (mm) from the servo axis to the foot's floor contact, + = towards the wheels:
    the lever arm of the floor force about the servo.  + pushes the leg towards its stop."""
    return -TAIL_L * math.sin(PHI0 + math.radians(q_deg) - math.radians(pitch_deg))


if TAIL == "down":
    for s_ in (leg, foot, horn):
        s_.rotate(V(TPX, 0, TPZ), V(0, 1, 0), -Q_DOWN)           # + = the leg swings back and down
add("tail_horn", horn, "#E9E7E2", mass=0.5, explode=(-70, 0, 0), group="inside", link="tail", note="single-arm horn from the MG90S bag, in the leg's recess; centre screw from the other side of the leg")
add("tail_leg", leg, C["ember"], rho=PETG, k=1.0, explode=(-110, 0, 0), printed="side_y", link="tail",
    note="parking leg: plate with a recess for the servo horn, 8 x 7 mm bar that lies flush in the back slot; print solid, on its side, recess up")
add("tail_foot", foot, C["tyre"], rho=TPU, k=1.0, explode=(-125, 0, 0), printed="side_y", link="tail", note="TPU slip-on foot")

# =========================================================================== head: read from the current Flamy 1 model
REF_MASS = json.load(open(REF_MP))["parts_g"] if os.path.exists(REF_MP) else {}
REF_NECK = ["pan_servo", "pan_servo_spline", "neck_mast", "tilt_servo",
            "tilt_servo_spline", "tilt_idler_screw", "pan_horn", "tilt_block", "tilt_horn", "case_mount", "neck_servo_leads"]
REF_LOCK = ["holder_cradle", "holder_cap", "phone_cover", "iphone13", "iphone13_screen", "iphone13_cam_bump", "face_eyes"]
REF_PHONE = ["iphone13", "iphone13_screen", "iphone13_cam_bump", "face_eyes"]
REF_COL = dict(neck_base001=C["stalk"], neck_retainer=C["stalk"], pan_servo=C["servo"], pan_servo_spline="#B89B5E", pan_turntable=C["stalk"],
               neck_mast=C["stalk"], tilt_servo=C["servo"], tilt_servo_spline="#B89B5E", tilt_idler_screw=C["metal"], pan_horn="#E9E7E2",
               tilt_block=C["stalk"], tilt_horn="#E9E7E2", case_mount=C["graphite"], neck_servo_leads=C["graphite"],
               holder_cradle=C["graphite"], holder_cap=C["graphite"], phone_cover="#1B1C1F", iphone13=C["phone"], iphone13_screen=C["screen"],
               iphone13_cam_bump="#0E0F12", face_eyes=C["eye"])
TILT_PARTS = {"tilt_block", "tilt_horn", "case_mount", "holder_cradle", "holder_cap", "phone_cover", "iphone13", "iphone13_screen",
              "iphone13_cam_bump", "face_eyes", "mag_back", "mag_face", "mag_ledge", "mag_ring"}
PAN_PARTS = {"neck_mast", "tilt_servo", "tilt_servo_spline", "tilt_idler_screw", "pan_horn", "neck_servo_leads"}
TILT_AXIS = (NX, 212.5)                       # tilt axis (x, z) after the shift
BAY_AXIS_Z = 222.5                                               # bayonet axis height
MAG_FACE_X = 7.0 + 4.0 + 3.5                                     # reference frame: puck back, back plate, magnet plate

ref = {}
if os.path.exists(REF_FCSTD):
    rd = App.openDocument(REF_FCSTD)
    for o in rd.Objects:
        if hasattr(o, "Shape") and not o.Shape.isNull():
            ref[o.Name] = o.Shape.copy()
    App.closeDocument(rd.Name)
else:
    print("WARNING: %s not found - the head is left out" % REF_FCSTD)


PAN_DROP = 5.0                                # the pan servo sits straight in the roof, 5 mm lower than in the reference
TURRET_Z0, TURRET_Z1, TURRET_R = ZT + 0.4, 117.5, 34.8
TURRET_CHAMFER = 1.2                          # top edge; the flat top ends at TURRET_R - TURRET_CHAMFER
MAST_SCREWS = [(-36.0 + P["head_dx"], sy * 5.0) for sy in (-1, 1)]   # the flat middle of the mast foot: build_flamy.py MAST_SCREW_Y puts its own pilot holes here too
# Printed parts that come from the Flamy 1 model (build_flamy.py, PETG there): how each one lies on the bed.  Their
# mass is the reference model's (wall + infill settings of that script).
REF_PRINT = dict(neck_mast=("flat", "stands on its foot"), tilt_block=("y_down", "on its +y side"),
                 case_mount=("face_down_front", "flat, front face down"),
                 holder_cradle=("face_down_rear", "on its back, 3 perimeters"),
                 holder_cap=("face_down_front", "flat, front face down, 100 % infill for the prongs"))


def ref_add(nm, dx=0.0, group="head"):
    if nm not in ref:
        return
    s_ = ref[nm]
    s_.translate(V(P["head_dx"] + dx, 0, -PAN_DROP if nm in ("pan_servo", "pan_servo_spline", "pan_horn") else 0.0))
    if nm == "neck_mast":                      # two pilot holes in its foot: screwed to the turret from below
        s_ = cut(s_, [cyl_z(1.25, TURRET_Z1 - 1, TURRET_Z1 + 9.0, x, y) for x, y in MAST_SCREWS])
    key = "neck_base" if nm == "neck_base001" else nm
    add(key, s_, REF_COL.get(nm, C["neck"]), mass=REF_MASS.get(key, 0.0), explode=(0, 0, 60), group=group,
        render_only=(nm == "face_eyes"), printed=REF_PRINT[nm][0] if nm in REF_PRINT else None,
        material="PETG" if nm in REF_PRINT else None,
        note=("from build_flamy.py, printed: %s" % REF_PRINT[nm][1] + ("; the two pilot holes in its foot take the turret screws" if nm == "neck_mast" else ""))
        if nm in REF_PRINT else "from build_flamy.py (unchanged)",
        link="neck_tilt" if nm in TILT_PARTS else ("neck_pan" if nm in PAN_PARTS else "base_link"))


for nm in REF_NECK:
    ref_add(nm)

# neck turret: one round drum that turns with the pan and hides the servo, its horn and the mast foot.  It is
# pressed onto the servo horn (cross recess + centre screw from above) and rides 0.4 mm above the roof; the mast
# screws to its top from below with 2 x M3.  Printed upside down: top plate on the bed, wall up, no supports.
if ref:
    tur = cyl_z(TURRET_R, TURRET_Z0, TURRET_Z1, NX, 0.0)
    try:
        # a 45 deg chamfer, not a fillet: this edge is on the bed when the turret prints top down
        tur = tur.makeChamfer(TURRET_CHAMFER, [e for e in tur.Edges if abs(e.BoundBox.ZMin - TURRET_Z1) < 1e-6 and abs(e.BoundBox.ZMax - TURRET_Z1) < 1e-6])
    except Exception:
        pass
    HORN_Z = ZT + 13.9 - 3.2                                    # horn seat: 3.2 mm of spline engagement
    tur = cut(tur, [cyl_z(TURRET_R - 1.8, TURRET_Z0 - 1, TURRET_Z1 - 3.0, NX, 0.0)])
    tur = fuse([tur, cyl_z(9.0, HORN_Z, TURRET_Z1 - 2.0, NX, 0.0)])                                # hub over the spline
    tur = cut(tur, [cyl_z(2.6, HORN_Z - 1, HORN_Z + 3.4, NX, 0.0), cyl_z(1.3, HORN_Z, TURRET_Z1 + 1, NX, 0.0),
                    cyl_z(2.6, TURRET_Z1 - 1.6, TURRET_Z1 + 1, NX, 0.0),                             # spline socket, horn screw + head
                    box(NX - 8.5, NX + 8.5, -2.0, 2.0, HORN_Z - 1, HORN_Z + 1.6), box(NX - 2.0, NX + 2.0, -8.5, 8.5, HORN_Z - 1, HORN_Z + 1.6),    # cross horn
                    # the MG90S single-arm horn as modelled (hub 7.8 dia x 4.2 tall, arm 5 wide): a pocket it drops into
                    # from below, 0.2 mm clear on top and 0.15 to 0.3 on the sides, so the arm drives the turret
                    cyl_z(4.1, HORN_Z - 1, HORN_Z + 4.4, NX, 0.0), box(NX - 0.5, NX + 16.4, -2.8, 2.8, HORN_Z - 1, HORN_Z + 4.4)] +
               [cyl_z(1.7, TURRET_Z1 - 4, TURRET_Z1 + 1, x, y) for x, y in MAST_SCREWS])
    add("neck_turret", tur, C["shell"], rho=PETG, k=1.0, explode=(0, 0, 45), group="head", printed="top_down", link="neck_pan",
        note="round drum on the pan servo horn: hides the servo and the mast foot, rides just above the roof; print top down")
# neck covers (both turn with the pan): a smooth stalk over the slotted mast, and a hood over the fork and the tilt
# servo.  The stalk slides onto the mast from below before the mast is screwed to the turntable; the hood pushes on
# from behind and two beads click in front of the servo body and the fork cheek.  No screws, no glue.
if ref:
    HD = P["head_dx"]
    SX0, SX1, SY, SZ0, SZ1 = -43.0 + HD, -21.6 + HD, 20.0, 117.8, 202.0
    # The sleeve stands on the turret's flat top, so its outline must stay inside that circle: a rounded
    # rectangle whose back corners are trimmed by a cylinder about the pan axis (the back follows the turret's rim,
    # 0.4 mm inside the chamfer).  The inside is the same outline 1.6 mm smaller; its corners are tight (1.5 mm)
    # because the mast's foot is a square-cornered block that a big inner radius would cut into.
    STALK_R = TURRET_R - TURRET_CHAMFER - 0.4
    def stalk_outline(inset, z0, z1):
        b_ = box(SX0 + inset, SX1 - inset, -(SY - inset), SY - inset, z0, z1)
        try:
            b_ = b_.makeFillet(3.1 - inset, [e for e in b_.Edges if abs(e.BoundBox.ZLength - (z1 - z0)) < 1e-6])
        except Exception:
            pass
        return b_.common(cyl_z(STALK_R - inset, z0 - 1, z1 + 1, NX, 0.0))
    stalk = stalk_outline(0.0, SZ0, SZ1).cut(stalk_outline(1.6, SZ0 - 1, SZ1 + 1))
    add("neck_stalk", stalk, C["shell"], rho=PETG, k=1.0, explode=(0, 0, 60), group="head", printed="flat", link="neck_pan",
        note="smooth sleeve over the mast; slides on from below before the mast is screwed to the turntable")
    HY, HX1, HZ0, HZ1 = 38.4, 1.5 + HD, SZ1, 223.6
    hood = box(SX0, HX1, -HY, HY, HZ0, HZ1)
    try:
        hood = hood.makeFillet(4.0, [e for e in hood.Edges if abs(e.BoundBox.XLength - (HX1 - SX0)) < 1e-6])
        hood = hood.makeChamfer(1.0, [e for e in hood.Edges if abs(e.BoundBox.XMin - SX0) < 1e-6 and abs(e.BoundBox.XMax - SX0) < 1e-6])
    except Exception:
        pass
    inner = fuse([box(SX0 + 1.7, HX1 + 1, -18.6, 18.6, HZ0 - 1, HZ1 + 1),                               # fork, tilt block: open front and top
                  box(-32.4 + HD, HX1 + 1, 18.0, HY - 1.6, 205.9, 219.1),                             # tilt servo body
                  box(SX0 + 1.7, -32.4 + HD + 0.1, 18.0, HY - 1.6, 205.9, 213.0),                     # its lead
                  box(SX0 + 1.7, HX1 + 1, -(HY - 1.6), -18.0, 205.9, 219.1)])                         # idler side (hollow)
    hood = hood.cut(inner)
    beads = [box(HX1 - 0.9, HX1, HY - 2.3, HY - 1.5, 208.0, 217.0),                                   # in front of the servo body
             box(HX1 - 2.2, HX1 - 0.9, -(HY - 1.5), -17.3, 209.0, 216.0)]                             # hooks the right fork cheek
    hood = fuse([hood] + beads)
    add("neck_hood", hood, C["shell"], rho=PETG, k=1.0, explode=(-45, 0, 60), group="head", printed="face_down_rear", link="neck_pan",
        note="hood over the fork and the tilt servo; pushes on from behind, two beads click in")
if HEAD == "lock":
    for nm in REF_LOCK:
        ref_add(nm)
else:
    # MagSafe puck on the same bayonet: back plate with the socket, magnet plate in front, a ledge under the phone
    XC = 7.0

    def about_axis(shape, deg):
        s_ = shape.copy(); s_.rotate(V(0, 0, 0), V(1, 0, 0), deg); return s_
    socket = fuse([cyl_x(12.2, XC - 0.2, XC + 2.7, 0, 0), cyl_x(18.2, XC + 1.0, XC + 2.5, 0, 0)] +
                  [about_axis(box(XC - 0.2, XC + 1.05, -4.6, 4.6, 0.0, 18.2), 45.0 + 90.0 * k) for k in range(4)])
    dimples = [Part.makeSphere(1.0, V(XC + 2.55, 9.5 * math.sin(math.radians(a)), 9.5 * math.cos(math.radians(a)))) for a in (0, 90, 180, 270)]
    SCR = [(31.0 * math.cos(math.radians(a)), 31.0 * math.sin(math.radians(a))) for a in (45, 135, 225, 315)]
    back = cyl_x(34.0, XC, XC + 4.0, 0, 0)
    back = cut(back, [socket] + dimples + [cyl_x(1.2, XC - 1, XC + 5, y, z) for y, z in SCR] + [cyl_x(2.1, XC - 1, XC + 1.6, y, z) for y, z in SCR] +
               [fuse([box(XC - 1, XC + 5, sy * 9.0 - 1.2, sy * 9.0 + 1.2, -33.5, -30.0)]) for sy in (1, -1)])
    face = cyl_x(34.0, XC + 4.0, XC + 7.5, 0, 0).fuse(box(XC + 4.0, XC + 7.5, -43.0, -30.0, -6.0, 6.0))
    face = cut(face, [box(XC + 3, XC + 8, -20, 20, -40, -29.5),                                               # flat for the ledge
                      cyl_x(27.4, XC + 3.9, XC + 6.7, 0, 0).cut(cyl_x(22.6, XC + 3, XC + 7, 0, 0)),            # ring pocket (54 x 46 x 2.5)
                      box(XC + 3.9, XC + 6.7, -41.5, -29.0, -3.3, 3.3)] +                                     # clocking magnet
               [cyl_x(0.8, XC + 3.9, XC + 6.9, y, z) for y, z in SCR])
    PH_T, PH_W = 7.65, 71.5
    zb_ = -PH_W / 2.0 - 0.4
    ledge = fuse([box(XC + 4.0, XC + 7.5, -14, 14, zb_ - 2.5, -29.7), box(XC + 7.5, XC + 7.5 + PH_T + 2.0, -14, 14, zb_ - 2.5, zb_),
                  box(XC + 7.5 + PH_T + 0.6, XC + 7.5 + PH_T + 2.0, -14, 14, zb_, zb_ + 1.8)])
    ledge = cut(ledge, [cyl_x(0.8, XC + 3.9, XC + 7.0, sy * 9.0, -31.8) for sy in (1, -1)])
    mring = cyl_x(27.0, XC + 4.1, XC + 6.6, 0, 0).cut(cyl_x(23.0, XC + 3, XC + 7, 0, 0)).fuse(box(XC + 4.1, XC + 6.6, -41.0, -29.5, -3.0, 3.0))
    for nm, s_, col, kw in (("mag_back", back, C["graphite"], dict(rho=PETG, k=1.0, printed="mag_back", note="bayonet socket plate (same socket as the holder)")),
                            ("mag_face", face, C["shell"], dict(rho=PETG, k=1.0, printed="x_up", note="magnet plate: ring pocket closed by the back plate, 0.8 mm skin")),
                            ("mag_ledge", ledge, C["graphite"], dict(rho=PETG, k=1.0, printed="side_y", note="ledge under the phone: carries its weight, 2 x M2 in slots")),
                            ("mag_ring", mring, C["magnet"], dict(mass=11.0, note="MagSafe-pattern magnet ring 54 x 46 x 2.5 with clocking magnet"))):
        s_.translate(V(P["head_dx"], 0, BAY_AXIS_Z))
        add(nm, s_, col, explode=(0, 0, 60), group="head", link="neck_tilt", **kw)
    for nm in REF_PHONE:
        ref_add(nm, dx=MAG_FACE_X - 12.83)

# =========================================================================== mass, battery trim, checks
G = 9.81


def props(parts):
    m = sum(p["mass"] for p in parts)
    c = [0.0, 0.0, 0.0]
    for p in parts:
        if p["mass"] <= 0:
            continue
        sols = p["shape"].Solids
        vt = sum(s_.Volume for s_ in sols)
        for i, a in enumerate("xyz"):
            c[i] += p["mass"] * sum(s_.Volume * getattr(s_.CenterOfMass, a) for s_ in sols) / vt
    return m, [v / m for v in c]


add("wiring_fasteners", box(-3, 3, -3, 3, 30, 36), C["graphite"], mass=38.0, group="inside", render_only=False, note="wiring harness + screws (lumped)")
body_parts = [p for p in PARTS if "wheel" not in p["link"]]
m0, c0 = props(body_parts)
CRADLE_TOP = FLOOR + 1.2 + BH + 1.5
XB_MIN = max(-TRIM_MAX, leg_front_x(CRADLE_TOP, Q_MAX) + 1.5 + BWD / 2.0 + 2.2)   # the leg, down, stands behind the cradle
xb = max(XB_MIN, min(TRIM_MAX, -(m0 * c0[0] + BM * 0.0) / BM))   # battery fore-aft position that puts the CoM over the axle
if XB_MIN > TRIM_MAX + 1e-6:
    raise SystemExit("FLAMY_BATTERY=%s does not fit: the holder is %.1f mm wide and the floor between the tail's sweep and the front "
                     "curve is %.1f mm" % (BATTERY, BWD, FLAT_X - XB_MIN + BWD / 2.0))
cradle, bat, bms = battery_parts(xb)
if bms is not None:
    add("bms_2s", bms, C["pcb_green"], mass=6.0, group="inside", note="%s protection board in a pocket in front of the pack, %g x %g mm" % ((BOARD_PICK["bms"],) + BOARD["bms"]))
add("battery_cradle", cradle, C["shell2"], rho=PETG, explode=(0, 0, 0), printed="flat", group="inside",
    note="drop-in cradle for the %s holder (FLAMY_BATTERY); the pocket position trims the CoM" % BATTERY)
add("battery", bat, C["battery"], mass=BM, group="inside", note=BLABEL)
body_parts = [p for p in PARTS if "wheel" not in p["link"]]
mb, cb = props(body_parts)
mt, ct = props(PARTS)
l_pend = math.hypot(cb[0], cb[2]) / 1000.0
TAU = 2 * 0.8 * 0.0980665                                           # two TT motors at 6 V stall, N m
lean_max = math.degrees(math.asin(min(1.0, TAU / (mb / 1000.0 * G * l_pend))))

# tail: what the servo has to do.  It cannot lift the body: lift_torque_flat_nm against servo_stall_nm_5v.  Parked,
# the weight on the foot is the body's moment about the wheel contact over the foot's distance from it, and the
# servo holds that force times its lever arm about the servo axis.
SERVO_STALL_5V, SERVO_STALL_6V = 0.18, 0.216                         # MG90S, N m


def park_load(q_deg, pitch_deg):
    pr = math.radians(pitch_deg)
    com_x = ct[0] * math.cos(pr) + ct[2] * math.sin(pr)             # whole robot, world x from the wheel contact
    ph = PHI0 + math.radians(q_deg)
    foot_x = (TPX - TAIL_L * math.sin(ph)) * math.cos(pr) + (TPZ + TAIL_L * math.cos(ph)) * math.sin(pr)
    n_foot = mt / 1000.0 * G * com_x / foot_x                       # N on the foot
    arm = foot_ahead_of_axis(q_deg, pitch_deg)
    return n_foot, arm, n_foot * arm / 1000.0


def pitch_on_tail(q_deg):
    lo, hi = -60.0, 0.0
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        if foot_height(q_deg, mid) > 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


N_PARK, ARM_PARK, TQ_PARK = park_load(Q_DOWN, PARK_PITCH)
P_STOP = pitch_on_tail(Q_MAX)
N_STOP, ARM_STOP, TQ_STOP = park_load(Q_MAX, P_STOP)
leg_m = sum(p["mass"] for p in PARTS if p["link"] == "tail") / 1000.0
tail = dict(servo="MG90S", pivot_xz_mm=[TPX, TPZ], axis="y (parallel to the wheel axle), + = the leg swings back and down", leg_mm=round(TAIL_L, 2),
            phi0_rad=round(PHI0, 5), foot_r_mm=FOOT_R, q_down_deg=round(Q_DOWN, 2), q_stop_deg=round(Q_MAX, 2), park_pitch_deg=PARK_PITCH,
            foot_down_xz_mm=[round(v, 2) for v in leg_pt(FOOT_C[0] - TPX, FOOT_C[1] - TPZ, Q_DOWN)],
            foot_clearance_upright_mm=round(foot_height(Q_DOWN, 0.0), 1),
            stowed_top_mm=round(ZTOP + FOOT_T, 1), floor_slot_end_x_mm=round(X_STOP, 2),
            park=dict(force_on_foot_n=round(N_PARK, 2), lever_arm_mm=round(ARM_PARK, 2), holding_torque_nm=round(TQ_PARK, 4),
                      share_of_stall_5v=round(TQ_PARK / SERVO_STALL_5V, 3)),
            on_the_stop=dict(pitch_deg=round(P_STOP, 2), force_on_foot_n=round(N_STOP, 2), lever_arm_mm=round(ARM_STOP, 2),
                             torque_taken_by_the_stop_nm=round(TQ_STOP, 4), force_on_the_stop_n=round(TQ_STOP / ((TPZ - STOP_Z) / 1000.0), 2)),
            swing_torque_nm=round(leg_m * G * TAIL_L / 2000.0, 4),
            lift_torque_flat_nm=round(mb / 1000.0 * G * l_pend, 3), servo_stall_nm_5v=SERVO_STALL_5V, servo_stall_nm_6v=SERVO_STALL_6V,
            wheel_stall_torque_nm=round(TAU, 3),
            note="parking only: lifting the body from flat takes lift_torque_flat_nm about the axle, 5 x the servo's stall torque, so the tail "
                 "cannot stand the robot up. Stowed or fully down; the wheels lean the body onto it and stand it up again.")

# tilt servo load: moment of everything on the tilt link about the tilt axis, head level
tl_parts = [p for p in PARTS if p["name"] in TILT_PARTS and p["mass"] > 0]
tilt = None
if tl_parts:
    mtl, ctl = props(tl_parts)
    mom = mtl / 1000.0 * G * (ctl[0] - TILT_AXIS[0]) / 1000.0
    tilt = dict(moving_mass_g=round(mtl, 1), com_ahead_of_axis_mm=round(ctl[0] - TILT_AXIS[0], 1), torque_nm=round(mom, 4),
                share_of_mg90s_stall_4v8=round(mom / 0.1765, 2))

# interference: every pair of solids, common volume (press fits and the reference head's own pairs are skipped)
SKIP = [("wheel", "motor"), ("wheel", "tyre"), ("wheel", "cap"), ("tail_leg", "tail_foot"), ("tail_leg", "tail_servo_spline"), ("tail_horn", "tail_servo_spline"),
        ("mag_ring", "mag_face"), ("power_switch", "shell_rear")]
clashes = []
solid = [p for p in PARTS if not p["render_only"]]
for i in range(len(solid)):
    for j in range(i + 1, len(solid)):
        a, b = solid[i], solid[j]
        if a["group"] == "head" and b["group"] == "head" and not (a["name"].startswith("mag") or b["name"].startswith("mag")):
            continue
        if any((u in a["name"] and v in b["name"]) or (u in b["name"] and v in a["name"]) for u, v in SKIP):
            continue
        if not a["shape"].BoundBox.intersect(b["shape"].BoundBox):
            continue
        try:
            vol = a["shape"].common(b["shape"]).Volume
        except Exception:
            vol = -1.0
        if vol > 0.5 or vol < 0:
            clashes.append((a["name"], b["name"], round(vol, 1)))

# =========================================================================== exports
tag = HEAD + ("_taildown" if TAIL == "down" else "")
bdir = os.path.join(CAD, "build", "body_" + tag)
os.makedirs(bdir, exist_ok=True)


def mesh(shape, lin=0.12, ang=0.35):
    return MeshPart.meshFromShape(Shape=shape, LinearDeflection=lin, AngularDeflection=ang, Relative=False)


man = []
for i, p in enumerate(PARTS):
    fn = "%03d_%s.stl" % (i, p["name"])
    mesh(p["shape"]).write(os.path.join(bdir, fn))
    com, inert = [0.0, 0.0, 0.0], [[0.0] * 3 for _ in range(3)]
    sols = p["shape"].Solids
    if p["mass"] > 0 and sols:                     # uniform density over the part's solids; inertia about its own CoM, g mm^2
        vt = sum(q.Volume for q in sols)
        com = [sum(q.Volume * getattr(q.CenterOfMass, a_) for q in sols) / vt for a_ in "xyz"]
        rho_ = p["mass"] / vt
        for q in sols:
            mi, c_ = q.MatrixOfInertia, q.CenterOfMass
            dq = [c_.x - com[0], c_.y - com[1], c_.z - com[2]]
            mq = rho_ * q.Volume
            rows = [[mi.A11, mi.A12, mi.A13], [mi.A21, mi.A22, mi.A23], [mi.A31, mi.A32, mi.A33]]
            for r_ in range(3):
                for c2 in range(3):
                    inert[r_][c2] += rho_ * rows[r_][c2] + mq * ((sum(v * v for v in dq) if r_ == c2 else 0.0) - dq[r_] * dq[c2])
    man.append(dict(file=fn, name=p["name"], link=p["link"], sub="", color=p["color"], explode=list(p["explode"]),
                    mass_g=round(p["mass"], 2), render_only=p["render_only"], com_mm=[round(v, 3) for v in com],
                    inertia_g_mm2=[[round(v, 2) for v in r_] for r_ in inert]))
json.dump(man, open(bdir + ".json", "w"), indent=1)

report = dict(
    head=HEAD, battery=BATTERY, bore_fit_mm=FIT,
    envelope_mm=dict(body=[2 * BD, 2 * BW, ZT - ZB], overall_width=round(2 * Y_WOUT, 1), wheel_d=P["wheel_d"], ground_clearance=round(RW + ZB, 1)),
    wheel=dict(bore_round_mm=round(P["tt_shaft_d"] + 2 * FIT, 2), bore_flats_mm=round(P["tt_shaft_flat"] + 2 * FIT, 2),
               shaft_engagement_mm=round(GBF + P["tt_shaft_len"] - Y_TIP, 1), screw="M2.3 x 8 self-tapping into the shaft end",
               hub_to_collar_gap_mm=round(Y_TIP - GBF - P["tt_collar"][1], 2)),
    mass_g=dict(total=round(mt, 1), body=round(mb, 1), printed=round(sum(p["mass"] for p in PARTS if p["material"] != "bought"), 1)),
    com_body_mm=[round(v, 1) for v in cb], com_total_mm=[round(v, 1) for v in ct], pendulum_length_mm=round(l_pend * 1000, 1),
    battery_x_mm=round(xb, 1), battery_trim_range_mm=round(TRIM_MAX, 1), max_static_lean_deg=round(lean_max, 1),
    tail=tail, tilt_servo=tilt, clashes=clashes,
    boards=dict(pick=BOARD_PICK, size_mm={k_: list(v_) for k_, v_ in BOARD.items()}, mcu_centre_mm=[round(MCU_C[0], 1), round(MCU_C[1], 1)],
                note="clip-in cradles sized from these; FLAMY_MCU / FLAMY_DRIVER / FLAMY_BUCK or FLAMY_BOARD_<NAME>=length,width"),
    frames=dict(pan_axis_xy_mm=[NX, 0.0], tilt_axis_xz_mm=list(TILT_AXIS), tail_pivot_mm=[TPX, 0.0, TPZ], tail_foot_mm=[round(FOOT_C[0], 2), 0.0, round(FOOT_C[1], 2)], tail_foot_r_mm=FOOT_R,
                tail_max_deg=round(Q_MAX, 2), tail_down_deg=round(Q_DOWN, 2), tail_park_pitch_deg=PARK_PITCH, tail_w_mm=TW, track_mm=round(Y_WIN + Y_WOUT, 2), wheel_r_mm=RW, wheel_w_mm=P["wheel_w"],
                tread_w_mm=round(P["wheel_w"] - P["tyre_in"] - P["tyre_out"] - 2 * P["tyre_c"], 2),   # flat of the tyre: the line that rolls on the floor
                tread_centre_dy_mm=round((P["tyre_in"] - P["tyre_out"]) / 2, 2),                       # its centre, outboard of the wheel centre
               
                body_box_mm=[-BD, BD, -BW, BW, ZB, ZT]),
    parts=[dict(name=p["name"], mass_g=round(p["mass"], 1), material=p["material"], note=p["note"]) for p in PARTS if not p["render_only"]],
)

if TAIL == "up":
    # --- print files: each printed part turned to the orientation it prints in, resting on z = 0
    pdir = os.path.join(HERE, "print")
    os.makedirs(pdir, exist_ok=True)
    ORIENT = dict(face_down_front=((0, 1, 0), 90.0), face_down_rear=((0, 1, 0), -90.0), flange_down_x=((0, 1, 0), -90.0), flat=None,
                  wheel=((1, 0, 0), -90.0), tyre=((1, 0, 0), 90.0), cap=((1, 0, 0), -90.0), flat_x=((0, 1, 0), 90.0),
                  mag_back=((0, 1, 0), 90.0), top_down=((1, 0, 0), 180.0), x_up=((0, 1, 0), 90.0), side_y=((1, 0, 0), 90.0),
                  y_down=((1, 0, 0), -90.0))
    ptab = []

    def overhang(m):
        """Area (mm^2) of facets steeper than 50 deg from vertical that do not lie on the bed: slopes / flat ceilings."""
        slope = ceil = 0.0
        for f in m.Facets:
            n = f.Normal
            if n.z < -0.766 and min(pt[2] for pt in f.Points) > 0.3:
                if n.z < -0.995:
                    ceil += f.Area
                else:
                    slope += f.Area
        return round(slope, 1), round(ceil, 1)

    def export_print(name, shape, how, material, mass):
        s_ = shape.copy()
        if ORIENT.get(how):
            ax, ang = ORIENT[how]
            s_.rotate(V(0, 0, 0), V(*ax), ang)
        bb = s_.BoundBox
        s_.translate(V(-bb.Center.x, -bb.Center.y, -bb.ZMin))
        m = mesh(s_, 0.05, 0.25)
        m.translate(0, 0, -m.BoundBox.ZMin)                      # the mesh, not the (loose) shape box, sits on the bed
        m.write(os.path.join(pdir, name + ".stl"))
        sl, ce = overhang(m)
        bb = s_.BoundBox
        ptab.append(dict(file="print/%s.stl" % name, material=material, mass_g=round(mass, 1),
                         bed_mm=[round(bb.XLength, 1), round(bb.YLength, 1), round(bb.ZLength, 1)],
                         unsupported_slope_mm2=sl, bridged_ceiling_mm2=ce))

    for p in PARTS:
        if p["printed"]:
            nm = p["name"].replace("left_", "")
            if HEAD == "magsafe" and not nm.startswith("mag"):
                continue                                         # the body parts are written by the default (lock) build
            export_print(nm, p["shape"], p["printed"], p["material"], p["mass"])
            os.makedirs(os.path.join(HERE, "parts"), exist_ok=True)       # the same part as a STEP solid, in the robot frame
            p["shape"].exportStep(os.path.join(HERE, "parts", nm + ".step"))
    if HEAD == "lock":
        # fit gauge: five bores from loose to tight; the number of notches beside a bore = its position in FITS
        FITS = (0.10, 0.05, 0.0, -0.05, -0.10)
        g = box(-36, 36, 0, 8.0, -7, 7)
        for i, f in enumerate(FITS):
            xg = -28.0 + 14.0 * i
            b_ = dd_bore(f, -1, 9.0); b_.translate(V(xg, 0, 0))
            g = g.cut(b_)
            for k in range(i + 1):
                g = g.cut(box(xg - 5.0 + 1.6 * k, xg - 4.2 + 1.6 * k, -1, 9, 5.8, 8))
        export_print("shaft_fit_gauge", g, "tyre", "PETG", PETG * g.Volume)
        report["fit_gauge"] = dict(bore_fit_mm=list(FITS), note="1 notch = +0.10 (loosest) ... 5 notches = -0.10 (tightest)")
    report["print"] = ptab

    doc = App.newDocument("Flamy1_Body")
    for p in PARTS:
        o = doc.addObject("Part::Feature", p["name"])
        o.Shape = p["shape"]
    doc.recompute()
    doc.saveAs(os.path.join(HERE, "Flamy1_Body_%s.FCStd" % HEAD))
    Part.makeCompound([p["shape"] for p in PARTS if not p["render_only"]]).exportStep(os.path.join(HERE, "flamy1_body_%s.step" % HEAD))
    json.dump(report, open(os.path.join(HERE, "body_report_%s.json" % HEAD), "w"), indent=1)

print("REPORT " + json.dumps({k: v for k, v in report.items() if k not in ("parts",)}))
