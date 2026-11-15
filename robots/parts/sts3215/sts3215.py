"""Feetech STS3215 serial bus servo: one dimensionally faithful model for every robot that uses it.

Sources, the dimension table and what is still unconfirmed are in README.md next to this file.  In short: the
outline and heights are from Feetech's drawing, the mounting hole positions from the distributor's STEP model and
2D drawing of the same case (Waveshare ST3215), the electrical figures from Feetech's specification sheets.

The real servo has NO mounting ears.  It is held by 2 mm self-tapping screws driven into eight blind holes in the
case, four on the output face and four on the opposite (idler) face, and a bracket can also carry it on both
sides at once: the output horn on one side and a free-turning rear horn on a 6 mm boss on the other.

LOCAL FRAME (millimetres)
  origin  on the output axis, in the plane of the case face around the output shaft (the low "29 mm" face)
  +z      out of the output shaft (towards the output horn)
  -x      the way the case runs from the shaft: the case spans x = -FAR .. +NEAR (35.12 behind, 10.11 in front)
  y       across the width, case spans +-W/2
  z = 0 .. -BODY_H is the case at the shaft end; the screw rails stand RAIL proud of both faces, the motor cover
  and the board cover stand a little higher still (overall H = 35).

The numbers and VARIANTS import without FreeCAD (the exporters, sims and tests read them); the solids need
freecadcmd.  Used by robots/rover6/cad/build_rover6.py and robots/crab/cad/build_crab.py.
"""
import math

try:                                   # the data below is also read by plain Python (exporters, sims, tests)
    import FreeCAD as App
    import Part
except ImportError:                    # pragma: no cover
    App = Part = None

# ----------------------------------------------------------------------------------- dimensions (mm)
L = 45.23               # case length                                   (Feetech drawing)
W = 24.73               # case width                                    (Feetech drawing)
H = 35.0                # overall case height, motor cover to board cover (Feetech drawing)
BODY_H = 29.0           # case height at the shaft end, face to face     (Feetech drawing)
MID_H = 32.0            # height over the screw rails                    (Feetech drawing)
NEAR = 10.11            # output axis -> the near end of the case        (Waveshare drawing; Feetech: 12.5 from the middle)
FAR = L - NEAR          # output axis -> the far end of the case (35.12)
RAIL = (MID_H - BODY_H) / 2.0        # 1.5: screw rails proud of each shaft-end face
TOP_COVER = 2.6         # motor cover proud of the output face          (Waveshare STEP)
BOTTOM_COVER = 3.4      # board cover proud of the idler face           (Waveshare STEP); 29 + 2.6 + 3.4 = 35
SPLINE_T, SPLINE_OD, SPLINE_H = 25, 5.9, 3.4      # output spline, height above the face  (Feetech)
HORN_SCREW = "M3 x 6"   # output horn centre screw                       (Feetech)
IDLER_D, IDLER_H = 6.0, 4.1          # rear boss on the idler face, on the output axis  (Feetech drawing)
IDLER_SCREW = "PA3.0 x 5 self-tapping"            # into the rear boss   (Feetech drawing)
HORN_D = 19.2           # output horn and rear horn disc diameter        (Waveshare drawing)
HORN_PCD, HORN_HOLE_D, HORN_HOLES = 14.0, 2.5, 4  # horn bolt circle; 2.5 mm holes read as M3 tapped (unconfirmed)
HORN_FACE = 4.7         # outer face of the output horn above the output face   (Waveshare STEP)
REAR_HORN_FACE = 3.55   # outer face of the rear horn beyond the idler face     (Waveshare STEP)
HORN_SPAN = HORN_FACE + BODY_H + REAR_HORN_FACE   # 37.25 horn face to horn face (Waveshare drawing)
Z_MID = (HORN_FACE - BODY_H - REAR_HORN_FACE) / 2.0   # local z half-way between the two horn faces (-13.925)

# mounting holes: 8 blind holes for 2 mm self-tapping screws ("8-PA2.0" on Feetech's drawing), mouths on the rails
MOUNT_SCREW = "ST2.0 self-tapping (PA2.0)"
MOUNT_PILOT_D = 1.6     # hole in the case                               (Waveshare STEP)
MOUNT_DEPTH = 4.0       # modelled depth; the real depth is UNCONFIRMED (the STEP shows at least 2.8)
MOUNT_Y = 10.25         # +-, so 20.5 apart across the width             (Waveshare drawing)
MOUNT_X_TOP = (-8.30, -29.00)        # output face: 8.3 and 29.0 behind the axis   (Waveshare drawing: 18.41, 20.7, 6.11)
MOUNT_X_BOTTOM = (-8.30, -32.75)     # idler face: 8.3 and 32.75 behind the axis   (Waveshare drawing: 18.41, 24.45)
Z_TOP_RAIL = RAIL                    # +1.5: where a part screwed to the output face sits
Z_BOTTOM_RAIL = -BODY_H - RAIL       # -30.5: where a part screwed to the idler face sits

# connectors: two 5264 3-pin (GND, V, DATA) in a pocket on the idler face, between the rear boss and the board cover
CONN_X = (-17.25, -11.65)
CONN_Y = 9.5
PLUG_PROUD = 10.0       # room kept for the two plugs and the cable bend below the idler face (UNCONFIRMED estimate)
MASS_G = 55.0           # 55 +- 1 g (Feetech); whether that includes the horns is not stated

# ----------------------------------------------------------------------------------- electrical variants
KGCM = 0.0980665        # N m per kgf cm


def _variant(key, part, rated_v, input_v, stall_kgcm, s_per_60, rpm, stall_a, no_load_a, rated_kgcm, source):
    return dict(key=key, part_number=part, name="Feetech %s" % part, rated_v=rated_v, input_v=input_v,
                stall_kgcm=stall_kgcm, stall_nm=round(stall_kgcm * KGCM, 2), no_load_s_per_60deg=s_per_60,
                no_load_rpm=rpm, no_load_rad_s=round(math.radians(60.0) / s_per_60, 2), stall_a=stall_a,
                no_load_a=no_load_a, rated_kgcm=rated_kgcm, gear_ratio=345, mass_g=MASS_G, source=source)


VARIANTS = {
    # Feetech product specification "STS3215, 7.4V 19KG.CM", edition A/0, 2020-04-10
    "7.4V": _variant("7.4V", "STS3215 7.4 V 19.5 kg cm", 7.4, (4.0, 7.4), 19.5, 0.192, 52, 2.5, 0.15, 5.0,
                     "Feetech specification STS3215 A/0 (2020-04-10)"),
    # Feetech product page "12V 30KG.CM magnetic encoding servo STS3215", model ST-3215-C018
    "12V": _variant("12V", "STS3215 12 V 30 kg cm (ST-3215-C018)", 12.0, (4.0, 14.0), 30.0, 0.222, 45, 2.7, 0.18, 10.0,
                    "Feetech product page ST-3215-C018"),
}

COLORS = dict(sts_case="#2E2F32", sts_cap="#1C1C1E", sts_horn="#A9AEB3", sts_conn="#E9E7E2")


def mount_holes(face):
    """Local (x, y, z) of the four screw hole mouths on one face: "top" = output face, "bottom" = idler face."""
    xs, z = (MOUNT_X_TOP, Z_TOP_RAIL) if face == "top" else (MOUNT_X_BOTTOM, Z_BOTTOM_RAIL)
    return [(x, sy * MOUNT_Y, z) for x in xs for sy in (-1, 1)]


def horn_holes(rear=False):
    """Local (x, y, z) of the four horn bolt holes on the outer face of the output horn (or the rear horn)."""
    z = -BODY_H - REAR_HORN_FACE if rear else HORN_FACE
    r = HORN_PCD / 2.0
    return [(r, 0.0, z), (0.0, r, z), (-r, 0.0, z), (0.0, -r, z)]


# ----------------------------------------------------------------------------------- solids (FreeCAD)
def _box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, App.Vector(x0, y0, z0))


def _cyl(r, z0, z1, x=0.0, y=0.0):
    return Part.makeCylinder(r, abs(z1 - z0), App.Vector(x, y, min(z0, z1)), App.Vector(0, 0, 1))


def _fuse(shapes):
    s = shapes[0]
    for t in shapes[1:]:
        s = s.fuse(t)
    try:
        return s.removeSplitter()
    except Exception:
        return s


_cache = {}


def solids():
    """{name: shape} in the local frame: case (middle shell), caps (top and bottom shells, rails, covers, output
    spline, rear boss; the eight mounting holes are real holes), connector, horn, rear_horn."""
    if _cache:
        return _cache
    V = App.Vector
    body = _box(-FAR, NEAR, -W / 2, W / 2, -BODY_H, 0.0)
    try:
        body = body.makeFillet(2.0, [e for e in body.Edges if abs(abs(e.tangentAt(e.FirstParameter).z) - 1.0) < 1e-6])
    except Exception:
        pass
    big = 100.0
    top = body.common(_box(-big, big, -big, big, -6.0, 1.0))
    mid = body.common(_box(-big, big, -big, big, -19.0, -6.0))
    bot = body.common(_box(-big, big, -big, big, -BODY_H - 1.0, -19.0))
    # output face: two screw rails and the motor cover between them
    rails_t = [_box(-34.16, -6.23, sy * 6.96, sy * 11.75, 0.0, RAIL) for sy in (-1, 1)]
    cover_t = _box(-33.67, -9.57, -6.72, 6.72, 0.0, TOP_COVER)
    spline = _cyl(SPLINE_OD / 2, 0.0, SPLINE_H).fuse(_cyl(5.25, 0.0, 0.3)).cut(_cyl(1.25, SPLINE_H - 6.0, SPLINE_H + 1))
    # idler face: two screw rails, the board cover, the rear boss
    rails_b = [_box(-34.30, -6.23, sy * 8.90, sy * 11.80, -BODY_H - RAIL, -BODY_H) for sy in (-1, 1)]
    cover_b = _box(-29.20, -19.77, -8.74, 8.74, -BODY_H - BOTTOM_COVER, -BODY_H)
    boss = _cyl(IDLER_D / 2, -BODY_H - IDLER_H, -BODY_H).cut(_cyl(1.3, -BODY_H - IDLER_H - 1, -BODY_H - IDLER_H + 5))
    caps = _fuse([top, bot] + rails_t + [cover_t, spline] + rails_b + [cover_b, boss])
    pocket = _box(CONN_X[0], CONN_X[1], -CONN_Y, CONN_Y, -BODY_H - 0.1, -BODY_H + 1.5)
    caps = caps.cut(pocket)
    for (x, y, z) in mount_holes("top"):
        caps = caps.cut(_cyl(MOUNT_PILOT_D / 2, z - MOUNT_DEPTH, z + 0.1, x, y))
    for (x, y, z) in mount_holes("bottom"):
        caps = caps.cut(_cyl(MOUNT_PILOT_D / 2, z - 0.1, z + MOUNT_DEPTH, x, y))
    conn = []
    for sy in (-1, 1):                 # two 5264 3-pin headers, open towards -z
        c = _box(CONN_X[0] + 0.5, CONN_X[1] - 0.5, sy * 0.6, sy * 8.6, -BODY_H + 0.2, -BODY_H + 1.5)
        conn.append(c.cut(_box(CONN_X[0] + 1.3, CONN_X[1] - 1.3, sy * 1.4, sy * 7.8, -BODY_H, -BODY_H + 1.0)))
    r = HORN_PCD / 2.0
    holes = [(r, 0.0), (0.0, r), (-r, 0.0), (0.0, -r)]
    horn = _cyl(5.3, 0.4, 2.4).fuse(_cyl(HORN_D / 2, 2.4, HORN_FACE))
    horn = horn.cut(_fuse([_cyl(HORN_HOLE_D / 2, 2.0, HORN_FACE + 1, x, y) for x, y in holes] + [_cyl(1.6, 0.0, HORN_FACE + 1),
                                                                                             _cyl(SPLINE_OD / 2, 0.0, 3.5)]))
    zr = -BODY_H - REAR_HORN_FACE
    rear = _cyl(4.46, zr + 2.0, -BODY_H - 0.2).fuse(_cyl(HORN_D / 2, zr, zr + 2.0))
    rear = rear.cut(_fuse([_cyl(HORN_HOLE_D / 2, zr - 1, zr + 2.4, x, y) for x, y in holes] + [_cyl(IDLER_D / 2 + 0.05, zr - 1, 0.0)]))
    _cache.update(case=mid, caps=caps, connector=_fuse(conn), horn=horn.removeSplitter(), rear_horn=rear.removeSplitter())
    return _cache


# name -> (colour key, share of MASS_G, material)
_PARTS = dict(case=("sts_case", 0.44, "servo"), caps=("sts_cap", 0.49, "servo"), connector=("sts_conn", 0.01, "PA"),
              horn=("sts_horn", 0.04, "aluminium"), rear_horn=("sts_horn", 0.02, "aluminium"))


def parts(placement, horn=True, rear_horn=True):
    """[(name, shape, colour key, mass g, material)] with every solid moved by `placement` (a function
    shape -> shape, e.g. from place()).  Without a horn its share of the 55 g stays with the caps."""
    out = []
    spare = 0.0
    for nm, (col, share, mat) in _PARTS.items():
        if (nm == "horn" and not horn) or (nm == "rear_horn" and not rear_horn):
            spare += share
    for nm, sh in solids().items():
        col, share, mat = _PARTS[nm]
        if (nm == "horn" and not horn) or (nm == "rear_horn" and not rear_horn):
            continue
        out.append((nm, placement(sh), col, MASS_G * (share + (spare if nm == "caps" else 0.0)), mat))
    return out


def plug_keepout():
    """The space the two bus plugs and their cable bend need below the idler face (local frame).  Mounts must
    leave it open; the collision checks test against it."""
    return _box(CONN_X[0] - 0.4, CONN_X[1] + 0.4, -CONN_Y + 0.5, CONN_Y - 0.5, -BODY_H - PLUG_PROUD, -BODY_H + 1.0)


def envelope(clear=0.0):
    """The case with its rails and covers as one simple solid grown by `clear` (for cutting pockets in mounts)."""
    c = clear
    return _fuse([_box(-FAR - c, NEAR + c, -W / 2 - c, W / 2 + c, -BODY_H - c, c),
                  _box(-34.3 - c, -6.23 + c, -W / 2 - c, W / 2 + c, -BODY_H - RAIL - c, RAIL + c),
                  _box(-33.67 - c, -9.57 + c, -6.72 - c, 6.72 + c, 0.0, TOP_COVER + c),
                  _box(-29.2 - c, -19.77 + c, -8.74 - c, 8.74 + c, -BODY_H - BOTTOM_COVER - c, -BODY_H)])


def place(point, out_dir, long_dir, ref="horn"):
    """Placement function shape -> shape.  The output shaft points along out_dir, the case runs from the shaft
    along long_dir (both unit axis vectors, perpendicular), and the local point (0, 0, z_ref) lands on `point`:
    ref = "horn" (outer face of the output horn, where the driven part bolts on), "face" (the case's output face)
    or "mid" (half-way between the two horn faces).  The returned function also has .pt((x, y, z)) and
    .vec((x, y, z)) to map local points and directions, for placing screw holes."""
    zref = {"horn": HORN_FACE, "face": 0.0, "mid": Z_MID}[ref]
    ez = [float(c) for c in out_dir]
    ex = [-float(c) for c in long_dir]
    ey = [ez[1] * ex[2] - ez[2] * ex[1], ez[2] * ex[0] - ez[0] * ex[2], ez[0] * ex[1] - ez[1] * ex[0]]
    t = [point[i] - zref * ez[i] for i in range(3)]

    def vec(p):
        return tuple(p[0] * ex[i] + p[1] * ey[i] + p[2] * ez[i] for i in range(3))

    def pt(p):
        v = vec(p)
        return tuple(v[i] + t[i] for i in range(3))

    def f(sh):
        m = App.Matrix(ex[0], ey[0], ez[0], t[0], ex[1], ey[1], ez[1], t[1], ex[2], ey[2], ez[2], t[2], 0, 0, 0, 1)
        s = sh.copy()
        s.Placement = App.Placement(m).multiply(s.Placement)
        return s
    f.pt, f.vec = pt, vec
    return f
