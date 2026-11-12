"""TT DC gear motor, dual shaft (the yellow 3-6 V robot-car gearmotor): the vendor-style CAD model as FreeCAD shapes.

Source model: tt_motor_dual_shaft.step in this folder (downloaded by the project owner, "TT Motor Dual Shaft").
The same housing is sold with 1:48, 1:90, 1:120 and 1:220 gear sets, so one model serves every ratio.

STEP frame: output shaft along z through the origin (stubs to z = +9.0 and -27.8), housing mid-plane z = -9.4
(18.8 mm thick, faces z = 0 and -18.8), 22.5 mm wide in x, long axis along y: gearbox end + screw tab at
y = +16.2, motor end cap at y = -53 (solder tag to -54).  Two M3 through holes at (+-8.8, -20.6), a 2 mm
locating nub on the z = 0 face at y = -11.3, the motor strap clip 2.5 mm proud of the z = -18.8 face at y = -32.

Used under freecadcmd by robots/rover6/cad/build_rover6.py and robots/rover/cad/build_rover.py.
"""
import os

import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.join(HERE, "tt_motor_dual_shaft.step")

# dimensions read off the model (mm)
THICK = 18.8            # housing thickness (along the shaft)
WIDTH = 22.5
END = 16.2              # shaft -> gearbox end (with the screw tab)
TAIL = 54.0             # shaft -> motor end
STUB = 7.9              # each output stub beyond its housing boss
BOSS = 1.1              # shaft boss proud of the housing face
NUB = (11.3, 2.0, 1.9)  # locating nub: distance from the shaft towards the motor, height, radius
CLIP = (32.0, 2.5)      # strap clip: distance from the shaft towards the motor, height
HOLE_DY, HOLE_DX, HOLE_D = 20.6, 8.8, 3.0
MASS_G = 30.6

# solid index in the STEP -> (name, colour key, mass g, material)
_SOLIDS = {
    7: ("housing", "tt_yellow", 12.6, "ABS + POM gears"),
    6: ("shaft", "tt_white", 1.4, "POM"),
    5: ("can", "metal", 13.6, "steel"),
    4: ("endcap", "tt_white", 1.6, "PA"),
    0: ("strap", "tt_strap", 0.8, "PP"),
    1: ("tag_a", "brass", 0.2, "brass"),
    2: ("tag_b", "brass", 0.2, "brass"),
    3: ("vent", "motor_cap", 0.2, "PA"),
}
COLORS = dict(tt_yellow="#E8B420", tt_white="#E9E7E2", tt_strap="#D8D4C6")

_cache = {}


def _load():
    if "s" not in _cache:
        s = Part.Shape()
        s.read(STEP)
        _cache["s"] = s.Solids
    return _cache["s"]


def parts(placement):
    """[(name, shape, colour key, mass g, material)] with every solid moved by `placement` (an App.Placement or a
    function shape -> shape)."""
    out = []
    solids = _load()
    for i, (nm, col, mass, mat) in _SOLIDS.items():
        sh = solids[i].copy()
        if callable(placement):
            sh = placement(sh)
        else:
            sh.Placement = placement.multiply(sh.Placement)
        out.append((nm, sh, col, mass, mat))
    return out


def upright(shaft_pt, inboard, lean_deg=0.0, lean_axis=None):
    """Placement function: shaft along y through shaft_pt, the nub face (STEP z = 0) facing `inboard` (+1 = +y,
    -1 = -y) with that face's plane at y = shaft_pt[1], the motor end UP (+z).  lean_deg then turns the motor about
    the shaft (+ = motor end towards +x)."""
    V = App.Vector

    def f(sh):
        sh = sh.copy()
        if inboard < 0:
            sh.rotate(V(0, 0, 0), V(0, 1, -1), 180.0)      # (x, y, z) -> (-x, -z, -y)
        else:
            sh.rotate(V(0, 0, 0), V(1, 0, 0), -90.0)       # (x, y, z) -> (x, z, -y)
        if lean_deg:
            sh.rotate(V(0, 0, 0), V(0, 1, 0), lean_deg)
        sh.translate(V(*shaft_pt))
        return sh
    return f
