"""Collision check of the kickstand (servo, bracket, leg) on a built Flamy document (run under freecadcmd).

    freecadcmd robots/flamy/cad/check_stand.py                                         # Flamy 2: cad/Flamy.FCStd
    FLAMY_DRIVE=tt freecadcmd robots/flamy/cad/check_stand.py                          # Flamy 1: robots/flamy_dc/cad/Flamy_TT.FCStd

check_interference.py lets every stand_* part overlap every other one, so the stand is checked here on its own:
  * the fixed parts (servo, spline, bracket, idler screw, spacer clip) against each other and every neighbour;
  * the leg (leg, foot pad, horn) swung from stowed to the hard stop in 3 deg steps, against everything.
Prints the common volume (Shape.common) of every pair that touches by more than FLAMY_TOL mm^3 (default 0.5) and
marks the pairs that are meant to share material: the horn on the spline (press fit on the splines), the idler
screw in its insert hole.  Exit status = number of unexpected pairs.
"""
import json
import math
import os
import sys

import FreeCAD as App

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
if not os.path.exists(os.path.join(HERE, "build_flamy.py")):
    HERE = os.path.join(os.getcwd(), "robots", "flamy", "cad")
TT = os.environ.get("FLAMY_DRIVE", "stepper").strip().lower() == "tt"
PKG_CAD = os.path.join(os.path.dirname(os.path.dirname(HERE)), "flamy_dc", "cad") if TT else HERE
DOC = os.environ.get("FLAMY_DOC") or os.path.join(PKG_CAD, "Flamy_TT.FCStd" if TT else "Flamy.FCStd")
TOL = float(os.environ.get("FLAMY_TOL", 0.5))
MEANT = [("stand_horn", "stand_servo_spline"), ("stand_idler_pin", "stand_bracket")]
FIXED = ["stand_servo", "stand_servo_spline", "stand_bracket", "stand_idler_pin", "stand_spacer_clip"]
MOVING = ["stand_leg", "stand_foot_pad", "stand_horn"]
SKIP = ("stand_servo_lead", "wiring_harness", "fasteners_misc", "neck_servo_leads")   # lumped wires / fastener mass

mp = json.load(open(os.path.join(PKG_CAD, "mass_properties.json")))
piv = App.Vector(*[c * 1000.0 for c in mp["joints"]["stand_joint"]["xyz_m"]])
qmax = math.degrees(mp["joints"]["stand_joint"]["limit_rad"][1])
doc = App.openDocument(DOC)
objs = {o.Name: o.Shape for o in doc.Objects if o.isDerivedFrom("Part::Feature") and o.Shape.Solids and o.Name not in SKIP}
missing = [n for n in FIXED + MOVING if n not in objs]
if missing:
    print("missing parts:", missing); sys.stdout.flush(); os._exit(99)


def meant(a, b):
    return (a, b) in MEANT or (b, a) in MEANT


def common(sa, sb):
    if not sa.BoundBox.intersect(sb.BoundBox):
        return 0.0
    try:
        return sa.common(sb).Volume
    except Exception as e:
        print("  ? common failed:", e)
        return 0.0


bad = 0
worst = {}
print("%s: stand pivot (%.1f, %.1f) mm, travel %.1f deg" % (os.path.basename(DOC), piv.x, piv.z, qmax))
# fixed parts
for i, a in enumerate(FIXED):
    for b in list(objs):
        if b == a or b in MOVING or (b in FIXED and FIXED.index(b) <= i):
            continue
        v = common(objs[a], objs[b])
        if v > TOL:
            ok = meant(a, b)
            bad += 0 if ok else 1
            print("  %-8s %-20s x %-22s %8.2f mm^3" % ("meant" if ok else "CLASH", a, b, v))
# the leg through its travel
steps = [min(qmax, 3.0 * k) for k in range(int(qmax // 3) + 2)]
for q in steps:
    for a in MOVING:
        sa = objs[a].copy()
        sa.rotate(piv, App.Vector(0, 1, 0), -q)          # joint axis -y: + swings the leg back and down
        for b in list(objs):
            if b in MOVING:
                continue
            v = common(sa, objs[b])
            if v > TOL:
                key = (a, b)
                if key not in worst or v > worst[key][0]:
                    worst[key] = (v, q)
for (a, b), (v, q) in sorted(worst.items()):
    ok = meant(a, b)
    bad += 0 if ok else 1
    print("  %-8s %-20s x %-22s %8.2f mm^3 (worst at q = %.0f deg)" % ("meant" if ok else "CLASH", a, b, v, q))
# moving parts against each other (they move together: checked once)
for i, a in enumerate(MOVING):
    for b in MOVING[i + 1:]:
        v = common(objs[a], objs[b])
        if v > TOL:
            bad += 1
            print("  CLASH    %-20s x %-22s %8.2f mm^3" % (a, b, v))
# how close the leg comes to its neighbours at the two ends of the travel
for q in (0.0, qmax):
    leg = objs["stand_leg"].copy(); leg.rotate(piv, App.Vector(0, 1, 0), -q)
    near = sorted((leg.distToShape(s)[0], n) for n, s in objs.items() if n not in MOVING and leg.BoundBox.intersect(
        App.BoundBox(s.BoundBox.XMin - 6, s.BoundBox.YMin - 6, s.BoundBox.ZMin - 6, s.BoundBox.XMax + 6, s.BoundBox.YMax + 6, s.BoundBox.ZMax + 6)))
    print("  leg at q = %5.1f deg, nearest parts: %s" % (q, ", ".join("%s %.2f mm" % (n, d) for d, n in near[:5])))
print("%d poses of the leg checked (0 .. %.1f deg), %d unexpected overlaps (> %g mm^3)" % (len(steps), qmax, bad, TOL))
sys.stdout.flush()
os._exit(min(bad, 100))
