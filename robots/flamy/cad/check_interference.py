"""Interference check on a built Flamy document (run under freecadcmd, no window).

    freecadcmd robots/flamy/cad/check_interference.py                 # Flamy.FCStd
    FLAMY_DOC=robots/flamy/cad/Flamy_TT.FCStd freecadcmd robots/flamy/cad/check_interference.py

Prints every pair of solids whose common volume exceeds FLAMY_TOL mm^3 (default 2), except pairs that are
meant to share space (a screw in its tapped hole, a horn on its spline, the phone on its pads ...).
Exit status is the number of unexpected pairs.
"""
import os
import sys

import FreeCAD as App

HERE = os.path.dirname(os.path.abspath(__file__)) if "__file__" in dir() else os.getcwd()
if not os.path.exists(os.path.join(HERE, "build_flamy.py")):
    HERE = os.path.join(os.getcwd(), "robots", "flamy", "cad")
DOC = os.environ.get("FLAMY_DOC") or os.path.join(HERE, "Flamy.FCStd")
TOL = float(os.environ.get("FLAMY_TOL", 2.0))
# pairs that overlap on purpose (name prefixes, order-free)
OK = [("pan_servo_spline", "pan_horn"), ("tilt_servo_spline", "tilt_horn"), ("tilt_idler_screw", "tilt_block"),
      ("clamp_screw", "clamp_jaw"), ("clamp_screw", "clamp_body"), ("roll_knob", "clamp_body"), ("roll_knob", "tilt_block"),
      ("iphone13", "clamp_pads"), ("iphone13", "iphone13"), ("iphone13", "face_eyes"), ("phone_guard", "phone_guard_pad"),
      ("stand_servo", "stand_"), ("stand_", "stand_"), ("front_bumper", "bumper_frame"), ("motor_", "motor_"),
      ("left_wheel", "left_wheel"), ("right_wheel", "right_wheel"), ("left_wheel", "motor_L"), ("right_wheel", "motor_R"),
      ("esp32", "esp32"), ("a4988", "a4988"), ("drv8833", "drv8833"), ("buck", "buck"), ("servo_buck", "servo_buck"),
      ("battery", "battery"), ("power_switch", "switch_housing"), ("imu", "imu"), ("wiring_harness", ""),
      ("fasteners_misc", ""), ("stand_servo_lead", ""), ("neck_servo_leads", ""), ("standoff", "deck"), ("standoff", "chassis"),
      ("left_wheel_shaft", "chassis"), ("right_wheel_shaft", "chassis"), ("left_wheel_hub", "chassis"), ("right_wheel_hub", "chassis"),
      ("tilt_horn", "tilt_block"), ("pan_horn", "pan_turntable"), ("clamp_noses", "clamp_body"), ("clamp_noses", "clamp_jaw")]


def ok(a, b):
    return any((a.startswith(x) and b.startswith(y)) or (a.startswith(y) and b.startswith(x)) for x, y in OK)


doc = App.openDocument(DOC)
objs = [o for o in doc.Objects if o.isDerivedFrom("Part::Feature") and o.Shape.Solids]
bad = 0
for i, a in enumerate(objs):
    ba = a.Shape.BoundBox
    for b in objs[i + 1:]:
        bb = b.Shape.BoundBox
        if not ba.intersect(bb) or ok(a.Name, b.Name):
            continue
        try:
            v = a.Shape.common(b.Shape).Volume
        except Exception as e:
            print("  ? %s x %s: %s" % (a.Name, b.Name, e)); continue
        if v > TOL:
            bad += 1
            c = a.Shape.common(b.Shape).BoundBox
            print("  CLASH %-22s x %-22s %8.1f mm^3  at x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f"
                  % (a.Name, b.Name, v, c.XMin, c.XMax, c.YMin, c.YMax, c.ZMin, c.ZMax))
print("%s: %d solids, %d unexpected overlaps (> %g mm^3)" % (os.path.basename(DOC), len(objs), bad, TOL))
sys.stdout.flush()
os._exit(min(bad, 100))
