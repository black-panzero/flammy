"""Flamy 3 · MagSafe simulator: Flamy 1's TT-motor firmware-in-the-loop sim (robots/flamy_dc/sim/flamy_dc_sim.py) on this
robot's plant: 100 mm wheels, the two-half body and the tail (stand_joint: a leg in a centre slot on the back, on a
DS3218-class servo, same kickstand kinematics as the other Flamys)."""
from __future__ import annotations

import os
import sys

_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_STUDIO = os.path.join(os.path.dirname(os.path.dirname(_PKG)), "studio")
if _STUDIO not in sys.path:
    sys.path.insert(0, _STUDIO)

from perceptx_studio.sims import import_package_file  # noqa: E402

_dc = import_package_file("flamy_dc", "sim/flamy_dc_sim.py")
_flamy = _dc._flamy


class FlamyShellMagSim(_dc.FlamyDcSim):
    robot_id = "flamy_shell_mag"
    MJCF = os.path.join(_PKG, "mjcf", "scene.xml")
    DEFAULTS = os.path.join(_PKG, "params", "flamy_shell_mag_defaults.json")
    SKILLS = os.path.join(_PKG, "skills")
    EXTRA = dict(v_full_mm_s=1291.0)     # firmware DC_V_FULL_MM_S: 200 rpm x 7.4/6 x pi x 100 mm
