"""Flamy 3 · MagSafe simulator: the Flamy 3 · Locked simulator (robots/flamy_shell/sim/flamy_shell_sim.py: TT motors,
100 mm wheels, the parking tail on an MG90S) on this robot's plant."""
from __future__ import annotations

import os
import sys

_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_STUDIO = os.path.join(os.path.dirname(os.path.dirname(_PKG)), "studio")
if _STUDIO not in sys.path:
    sys.path.insert(0, _STUDIO)

from perceptx_studio.sims import import_package_file  # noqa: E402

_shell = import_package_file("flamy_shell", "sim/flamy_shell_sim.py")
_dc = _shell._dc
_flamy = _dc._flamy


class FlamyShellMagSim(_shell.FlamyShellSim):
    robot_id = "flamy_shell_mag"
    MJCF = os.path.join(_PKG, "mjcf", "scene.xml")
    DEFAULTS = os.path.join(_PKG, "params", "flamy_shell_mag_defaults.json")
    SKILLS = os.path.join(_PKG, "skills")
