"""Flamy 3 · Locked simulator: Flamy 1's TT-motor firmware-in-the-loop sim (robots/flamy_dc/sim/flamy_dc_sim.py) on this
robot's plant: 100 mm wheels, the two-half body and the parking tail (stand_joint: a leg in a centre slot on the back
on an MG90S, axis parallel to the wheel axle).

The MG90S cannot lift the body, so the tail runs as the skills' parking tail (skill_runtime StandGeometry TAIL): it is
stowed or fully down, the wheels lean the body onto it and stand it up again, and there is no get-up from the back.
The runtime's TAIL model only needs where the foot is when the leg is down, so `_stand_geometry` hands it that point
(firmware: STAND_TAIL in flamy_config.h, FLAMY_ROBOT_SHELL block, same numbers)."""
from __future__ import annotations

import math
import os
import sys

import mujoco

_PKG = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_STUDIO = os.path.join(os.path.dirname(os.path.dirname(_PKG)), "studio")
if _STUDIO not in sys.path:
    sys.path.insert(0, _STUDIO)

from perceptx_studio.sims import import_package_file  # noqa: E402

_dc = import_package_file("flamy_dc", "sim/flamy_dc_sim.py")
_flamy = _dc._flamy
SR = _flamy.SR


class FlamyShellSim(_dc.FlamyDcSim):
    robot_id = "flamy_shell"
    MJCF = os.path.join(_PKG, "mjcf", "scene.xml")
    DEFAULTS = os.path.join(_PKG, "params", "flamy_shell_defaults.json")
    SKILLS = os.path.join(_PKG, "skills")
    EXTRA = dict(v_full_mm_s=1291.0)     # firmware DC_V_FULL_MM_S: 200 rpm x 7.4/6 x pi x 100 mm

    def _stand_geometry(self, jnt, side: float = -1.0):
        g = super()._stand_geometry(jnt, side)          # the leg as a swing leg: pivot, length, phi0, foot radius
        nid = mujoco.mj_name2id(self.m, mujoco.mjtObj.mjOBJ_NUMERIC, "stand_down_rad")
        if side > 0 or nid < 0 or g.kind == SR.TAIL:
            return g
        q_down = float(self.m.numeric_data[self.m.numeric_adr[nid]])
        phi = g.phi0 + q_down
        fx, fz = g.pivot_x - g.leg * math.sin(phi), g.pivot_z + g.leg * math.cos(phi)      # foot centre, leg down
        top = float(self.m.jnt_range[jnt.id][1])
        # TAIL convention: pivot_x = the foot's x when down, pivot_z - leg = its z
        return SR.StandGeometry(pivot_x=fx, pivot_z=fz + g.leg, leg=g.leg, foot_r=g.foot_r, wheel_r=g.wheel_r, side=side,
                                kind=SR.TAIL, q_down=q_down, max_deg=math.degrees(top))
