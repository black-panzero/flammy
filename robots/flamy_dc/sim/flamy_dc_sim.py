"""Flamy 1 (TT DC gear motors) simulator: Flamy 2's firmware-in-the-loop sim on the TT plant.

The control code, supervisor, kickstand and protocol are the same firmware as robots/flamy, so this file only
swaps the plant: this package's MJCF (66 mm wheels, 155.5 mm track, 0.96 kg, TT rotor inertia and gearbox
friction, from robots/flamy/cad with FLAMY_DRIVE=tt) and the motors.

Motor model (replaces the stepper velocity servos): like the DC firmware backend (src/motors_dc.cpp, no encoders)
  command = kp_motor_dc * a_cmd + v_target / DC_V_FULL_MM_S;  duty = +-(deadband_dc + (1 - deadband_dc) |command|)
  torque = T_stall * (duty - w / w_noload), both scaled by battery voltage / 6 V      (a DC motor: speed is NOT servoed)
and the wheel speed the firmware sees is the command, not the wheel.  The gearbox has play: inside
`backlash_deg` the motor side spins up on its own inertia and no torque reaches the wheel; once the teeth meet it
pushes in that direction only.
"""
from __future__ import annotations

import json
import math
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_PKG = os.path.dirname(_HERE)                                   # robots/flamy_dc
_ROBOTS = os.path.dirname(_PKG)
_STUDIO = os.path.join(os.path.dirname(_ROBOTS), "studio")
if _STUDIO not in sys.path:
    sys.path.insert(0, _STUDIO)

from perceptx_studio.sims import import_package_file  # noqa: E402

_flamy = import_package_file("flamy", "sim/flamy_sim.py")       # the shared firmware model (Flamy 2's package)

DEFAULT_MJCF = os.path.join(_PKG, "mjcf", "scene.xml")
DEFAULTS_FILE = os.path.join(_PKG, "params", "flamy_dc_defaults.json")
SKILLS_DIR = os.path.join(_PKG, "skills")


def tt_defaults(path: str = DEFAULTS_FILE) -> dict:
    """The FWP1 parameter values this robot needs instead of the table defaults (wheel size, track, 2S battery
    threshold, balance gains for the TT plant).  Same file the Tune page imports on the real robot."""
    with open(path) as f:
        return dict(json.load(f)["params"])


# TT gear motor 1:48 at 6 V (Adafruit / SunFounder data): 0.8 kgf.cm stall, 200 rpm no-load
TT_SIM = dict(
    stall_torque_nm=0.8 * 0.0980665,
    torque_zero_speed_rad_s=200.0 * 2.0 * math.pi / 60.0,
    vbat_start_mv=7900.0,        # 2S pack
)
# keys this plant adds to the sim configuration (FlamySim.set_param accepts them once they are in sim_cfg)
TT_EXTRA = dict(
    motor_v=7.4,                 # voltage at the driver; torque and no-load speed scale with motor_v / 6
    v_full_mm_s=853.0,           # firmware DC_V_FULL_MM_S: 200 rpm x 7.4/6 x pi x 66 mm
    backlash_deg=4.0,            # gearbox play at the wheel (TT gearboxes: a few degrees)
    rotor_inertia_kg_m2=1.6e-4,  # reflected rotor inertia (same estimate as the MJCF armature)
)


DEADBAND_RAMP = 0.06             # lib/motor_math


def dc_duty(a_cmd, v_target_mm_s, kp_motor_dc, deadband_dc, v_full_mm_s):
    """lib/motor_math dc_duty: command = acceleration term + speed / v_full; duty = deadband + (1 - deadband) x
    command (the offset fades in over the first DEADBAND_RAMP of command), signed, at most 1."""
    c = kp_motor_dc * a_cmd
    if v_full_mm_s > 0:
        c += v_target_mm_s / v_full_mm_s
    m = min(abs(c), 1.0)
    db = min(max(deadband_dc, 0.0), 0.95)
    k = 1.0 if m >= DEADBAND_RAMP else m / DEADBAND_RAMP
    d = db * k + (1.0 - db) * m
    return -d if c < 0 else d


class FlamyDcSim(_flamy.FlamySim):
    robot_id = "flamy_dc"  # protocol/SIM_INTERFACE.md
    # a robot built on the same TT plant (robots/flamy_shell*) subclasses this and points these at its own package
    MJCF = DEFAULT_MJCF
    DEFAULTS = DEFAULTS_FILE
    SKILLS = SKILLS_DIR
    EXTRA: dict = {}             # overrides of TT_EXTRA (e.g. v_full_mm_s for another wheel size)

    def __init__(self, mjcf_path=None, params=None, seed: int = 0, realtime_render: bool = False):
        merged = dict(TT_SIM)
        merged.update(tt_defaults(self.DEFAULTS))
        extra = dict(TT_EXTRA)
        extra.update(self.EXTRA)
        for k, v in (params or {}).items():
            (extra if k in extra else merged)[k] = v
        self._thm = [0.0, 0.0]          # motor-side shaft angle (rad, wheel frame) and speed
        self._wm = [0.0, 0.0]
        self.motor_duty = [0.0, 0.0]
        super().__init__(mjcf_path=mjcf_path or self.MJCF, params=merged, seed=seed, realtime_render=realtime_render)
        self.sim_cfg.update({k: float(v) for k, v in extra.items()})
        # this robot's own promoted skills (none yet), not Flamy 2's stepper-trained packages
        SR = _flamy.SR
        self.runtime = SR.SkillRuntime(self.geom, self.SKILLS, log=lambda t: self._log(2, t), front_geom=self.fgeom)
        self._set_motor(self._motor_on)

    def _set_motor(self, on: bool):
        super()._set_motor(on)
        for a in (self._la, self._ra):      # the MJCF velocity servos stay inert: torque comes from _wheel_motors
            self.m.actuator_gainprm[a, 0] = 0.0
            self.m.actuator_biasprm[a, 2] = 0.0

    def _wheel_torque_limits(self):
        pass

    def _wheel_motors(self, h):
        d, cfg = self.d, self.sim_cfg
        d.ctrl[self._la] = d.ctrl[self._ra] = 0.0
        vr = cfg["motor_v"] / 6.0
        T0, w0 = cfg["stall_torque_nm"] * vr, cfg["torque_zero_speed_rad_s"] * vr
        half = 0.5 * math.radians(cfg["backlash_deg"])
        J = max(cfg["rotor_inertia_kg_m2"], 1e-7)
        on = self._motor_on
        if on:
            self._gen[:] = self._gen_target          # encoder-less: the firmware's speed estimate is its command
        kp, db = self.p("kp_motor_dc"), self.p("deadband_dc")
        for k, jnt in enumerate((self._lw, self._rw)):
            dof, q = int(jnt.dofadr[0]), float(d.qpos[jnt.qposadr[0]])
            w = float(d.qvel[dof])
            duty = dc_duty(self.a_cmd, float(self._gen_target[k]), kp, db, cfg["v_full_mm_s"]) if on else 0.0
            self.motor_duty[k] = duty
            T = 0.0
            if not on:                               # driver asleep: outputs high-Z, the motor coasts with the wheel
                self._wm[k], self._thm[k] = w, min(max(self._thm[k], q - half), q + half)
            elif half <= 0.0:
                T = T0 * (duty - w / w0)
            else:
                # The motor side on its own for one step (semi-implicit Euler: speed first, then angle).  Taking the
                # speed first matters: a motor pushing its tooth accelerates with the wheel, and with the old speed it
                # would fall 1e-6 rad behind every step, count as "in the play" and lose half its torque.
                wm = self._wm[k] + T0 * (duty - self._wm[k] / w0) / J * h
                th = self._thm[k] + wm * h
                side = 1.0 if th >= q + half else (-1.0 if th <= q - half else 0.0)
                Tc = T0 * (duty - w / w0)            # motor torque if it turns with the wheel
                if side:                             # teeth meet: the motor side takes the wheel's speed
                    self._wm[k], self._thm[k] = w, q + side * half
                    if Tc * side > 0.0:              # and pushes; pulling away it leaves the tooth on the next step
                        T = Tc
                else:                                # in the play: the motor side runs on its own inertia
                    self._wm[k], self._thm[k] = wm, th
            d.qfrc_applied[dof] = T
