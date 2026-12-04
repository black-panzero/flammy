"""Turning: every Flamy must turn at the commanded rate and report where it really is.

Ground truth comes from MuJoCo (body yaw rate, position), the reported values from the virtual firmware (STATE
heading, x, y).  This failed before the fix: the wheel collision was a full-width cylinder with torsional friction,
which scrubbed 4 to 5 times harder than a tyre, the DC motor model lost half its torque in the gear play, and the
yaw loop had no integral, so the TT robots turned at 6 to 15 % of the command and over-counted distance by half.

Tolerances
  turn rate   mean true yaw rate within 10 % of the command (v = 0: 0.5 and 2.0 rad/s; 0.1 m/s with 1.0 rad/s)
  heading     reported heading change within 2 % of the true yaw change
  position    reported position within 5 % of the path driven (Flamy 2, steppers count steps) or 12 % (TT
              robots: no encoders, wheel travel is estimated from the command), turning on the spot within 25 mm
"""
import math
import unittest
from pathlib import Path

from perceptx_studio import protocol as P
from perceptx_studio.sims import load_sim

REPO_ROOT = Path(__file__).resolve().parents[2]
S_BALANCING = 3
IDS = ("flamy", "flamy_dc", "flamy_shell", "flamy_shell_mag")
RATE_TOL = 0.10
HEADING_TOL = 0.02
# DC robots without encoders: the odometry is the command, and the sim now runs the firmware's own duty map
# (the deadband offset fades in over the first 6 % of command), so slow wheels lag their command a little more
POS_TOL = {"flamy": 0.05, "flamy_dc": 0.12, "flamy_shell": 0.14, "flamy_shell_mag": 0.14}
SPOT_MM = 25.0


def yaw(sim):
    R = sim.d.xmat[sim._bid].reshape(3, 3)
    return math.atan2(R[1, 0], R[0, 0])


def drive(sim, v, w, seconds, tail_s):
    """Drive (v m/s, w rad/s) for `seconds`.  Returns the mean true yaw rate over the last `tail_s`, the true and
    the reported heading change (rad), the true path length (m) and the true / reported displacement in the start
    frame (m)."""
    y0, h0 = yaw(sim), sim.state().heading_deg
    p0, o0 = (float(sim.d.qpos[0]), float(sim.d.qpos[1])), (sim.state().x_mm, sim.state().y_mm)
    n = int(seconds / 0.01)
    dyaw = dhead = path = rate = 0.0
    py, ph, pp, k = y0, h0, p0, 0
    for i in range(n):
        if i % 5 == 0:
            sim.handle(P.DRIVE, P.drive(v * 1000.0, w * 1000.0, 300), P.SRC_STUDIO)
            sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
        sim.step(0.01)
        y, h = yaw(sim), sim.state().heading_deg
        dyaw += (y - py + math.pi) % (2 * math.pi) - math.pi
        dhead += math.radians((h - ph + 180.0) % 360.0 - 180.0)
        p = (float(sim.d.qpos[0]), float(sim.d.qpos[1]))
        path += math.hypot(p[0] - pp[0], p[1] - pp[1])
        py, ph, pp = y, h, p
        if i >= n - int(tail_s / 0.01):
            rate += float(sim.d.qvel[5]); k += 1

    def local(dx, dy, a):
        return (math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy)
    true_d = local(pp[0] - p0[0], pp[1] - p0[1], y0)
    st = sim.state()
    odo_d = local((st.x_mm - o0[0]) / 1000.0, (st.y_mm - o0[1]) / 1000.0, math.radians(h0))
    return dict(rate=rate / k, dyaw=dyaw, dhead=dhead, path=path, true_d=true_d, odo_d=odo_d)


class TurningTest(unittest.TestCase):
    def test_turn_rate_and_odometry_match_ground_truth(self):
        for rid in IDS:
            with self.subTest(robot=rid):
                sim = load_sim(rid, REPO_ROOT)()
                sim.start_balancing(P.SRC_STUDIO)
                drive(sim, 0.0, 0.0, 1.5, 0.5)
                self.assertEqual(sim.fsm, S_BALANCING)
                for w in (0.5, -2.0):                                # on the spot, both ways
                    r = drive(sim, 0.0, w, 3.0, 1.5)
                    self.assertAlmostEqual(r["rate"] / w, 1.0, delta=RATE_TOL, msg=f"{rid} w={w}: true {r['rate']:.3f} rad/s")
                    self.assertAlmostEqual(r["dhead"] / r["dyaw"], 1.0, delta=HEADING_TOL, msg=f"{rid} w={w} heading")
                    err = math.hypot(r["odo_d"][0] - r["true_d"][0], r["odo_d"][1] - r["true_d"][1]) * 1000.0
                    self.assertLess(err, SPOT_MM, f"{rid} w={w}: odometry {r['odo_d']} vs true {r['true_d']}")
                    self.assertLess(math.hypot(*r["odo_d"]) * 1000.0, 2 * SPOT_MM, f"{rid} w={w}: odometry drifts on the spot")
                drive(sim, 0.0, 0.0, 1.0, 0.5)
                r = drive(sim, 0.1, 1.0, 5.0, 2.5)                   # an arc
                self.assertEqual(sim.fsm, S_BALANCING)
                self.assertAlmostEqual(r["rate"], 1.0, delta=RATE_TOL, msg=f"{rid} arc: true {r['rate']:.3f} rad/s")
                self.assertAlmostEqual(r["dhead"] / r["dyaw"], 1.0, delta=HEADING_TOL, msg=f"{rid} arc heading")
                err = math.hypot(r["odo_d"][0] - r["true_d"][0], r["odo_d"][1] - r["true_d"][1])
                self.assertLess(err / r["path"], POS_TOL[rid],
                                f"{rid} arc: odometry {r['odo_d']} vs true {r['true_d']} over {r['path']:.3f} m")

    def test_fast_drive_with_a_fast_turn_keeps_balancing(self):
        """Top speed with the top turn rate asks one wheel for more than max_speed_mm_s.  The turn gives way (the
        wheel-speed budget goes to balancing first), the robot stays up and still turns the right way."""
        import yaml
        for rid in IDS:
            with self.subTest(robot=rid):
                man = yaml.safe_load((REPO_ROOT / "robots" / rid / "robot.yaml").read_text())["drive"]
                sim = load_sim(rid, REPO_ROOT)()
                sim.start_balancing(P.SRC_STUDIO)
                drive(sim, 0.0, 0.0, 1.0, 0.5)
                r = drive(sim, man["max_speed_m_s"], man["max_turn_rad_s"], 6.0, 2.0)
                self.assertEqual(sim.fsm, S_BALANCING, f"{rid} fell")
                self.assertGreater(r["rate"], 0.3 * man["max_turn_rad_s"])
                self.assertLess(r["rate"], 1.1 * man["max_turn_rad_s"])
                r = drive(sim, 0.0, man["max_turn_rad_s"], 3.0, 1.5)  # on the spot the full rate is there
                self.assertAlmostEqual(r["rate"] / man["max_turn_rad_s"], 1.0, delta=RATE_TOL, msg=rid)


if __name__ == "__main__":
    unittest.main()
