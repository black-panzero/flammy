"""Grid path planning, wheel-turn maths and the calibrated odometer (perceptx_studio/pathplan.py)."""
import math
import tempfile
import unittest
from pathlib import Path

from perceptx_studio import pathplan as pp

GEOM = pp.Geometry(0.100, 0.149)          # Flamy 3: 100 mm wheels, 149 mm track


class WheelMaths(unittest.TestCase):
    def test_one_revolution_is_the_circumference(self) -> None:
        self.assertAlmostEqual(GEOM.circumference_m, 0.31416, places=4)
        self.assertAlmostEqual(GEOM.wheel_turns(GEOM.circumference_m), 1.0)
        self.assertAlmostEqual(GEOM.wheel_turns(1.0), 3.1831, places=3)

    def test_spin_on_the_spot(self) -> None:
        # a full turn on the spot: each wheel rolls the circle of the track = pi * track
        self.assertAlmostEqual(GEOM.spin_turns(2 * math.pi), 0.149 / 0.100, places=6)

    def test_legs_of_a_square(self) -> None:
        pts = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
        legs, tot = pp.legs((0, 0, 0), pts, GEOM, [1, 2, 3, 4])
        self.assertEqual([l["turn_deg"] for l in legs], [0.0, 90.0, 90.0, 90.0])
        self.assertTrue(all(abs(l["distance_m"] - 1) < 1e-9 for l in legs))
        self.assertAlmostEqual(legs[0]["wheel_turns"], 3.183, places=3)
        self.assertAlmostEqual(tot["distance_m"], 4.0)
        self.assertAlmostEqual(tot["wheel_turns"], 12.73, places=2)
        self.assertEqual([l["waypoint"] for l in legs], [1, 2, 3, 4])

    def test_no_wheels_no_turn_counts(self) -> None:
        legs, tot = pp.legs((0, 0, 0), [(0, 0), (1, 0)], pp.Geometry(None, None))
        self.assertIsNone(legs[0]["wheel_turns"])
        self.assertIsNone(tot["wheel_turns"])


class Routing(unittest.TestCase):
    def test_straight_without_blocked_cells(self) -> None:
        pts, marks = pp.route((0, 0), [[1, 0], [1, 1]], [], 0.25, 0.1)
        self.assertEqual(pts, [(0, 0), (1.0, 0.0), (1.0, 1.0)])
        self.assertEqual(marks, [1, 2])

    def test_goes_around_a_wall(self) -> None:
        cell = 0.25
        wall = [[3, j] for j in range(-3, 3)]          # x 0.75..1.0, y -0.75..0.75, across the straight line
        pts, marks = pp.route((0, 0), [[2, 0]], wall, cell, GEOM.clearance_m())
        self.assertGreater(len(pts), 2)
        self.assertEqual(pts[-1], (2.0, 0.0))
        self.assertEqual(marks, [len(pts) - 1])
        bl = {(c[0], c[1]) for c in wall}
        for a, b in zip(pts, pts[1:]):
            self.assertTrue(pp.segment_clear(a, b, bl, cell, GEOM.clearance_m()), (a, b))
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))
        self.assertLess(length, 4.5)

    def test_unreachable_and_bad_waypoints(self) -> None:
        box = [[i, j] for i in range(6, 11) for j in range(-2, 3) if i in (6, 10) or j in (-2, 2)]
        with self.assertRaises(pp.PathError):
            pp.route((0, 0), [[2, 0.125]], box, 0.25, 0.1)       # inside a closed box
        with self.assertRaises(pp.PathError):
            pp.route((0, 0), [[1.5, 0]], [[6, 0]], 0.25, 0.1)    # on the corner of a blocked cell

    def test_plan_reports_errors_and_loops(self) -> None:
        self.assertEqual(pp.plan((0, 0, 0), [], [], 0.25, GEOM)["error"], "no waypoints")
        p = pp.plan((0, 0, 0), [[1.02, 0.01], [1, 1]], [], 0.25, GEOM, loop=True)
        self.assertTrue(p["ok"])
        self.assertEqual(p["waypoints"], [[1.0, 0.0], [1.0, 1.0]])         # snapped to the grid
        self.assertEqual(p["route"][-1], [0, 0])
        self.assertEqual(p["totals"]["legs"], 3)
        self.assertAlmostEqual(p["totals"]["distance_m"], 2 + math.sqrt(2), places=3)


class OdometerTest(unittest.TestCase):
    @staticmethod
    def st(x, y, h=0.0, v=0.0):
        return {"x_mm": x * 1000, "y_mm": y * 1000, "heading_deg": h, "v_left": v, "v_right": v}

    def test_follows_the_robot_by_default(self) -> None:
        o = pp.Odometer()
        o.update(self.st(0.3, 0.1, 20), GEOM.circumference_m, 0.0)
        o.update(self.st(0.5, 0.1, 20), GEOM.circumference_m, 1.0)
        x, y, h = o.pose()
        self.assertAlmostEqual(x, 0.5)
        self.assertAlmostEqual(y, 0.1)
        self.assertAlmostEqual(math.degrees(h), 20)
        self.assertAlmostEqual(o.trip_m, 0.2)

    def test_revolutions_match_distance(self) -> None:
        o = pp.Odometer()
        c = GEOM.circumference_m
        o.update(self.st(0, 0), c, 0.0)
        for k in range(1, 11):                      # 1 s at one revolution per second
            o.update(self.st(c * k / 10, 0, v=c * 1000), c, k / 10)
        self.assertAlmostEqual(o.revs_left, 1.0, places=6)
        self.assertAlmostEqual(o.trip_m, c, places=6)

    def test_scale_and_zero(self) -> None:
        o = pp.Odometer(scale=0.9)
        o.update(self.st(0, 0), None, 0.0)
        o.update(self.st(0.2, 0, 90), None, 0.1)
        self.assertAlmostEqual(o.pose()[0], 0.18)
        o.zero()                                    # here, facing this way, is the origin now
        o.update(self.st(0.2, 0.2, 90), None, 0.2)  # 0.2 m along its heading
        x, y, h = o.pose()
        self.assertAlmostEqual(x, 0.18)
        self.assertAlmostEqual(y, 0.0, places=6)
        self.assertAlmostEqual(h, 0.0)

    def test_reanchors_on_a_restart(self) -> None:
        o = pp.Odometer()
        o.update(self.st(2, 2), None, 0.0)
        o.update(self.st(0, 0), None, 0.1)          # the robot rebooted
        self.assertEqual(o.pose()[:2], (0.0, 0.0))

    def test_calibrated_scale(self) -> None:
        self.assertAlmostEqual(pp.calibrated_scale(1.0, 1.0, 0.8), 0.8)
        self.assertAlmostEqual(pp.calibrated_scale(0.8, 1.0, 1.0), 0.8)
        with self.assertRaises(pp.PathError):
            pp.calibrated_scale(1.0, 1.0, 0)

    def test_imu_forward_acceleration_removes_gravity(self) -> None:
        for sign in (1, -1):                        # either mounting convention
            o = pp.Odometer()
            for _ in range(200):
                o.imu(sign * math.sin(math.radians(10)), 10, True)
            self.assertAlmostEqual(o.accel_fwd, 0.0, places=2)


class PathsStore(unittest.TestCase):
    def test_save_replace_delete(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "paths.json"
            ps = pp.Paths(f)
            a = ps.save({"name": "Square", "cell": 0.25, "waypoints": [[1, 0], [1, 1]], "blocked": [[2, 2]]})
            ps.save({"name": "square", "cell": 0.5, "waypoints": [[2, 0]]})
            self.assertEqual(len(ps.items), 1)
            self.assertEqual(pp.Paths(f).items[0]["waypoints"], [[2.0, 0.0]])
            with self.assertRaises(pp.PathError):
                ps.save({"name": "empty", "waypoints": []})
            self.assertTrue(ps.delete(a["id"]))
            self.assertEqual(pp.Paths(f).items, [])


if __name__ == "__main__":
    unittest.main()
