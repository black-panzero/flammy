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


class Obstacles(unittest.TestCase):
    """Going round blocks: the shortest way, the drawn path against the diversion, and re-planning part-way."""
    CL = GEOM.clearance_m()

    @staticmethod
    def length(pts) -> float:
        return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(pts, pts[1:]))

    def test_route_is_the_shortest_way_round(self) -> None:
        # one square on the line: round its corner, not a grid staircase (the old A* + string-pull gave 2.89 m here)
        pts, _ = pp.route((0, 0), [[2.5, 0]], [[4, 0], [4, -1], [4, 1], [4, 2]], 0.25, self.CL)
        self.assertLess(self.length(pts), 2.74)
        bl = {(4, 0), (4, -1), (4, 1), (4, 2)}
        for a, b in zip(pts, pts[1:]):
            self.assertTrue(pp.segment_clear(a, b, bl, 0.25, self.CL))

    def test_a_long_wall_is_planned_quickly(self) -> None:
        import time
        wall = [[20, j] for j in range(-40, 40)]
        t0 = time.perf_counter()
        pts, _ = pp.route((0, 0), [[4, 0]], wall, 0.1, self.CL)
        self.assertLess(time.perf_counter() - t0, 1.0)
        self.assertLess(self.length(pts), 9.5)

    def test_diversion_leaves_the_line_and_rejoins_it(self) -> None:
        p = pp.plan((0, 0, 0), [[2, 0], [2, 1]], [[3, 0], [3, -1]], 0.25, GEOM, rejoin=True)
        self.assertTrue(p["ok"])
        self.assertEqual(p["true_route"], [[0, 0], [2.0, 0.0], [2.0, 1.0]])
        self.assertEqual(len(p["diversions"]), 1)
        d = p["diversions"][0]
        # both points are on the drawn line, before and after the block (x 0.75 .. 1.0)
        self.assertAlmostEqual(d["from"][1], 0.0, places=3)
        self.assertAlmostEqual(d["to"][1], 0.0, places=3)
        self.assertLess(d["from"][0], 0.75 - self.CL)
        self.assertGreater(d["to"][0], 1.0 + self.CL)
        self.assertLess(d["to"][0], 2.0)
        self.assertGreater(d["extra_m"], 0.0)
        self.assertEqual(d["skipped"], [d["from"], d["to"]])
        flags = [lg["divert"] for lg in p["legs"]]
        self.assertEqual(flags[0], False)                 # on the path up to the leave point
        self.assertEqual(flags[-2:], [False, False])      # back on it, and the second waypoint's leg
        self.assertIn(True, flags)
        self.assertEqual(p["totals"]["diversions"], 1)
        # without `rejoin`: the shortest way from waypoint to waypoint, shorter than leaving and rejoining
        q = pp.plan((0, 0, 0), [[2, 0], [2, 1]], [[3, 0], [3, -1]], 0.25, GEOM)
        self.assertLess(q["totals"]["distance_m"], p["totals"]["distance_m"])
        self.assertEqual(q["diversions"][0]["from"], [0, 0])
        self.assertEqual(q["diversions"][0]["to"], [2.0, 0.0])

    def test_no_blocks_no_diversion(self) -> None:
        p = pp.plan((0, 0, 0), [[1, 0], [1, 1]], [], 0.25, GEOM, rejoin=True)
        self.assertEqual(p["diversions"], [])
        self.assertTrue(all(not lg["divert"] for lg in p["legs"]))

    def test_replan_part_way(self) -> None:
        # waypoint 1 reached, the robot stands on the way to waypoint 2 of a looped path that started at (0, 0)
        p = pp.plan((1.0, 0.4, math.pi / 2), [[1, 1]], [], 0.25, GEOM, loop=True, first=1, home=[0, 0])
        self.assertTrue(p["ok"])
        self.assertEqual([lg["waypoint"] for lg in p["legs"]], [2, None])
        self.assertEqual(p["route"][-1], [0.0, 0.0])
        # only the way home is left
        p = pp.plan((1.0, 1.0, 0), [], [], 0.25, GEOM, loop=True, first=2, home=[0, 0])
        self.assertTrue(p["ok"])
        self.assertEqual(p["totals"]["legs"], 1)
        # the error names the waypoint by its number on the map
        p = pp.plan((0, 0, 0), [[1.5, 0]], [[6, 0]], 0.25, GEOM, first=3)
        self.assertIn("waypoint 4", p["warnings"][0])

    def test_block_against_a_waypoint_does_not_break_the_route(self) -> None:
        # the layout that gave "waypoint 1 is too close to a blocked cell" and no route at all (2026-12-06)
        wps = [[-0.75, 0.25], [-0.75, 0.75], [0.25, 0.75], [-1.0, -0.25], [0, -0.75]]
        blocks = [[-3, 0], [-3, -2]]                 # the first one has waypoint 1 on its corner
        bl = {(c[0], c[1]) for c in blocks}
        for rejoin in (True, False):
            p = pp.plan((0, 0, 0), wps, blocks, 0.25, GEOM, rejoin=rejoin)
            self.assertTrue(p["ok"], p["error"])
            self.assertEqual([a["waypoint"] for a in p["adjusted"]], [1])
            self.assertAlmostEqual(p["adjusted"][0]["off_m"], 0.25)
            self.assertIn("waypoint 1 is blocked", p["warnings"][0])
            self.assertEqual(p["skipped_waypoints"], [])
            self.assertEqual(p["true_route"][1], [-0.75, 0.25])           # the drawn path still shows the waypoint
            self.assertEqual([lg["waypoint"] for lg in p["legs"] if lg["waypoint"]], [1, 2, 3, 4, 5])
            at = p["adjusted"][0]["at"]
            self.assertIn(at, [lg["to"] for lg in p["legs"] if lg["waypoint"] == 1])
            r = [tuple(q) for q in p["route"]]
            for a, b in zip(r, r[1:]):
                self.assertTrue(pp.segment_clear(a, b, bl, 0.25, self.CL - 0.002), (rejoin, a, b))
        # route() itself stays strict unless it is given somewhere to write what it did
        with self.assertRaises(pp.PathError):
            pp.route((0, 0), wps, blocks, 0.25, self.CL)

    def test_blocks_on_the_last_waypoint_the_robot_and_a_sealed_waypoint(self) -> None:
        # last waypoint covered: the route ends beside it, and that diversion does not claim to rejoin the path
        p = pp.plan((0, 0, 0), [[1.5, 0]], [[3, 0], [4, 0], [5, 0], [6, 0]], 0.25, GEOM, rejoin=True)
        self.assertTrue(p["ok"], p["error"])
        self.assertEqual(p["adjusted"][0]["at"], [1.5, -0.25])
        self.assertFalse(p["diversions"][-1]["rejoins"])
        # covered from both sides of the line: it stops short on the line, no diversion
        p = pp.plan((0, 0, 0), [[1.5, 0]], [[5, -1], [5, 0], [6, -1], [6, 0]], 0.25, GEOM, rejoin=True)
        self.assertEqual((p["adjusted"][0]["at"], p["diversions"]), ([1.0, 0.0], []))
        # a block painted over the robot: it drives out of it
        p = pp.plan((0.1, 0.1, 0), [[1.5, 0]], [[0, 0]], 0.25, GEOM, rejoin=True)
        self.assertTrue(p["ok"], p["error"])
        # a waypoint walled in: left out, the others are still driven
        box = [[i, j] for i in range(6, 11) for j in range(-2, 3) if i in (6, 10) or j in (-2, 2)]
        p = pp.plan((0, 0, 0), [[2, 0.125], [0, 1]], box, 0.25, GEOM)
        self.assertTrue(p["ok"], p["error"])
        self.assertEqual(p["skipped_waypoints"], [1])
        self.assertEqual([lg["waypoint"] for lg in p["legs"] if lg["waypoint"]], [2])
        # nothing reachable at all: an error that says why
        p = pp.plan((0, 0, 0), [[2, 0.125]], box, 0.25, GEOM)
        self.assertFalse(p["ok"])
        self.assertIn("no waypoint can be reached", p["error"])

    def test_box_cells(self) -> None:
        self.assertEqual(pp.box_cells([{"x": 0.6, "y": 0.1, "w": 0.2, "h": 0.2}], 0.25), {(2, 0)})
        self.assertEqual(pp.box_cells([{"x": 0.5, "y": 0.0, "w": 0.3, "h": 0.1}], 0.25), {(1, -1), (2, -1), (1, 0), (2, 0)})
        self.assertEqual(pp.box_cells([{"x": "?"}, {"y": 1}], 0.25), set())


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
