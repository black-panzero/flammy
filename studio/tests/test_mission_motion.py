"""The Studio planner's turn / drive loops against a robot seen through a slow link, and the odometer's
standing gate for robots without wheel sensing (recordings of the real Flamy 3, 2026-12-05 / 06)."""
import asyncio
import collections
import math
import unittest
from unittest import mock

from perceptx_studio import missions, pathplan as pp


class LaggyRobot:
    """Unicycle. Commands land `delay` s late, the yaw rate follows with a lag, telemetry is `delay` s old."""

    def __init__(self, delay: float = 0.2, tau: float = 0.15, wander_dps: float = 0.0) -> None:
        self.x = self.y = self.h = self.v = self.w = 0.0
        self.delay, self.tau, self.wander = delay, tau, math.radians(wander_dps)
        self.t = 0.0
        self.cmds: collections.deque = collections.deque()
        self.hist: collections.deque = collections.deque()
        self.cv = self.cw = 0.0
        self.h_max = self.h_min = 0.0

    def step(self, dt: float) -> None:
        self.t += dt
        while self.cmds and self.cmds[0][0] <= self.t:
            _, self.cv, self.cw = self.cmds.popleft()
        a = min(1.0, dt / self.tau)
        self.v += (self.cv - self.v) * a
        self.w += (self.cw - self.w) * a
        self.h += (self.w + self.wander) * dt
        self.x += self.v * math.cos(self.h) * dt
        self.y += self.v * math.sin(self.h) * dt
        self.h_max, self.h_min = max(self.h_max, self.h), min(self.h_min, self.h)
        self.hist.append((self.t, self.x, self.y, self.h, self.w))
        while len(self.hist) > 2 and self.hist[1][0] <= self.t - self.delay:
            self.hist.popleft()

    # RobotIO
    def latest_state(self):
        _, x, y, h, w = self.hist[0] if self.hist else (0, 0, 0, 0, 0)
        return {"x_mm": x * 1000, "y_mm": y * 1000, "heading_deg": math.degrees(missions.wrap(h)),
                "yaw_rate_dps": math.degrees(w), "state_name": "balancing"}

    def mission_drive(self, v: float, w: float) -> None:
        self.cmds.append((self.t + self.delay, v, w))

    def mission_arm_balance(self) -> None:
        pass

    def mission_latency(self) -> float:
        return 2 * self.delay          # telemetry age + command transit


class MotionTest(unittest.IsolatedAsyncioTestCase):
    async def run_steps(self, robot: LaggyRobot, coro_fn) -> missions.Mission:
        m = missions.Mission("m1", "test", robot, None, lambda msg: None)
        real_sleep = asyncio.sleep

        async def fast_sleep(dt):          # simulated time: the loops run as fast as the CPU allows
            n = max(1, int(round(dt / 0.01)))
            for _ in range(n):
                robot.step(dt / n)
            await real_sleep(0)

        robot.step(0.01)
        with mock.patch.object(missions.asyncio, "sleep", fast_sleep):
            await coro_fn(m)
        return m

    async def test_turn_does_not_overshoot_over_a_slow_link(self) -> None:
        for delay in (0.05, 0.2, 0.35):
            r = LaggyRobot(delay=delay)
            await self.run_steps(r, lambda m: m._turn_by(math.radians(171)))
            self.assertAlmostEqual(math.degrees(r.h), 171, delta=4, msg=f"delay {delay}")
            self.assertLess(math.degrees(r.h_max), 171 + 6, f"overshoot with delay {delay}")

    async def test_turn_right_and_small_turns(self) -> None:
        for a in (-90, 20, -8):
            r = LaggyRobot(delay=0.2)
            await self.run_steps(r, lambda m: m._turn_by(math.radians(a)))
            self.assertAlmostEqual(math.degrees(r.h), a, delta=4, msg=str(a))

    async def test_heading_is_held_against_a_wandering_body(self) -> None:
        r = LaggyRobot(delay=0.2, wander_dps=4.0)          # the body creeps round by itself, as the real one does
        await self.run_steps(r, lambda m: m._turn_by(math.radians(90)))
        self.assertAlmostEqual(math.degrees(r.h), 90, delta=5)

    async def test_leg_steers_at_its_target(self) -> None:
        r = LaggyRobot(delay=0.2)
        r.h = math.radians(12)                               # starts 12 degrees off the line to the target

        async def go(m):
            await m._drive_to(1.0, 0.0)

        await self.run_steps(r, go)
        self.assertAlmostEqual(r.x, 1.0, delta=0.06)
        self.assertAlmostEqual(r.y, 0.0, delta=0.06)        # heading-only hold would end 0.2 m to the side


class StandingGate(unittest.TestCase):
    """No wheel sensing: the reported speed is the motor command, busy all the time on a balancer."""
    C = math.pi * 0.1

    def feed(self, o, samples, measured=False):
        t, x = 0.0, 0.0
        o.update({"x_mm": 0, "y_mm": 0, "heading_deg": 0, "v_left": 0, "v_right": 0}, self.C, t, measured)
        for v, cmd_v, cmd_w in samples:
            t += 0.02
            x += v * 0.02
            o.update({"x_mm": x, "y_mm": 0, "heading_deg": 0, "v_left": v, "v_right": v, "cmd_v": cmd_v, "cmd_w": cmd_w},
                     self.C, t, measured)
        return x / 1000

    def test_standing_balance_is_not_travel(self) -> None:
        o = pp.Odometer()
        swing = [(200 * math.sin(i * 0.02 * 2 * math.pi * 1.5) + 40, 0, 0) for i in range(1500)]   # 30 s, with a bias
        raw = self.feed(o, swing)
        self.assertGreater(raw, 1.0)                       # the robot's own odometry walked over a metre
        self.assertEqual(o.trip_m, 0.0)
        self.assertEqual(o.pose()[:2], (0.0, 0.0))
        self.assertTrue(o.message(pp.Geometry(0.1, 0.149), False)["holding"])

    def test_commanded_drive_counts_only_in_its_direction(self) -> None:
        o = pp.Odometer()
        self.feed(o, [(300, 200, 0)] * 50 + [(-150, 200, 0)] * 20 + [(300, 200, 0)] * 50)
        self.assertAlmostEqual(o.pose()[0], 0.6, places=2)   # 2 s at 0.3 m/s; the 0.4 s of back-correction is ignored
        self.assertAlmostEqual(o.revs_left, 0.6 / self.C, places=1)

    def test_turning_on_the_spot_is_not_travel(self) -> None:
        o = pp.Odometer()
        self.feed(o, [(120, 0, 800)] * 100)
        self.assertEqual(o.pose()[:2], (0.0, 0.0))

    def test_a_lurch_without_a_command_is_seen(self) -> None:
        o = pp.Odometer()
        self.feed(o, [(900, 0, 0)] * 60)
        self.assertGreater(o.pose()[0], 0.5)

    def test_measured_robots_are_untouched(self) -> None:
        o = pp.Odometer()
        raw = self.feed(o, [(150, 0, 0)] * 100, measured=True)
        self.assertAlmostEqual(o.pose()[0], raw, places=6)


if __name__ == "__main__":
    unittest.main()


class Reroute(unittest.IsolatedAsyncioTestCase):
    """A block appears on the route while the robot drives it: it stops, goes round, and still reaches the waypoints."""
    GEOM = pp.Geometry(0.065, 0.15)

    async def drive(self, blocks_at: dict, waypoints, loop=False, rejoin=True):
        r = LaggyRobot(delay=0.1)
        sent = []
        m = missions.Mission("m1", "path", r, None, sent.append)
        m.plan_path(pp.plan((0, 0, 0), waypoints, [], 0.25, self.GEOM, loop=loop, rejoin=rejoin))
        real_sleep = asyncio.sleep
        pending = dict(blocks_at)
        track = []

        async def fast_sleep(dt):
            n = max(1, int(round(dt / 0.01)))
            for _ in range(n):
                r.step(dt / n)
            track.append((r.x, r.y))
            for x_at in sorted(pending):
                if r.x >= x_at:
                    m.set_blocked(pending.pop(x_at))
            await real_sleep(0)

        async def inline(fn, *a):            # asyncio.to_thread, without leaving the simulated clock
            return fn(*a)

        r.step(0.01)
        with mock.patch.object(missions.asyncio, "sleep", fast_sleep), mock.patch.object(missions.asyncio, "to_thread", inline):
            await m.run()
        return r, m, track

    async def test_block_dropped_ahead_is_driven_round(self) -> None:
        block = [[6, -1], [6, 0]]                                # x 1.5 .. 1.75 across the line y = 0
        r, m, track = await self.drive({0.5: block}, [[3, 0]])
        self.assertEqual(m.status, "done", m.report)
        self.assertAlmostEqual(r.x, 3.0, delta=0.08)
        self.assertAlmostEqual(r.y, 0.0, delta=0.08)
        self.assertEqual(m.path["reroutes"], 1)
        # it never came closer to the block than its own half width
        for x, y in track:
            dx, dy = max(1.5 - x, 0, x - 1.75), max(-0.25 - y, 0, y - 0.25)
            self.assertGreater(math.hypot(dx, dy), 0.075, (x, y))
        # the map can tell the drawn path from the diversion, and where the two part and meet
        self.assertEqual(m.path["true_route"], [[0, 0], [3.0, 0.0]])
        self.assertEqual(len(m.path["diversions"]), 1)
        d = m.path["diversions"][0]
        self.assertAlmostEqual(d["from"][1], 0.0, delta=0.03)
        self.assertAlmostEqual(d["to"][1], 0.0, delta=0.03)
        self.assertLess(d["from"][0], 1.4)
        self.assertGreater(d["to"][0], 1.85)
        self.assertTrue(m.path["legs"][0]["stopped"])
        self.assertEqual([lg["n"] for lg in m.path["legs"]], list(range(1, len(m.path["legs"]) + 1)))
        self.assertEqual(len(m.steps), len(m.path["legs"]) + 1)
        self.assertTrue(all(s["status"] == "done" for s in m.steps))
        self.assertEqual(m.path["legs"][-1]["waypoint"], 1)

    async def test_block_off_the_route_does_not_stop_the_robot(self) -> None:
        r, m, _ = await self.drive({0.5: [[6, 4]]}, [[3, 0]])
        self.assertEqual(m.status, "done")
        self.assertEqual(m.path["reroutes"], 0)
        self.assertEqual(m.path["blocked"], [[6, 4]])
        self.assertEqual(len(m.path["legs"]), 1)

    async def test_block_removed_gives_the_short_way_back(self) -> None:
        wall = [[6, j] for j in range(-3, 3)]
        r = LaggyRobot(delay=0.1)
        m = missions.Mission("m1", "path", r, None, lambda msg: None)
        m.plan_path(pp.plan((0, 0, 0), [[3, 0]], wall, 0.25, self.GEOM))
        long_way = m.path["totals"]["distance_m"]
        m.status = "running"
        self.assertTrue(m.set_blocked([]))                       # the wall went away before the first leg
        self.assertFalse(m.set_blocked([]))                      # nothing changed
        self.assertGreater(long_way, 3.3)

    async def test_obstacle_on_the_waypoint_ahead_ends_beside_it(self) -> None:
        r, m, _ = await self.drive({0.5: [[11, -1], [11, 0], [12, -1], [12, 0]]}, [[3, 0]])   # x 2.75 .. 3.25 on the waypoint
        self.assertEqual(m.status, "done", m.report)
        self.assertEqual(m.path["reroutes"], 1)
        self.assertEqual(m.path["adjusted"][0]["waypoint"], 1)
        at = m.path["adjusted"][0]["at"]
        self.assertAlmostEqual(r.x, at[0], delta=0.08)
        self.assertAlmostEqual(r.y, at[1], delta=0.08)
        self.assertLess(math.hypot(r.x - 3.0, r.y), 0.6)

    async def test_no_way_through_waits_then_gives_up(self) -> None:
        box = [[i, j] for i in range(9, 15) for j in range(-3, 3) if i in (9, 14) or j in (-3, 2)]   # round the waypoint
        with mock.patch.object(missions, "BLOCKED_WAIT_S", 0.0):
            r, m, _ = await self.drive({0.5: box}, [[3, 0]])
        self.assertEqual(m.status, "failed")
        self.assertIn("blocked", m.report["text"])
        self.assertLess(r.x, 2.2)
