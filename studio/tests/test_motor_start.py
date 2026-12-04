"""Motor start test (server._motor_start_loop): raises deadband_dc with one wheel on a small command until the gyro
sees the robot move, and sets deadband_dc a little under the lowest start duty. Run here against a stand-in robot
whose wheels do nothing below a start duty (as measured on Flamy 3: 0.60-0.65)."""
import asyncio
import types
import unittest
from unittest import mock

from perceptx_studio import server as S

PID, TRACK = 25, 16


class FakeRobot:
    """Enough of Studio for the loop. start = {"duty_l": (forward, back), "duty_r": (...)}; None = never moves."""

    def __init__(self, start, was=0.2):
        self.start, self.db = start, was
        self.link = types.SimpleNamespace(params={PID: was, TRACK: 149.0}, drive=self.drive, stop_drive=self.stop)
        self.schema = None
        self.last_state = {"state_name": "wheels_test", "pitch_deg": -26.0, "yaw_rate_dps": 0.1}
        self.last_telem = {"actuators": {"duty_l": 0.0, "duty_r": 0.0}}
        self.logs, self.msgs, self.sets, self._tilt_task = [], [], [], object()
        self.logbuf = types.SimpleNamespace(add=lambda lvl, text, src: self.logs.append((lvl, text)))
        self.armed = True

    def robot_param_set(self, pid, value):
        assert pid == PID
        self.db = value
        self.sets.append(value)

    def drive(self, v, w):
        dv = w * 0.001 * 149.0 * 0.5                          # firmware wheels test: left = v - dv, right = v + dv
        moving = False
        for key, cmd in (("duty_l", v - dv), ("duty_r", v + dv)):
            c = min(abs(cmd) / 1291.0, 1.0)
            duty = (self.db * min(c / 0.06, 1.0) + (1 - self.db) * c) * (1 if cmd >= 0 else -1)
            self.last_telem["actuators"][key] = duty
            s = self.start[key][0 if cmd >= 0 else 1]
            moving |= c > 0 and s is not None and abs(duty) >= s
        self.last_state = dict(self.last_state, yaw_rate_dps=15.0 if moving else 0.1)

    def stop(self):
        self.drive(0.0, 0.0)

    def broadcast(self, m):
        self.msgs.append(m)

    def robot_arm(self, on):
        self.armed = on

    def robot_mode(self, mode):
        self.mode = mode


def run(robot):
    resolve = lambda key, schema: {"deadband_dc": PID, "track_mm": TRACK}[key]
    clock = [0.0]                                             # a clock the sleeps advance: the test does not wait

    async def sleep(sec):
        clock[0] += sec

    with mock.patch.object(S.registry, "resolve_param", resolve), mock.patch.object(S.asyncio, "sleep", sleep), \
            mock.patch.object(S.time, "monotonic", lambda: clock[0]):
        asyncio.run(S.Studio._motor_start_loop(robot))
    return robot


class MotorStartTest(unittest.TestCase):
    def test_finds_each_wheels_start_duty_and_sets_the_deadband_under_it(self):
        r = run(FakeRobot({"duty_l": (0.62, 0.60), "duty_r": (0.65, 0.63)}))
        end = r.msgs[-1]
        self.assertEqual(end["step"], 0)
        got = list(end["start"].values())
        for g, want in zip(got, (0.62, 0.60, 0.65, 0.63)):
            self.assertAlmostEqual(g, want, delta=0.03)
        self.assertAlmostEqual(end["deadband"], 0.93 * 0.60, delta=0.03)
        self.assertEqual(r.db, end["deadband"])               # set on the robot (RAM)
        self.assertEqual(end["was"], 0.2)
        self.assertFalse(r.armed)
        self.assertEqual(r.mode, "balance")
        self.assertIsNone(r._tilt_task)

    def test_a_wheel_that_never_moves_leaves_the_setting_alone(self):
        r = run(FakeRobot({"duty_l": (0.62, 0.60), "duty_r": (None, 0.63)}))
        end = r.msgs[-1]
        self.assertIsNone(end["deadband"])
        self.assertEqual(r.db, 0.2)
        self.assertTrue(any(lvl == "warn" for lvl, _ in r.logs))
        self.assertFalse(r.armed)

    def test_leaving_the_wheels_test_stops_it_and_restores(self):
        r = FakeRobot({"duty_l": (0.62, 0.60), "duty_r": (0.65, 0.63)})
        r.last_state["state_name"] = "idle"
        run(r)
        self.assertEqual(r.db, 0.2)
        self.assertIsNone(r.msgs[-1]["deadband"])


if __name__ == "__main__":
    unittest.main()
