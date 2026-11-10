"""Training arena (perceptx_studio.arena): scene + frames in the arena_view.js format, skills, errors."""
import threading
import time
import unittest

from perceptx_studio.arena import Arena


class ArenaTest(unittest.TestCase):
    def setUp(self):
        self.msgs = []
        self.lock = threading.Lock()

        def emit(m):
            with self.lock:
                self.msgs.append(m)
        self.arena = Arena(emit, "flamy")
        self.arena.realtime = False
        self.arena.max_episodes = 1

    def tearDown(self):
        self.arena.shutdown()

    def wait_done(self, timeout=60.0):
        t0 = time.time()
        while self.arena.running and time.time() - t0 < timeout:
            time.sleep(0.05)
        self.assertFalse(self.arena.running)

    def of(self, t):
        with self.lock:
            return [m for m in self.msgs if m.get("type") == t]

    def test_episode_stream_format(self):
        self.assertTrue(Arena.handles({"type": "arena"}))
        self.arena.handle({"type": "arena", "action": "start", "scenario": "turn_left", "terrain": "rough", "speed": 2})
        self.wait_done()
        scene = self.of("arena_scene")[0]["terrain"]
        self.assertEqual(scene["kind"], "rough")
        self.assertEqual(len(scene["hfield"]["data"]), scene["hfield"]["nrow"] * scene["hfield"]["ncol"])
        frames = self.of("arena_frame")
        self.assertGreater(len(frames), 30)
        f = frames[0]
        for k in ("t", "terrain", "bodies", "joints", "reward", "episode", "phase"):
            self.assertIn(k, f)
        self.assertEqual(len(f["bodies"]["base"]["p"]), 3)
        self.assertEqual(len(f["bodies"]["base"]["q"]), 4)
        self.assertIn("stand_joint", f["joints"])
        self.assertIn("success", frames[-1])
        ts = [x["t"] for x in frames]
        self.assertTrue(all(b - a <= 0.05 for a, b in zip(ts, ts[1:])))      # <= 30 Hz of sim time, in order
        st = self.of("arena")
        self.assertTrue(st[0]["running"])
        self.assertFalse(st[-1]["running"])

    def test_stop_and_speed(self):
        self.arena.max_episodes = None
        self.arena.realtime = True
        self.arena.handle({"type": "arena", "action": "start", "scenario": "balance", "terrain": "flat", "speed": 4})
        time.sleep(0.5)
        self.arena.handle({"type": "arena", "action": "speed", "speed": 9})
        self.assertEqual(self.arena.speed, 4.0)
        self.arena.handle({"type": "arena", "action": "stop"})
        self.assertFalse(self.arena.running)
        self.assertEqual(self.of("arena")[-1]["status"], "stopped")

    def test_errors(self):
        self.arena.handle({"type": "arena", "action": "start", "scenario": "turn_left", "terrain": "lava"})
        self.assertIn("lava", self.of("arena")[-1]["error"])
        self.arena.handle({"type": "arena", "action": "start", "scenario": "nope", "terrain": "flat"})
        self.wait_done()
        self.assertIn("nope", self.of("arena")[-1]["error"] or "")
        out = self.arena.handle({"type": "skill_promote", "job": "no-such-job", "name": "turn_left"})
        self.assertEqual(out[0]["level"], "error")
        self.assertEqual(out[1]["type"], "skills")
        other = Arena(lambda m: None, "rover")
        self.assertIn("error", other.skills_message())

    def test_skills_list(self):
        sk = self.arena.handle({"type": "skills"})[0]
        self.assertEqual(sk["type"], "skills")
        names = {e["name"] for e in sk["installed"]} | {e["name"] for e in sk["builtin"]}
        self.assertTrue({"balance", "get_up", "rest_down", "turn_left", "turn_right"} <= names)


if __name__ == "__main__":
    unittest.main()
