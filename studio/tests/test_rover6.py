"""Rover 6 package (robots/rover6): it shows up as a workspace with no Studio change, its descriptor carries the
moves / skills / Face orientation, its URDF names the manifest joints, and the sim speaks FWP1 (drive with
Ackermann steering, moves via SKILL, setup skills)."""
import struct
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from perceptx_studio import protocol as P
from perceptx_studio import registry
from perceptx_studio.server import REPO_ROOT
from perceptx_studio.sims import import_package_file
from perceptx_studio.workspace import discover

PKG = REPO_ROOT / "robots" / "rover6"


class Rover6WorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.ws = discover(REPO_ROOT, Path(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_registered_and_descriptor(self):
        ids = [r["id"] for r in registry.load_robots(REPO_ROOT / "robots")]
        self.assertIn("rover6", ids)
        d = self.ws["rover6"].descriptor("offline", (True, None))
        self.assertEqual(d["joints"][:2], ["left_rocker", "right_rocker"])
        self.assertEqual(len(d["joints"]), 8)
        self.assertEqual({m["name"] for m in d["moves"]} >= {"hello", "nod_yes", "spin"}, True)
        self.assertEqual(len(d["moves"]), 10)
        self.assertIn("moves", d["live"]["controls"])
        self.assertTrue(d["live"]["instrument_url"].endswith("/robots/rover6/ui/instrument.js"))
        self.assertEqual(d["face"]["orientation"], "landscape")
        self.assertEqual({j["kind"] for j in d["training"]["jobs"]}, {"eval", "terrain_sweep"})
        self.assertTrue(d["hardware"]["urdf_url"].endswith("rover6.urdf"))

    def test_urdf_joints_match_manifest(self):
        root = ET.parse(PKG / "urdf" / "rover6.urdf").getroot()
        names = {j.get("name"): j.get("type") for j in root.iter("joint")}
        d = self.ws["rover6"].descriptor("offline", (True, None))
        for j in d["joints"]:
            self.assertEqual(names.get(j), "revolute", j)
        self.assertEqual(sum(1 for t in names.values() if t == "continuous"), 6)


class Rover6SimTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mod = import_package_file("rover6", "sim/rover6_sim.py")

    def test_drive_spin_and_move(self):
        s = self.mod.Rover6Sim()
        s.start_driving()
        self.assertEqual(s.fsm, self.mod.S_ACTIVE)
        for _ in range(60):                                  # turn in place: corners at about +-42.6 deg
            s.handle(P.DRIVE, P.drive(0, 1000, 300), P.SRC_STUDIO)
            s.step(0.02)
        q = dict(zip(s.joint_names, s.joints()))
        self.assertAlmostEqual(abs(q["left_front_steer"]), 0.703, delta=0.05)
        self.assertGreater(s.ground_truth()["yaw_rate"], 0.8)
        for _ in range(40):                                  # stop, then a move
            s.handle(P.DRIVE, P.drive(0, 0, 300), P.SRC_STUDIO)
            s.step(0.02)
        out = s.handle(P.SKILL, struct.pack("<BBh", 33, 1, 0), P.SRC_STUDIO)
        self.assertEqual(out[0][1][-1], 0)                   # ACK ok
        for _ in range(150):
            s.sup.last_rx[P.SRC_STUDIO] = s._now_ms()
            s.step(0.02)
        logs = [t for _, t in s.drain_logs()]
        self.assertIn("move nod_yes start", logs)
        self.assertIn("move nod_yes done", logs)
        self.assertEqual(s.fsm, self.mod.S_ACTIVE)

    def test_setup_skill_steer_check(self):
        s = self.mod.Rover6Sim()
        s.handle(P.HELLO, P.hello(P.SRC_STUDIO, "t"), P.SRC_STUDIO)
        s.handle(P.SKILL, struct.pack("<BBh", 67, 1, 40), P.SRC_STUDIO)
        for _ in range(150):
            s.step(0.02)
        logs = [t for _, t in s.drain_logs()]
        self.assertTrue(any(t.startswith("skill steer_check done PASS") for t in logs), logs)


if __name__ == "__main__":
    unittest.main()
