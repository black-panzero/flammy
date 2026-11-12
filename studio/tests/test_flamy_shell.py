"""The shell Flamys (robots/flamy_shell, robots/flamy_shell_mag): the covered TT-motor body with a locked phone
holder or a MagSafe puck.  Two workspaces on one firmware profile; the kickstand is a parking tail."""
import json
import re
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from perceptx_studio import protocol as P
from perceptx_studio import registry, workspace
from perceptx_studio.sims import import_package_file, load_sim, sim_status

REPO_ROOT = Path(__file__).resolve().parents[2]
IDS = ("flamy_shell", "flamy_shell_mag")
S_IDLE, S_BALANCING, S_FALLEN, S_RESTING = 1, 3, 4, 10


def run(sim, seconds, check=None):
    for i in range(int(seconds / 0.01)):
        if i % 10 == 0:
            sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
        sim.step(0.01)
        if check:
            check()


class ShellWorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.ws = workspace.discover(REPO_ROOT, Path(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_two_packages_differ_only_in_the_phone_mount(self):
        a, b = (self.ws[i].descriptor("offline", sim_status(i, REPO_ROOT)) for i in IDS)
        for d, rid in ((a, IDS[0]), (b, IDS[1])):
            self.assertEqual(d["kind"], "two_wheel_balancer")
            self.assertTrue(d["sim"]["available"], d["sim"]["error"])
            self.assertEqual(d["hardware"]["urdf_url"], f"/robots/{rid}/urdf/{rid}.urdf")
            self.assertTrue(d["hardware"]["renders"])
            self.assertEqual(d["physical"]["wheel_diameter"], 100)
            self.assertEqual({j["kind"] for j in d["training"]["jobs"]}, {"lqr", "eval"})
            fw = self.ws[rid].firmware()
            self.assertTrue(fw["project_exists"])
            self.assertEqual(fw["envs"], [f"{rid}_esp32s3", f"{rid}_esp32dev"])
            ini = (REPO_ROOT / "robots" / rid / "firmware" / "platformio.ini").read_text()
            self.assertIn("-DFLAMY_ROBOT_SHELL", ini)
            self.assertNotIn("-DFLAMY_ROBOT_DC", ini)
        self.assertNotEqual(a["name"], b["name"])
        self.assertEqual(a["physical"]["track"], b["physical"]["track"])
        ma = registry.load_robots(REPO_ROOT / "robots")
        mass = {r["id"]: r["mass_properties"]["total_mass_kg"] for r in ma if r["id"] in IDS}
        self.assertLess(mass["flamy_shell_mag"], mass["flamy_shell"])          # no cradle and cap

    def test_models_have_the_tail_about_x(self):
        for rid in IDS:
            root = ET.parse(REPO_ROOT / "robots" / rid / "mjcf" / "flamy.xml").getroot()
            j = {e.get("name"): e for e in root.iter("joint")}
            self.assertEqual(j["stand_joint"].get("axis"), "1 0 0")
            self.assertEqual([e.get("name") for e in root.iter("joint")][:5],
                             ["left_wheel_joint", "right_wheel_joint", "stand_joint", "neck_pan_joint", "neck_tilt_joint"])
            for mesh in ("base_link", "wheel", "tail", "neck_pan", "neck_tilt"):
                self.assertTrue((REPO_ROOT / "robots" / rid / "meshes" / f"{mesh}.stl").is_file(), mesh)

    def test_defaults_in_three_places(self):
        want = [json.loads((REPO_ROOT / f"robots/{i}/params/{i}_defaults.json").read_text())["params"] for i in IDS]
        self.assertEqual(want[0], want[1], "one firmware profile serves both robots")
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        for rid in IDS:
            got = {p["name"]: p["default"] for p in registry.params_schema(robots[rid])}
            for name, value in want[0].items():
                self.assertAlmostEqual(got[name], value, places=4, msg=name)
        src = (REPO_ROOT / "robots/flamy/firmware/lib/params/src/param_table.cpp").read_text()
        block = src[src.index("SHELL-BEGIN"):src.index("SHELL-END")]
        fw = {P.PARAMS[int(i)][0]: float(v) for i, v in re.findall(r"\{(\d+),\s*([-\d.]+)f\}", block)}
        self.assertEqual(set(fw), set(want[0]))
        for name, value in want[0].items():
            self.assertAlmostEqual(fw[name], value, places=4, msg=name)

    def test_firmware_tail_numbers_match_the_model(self):
        cfg = (REPO_ROOT / "robots/flamy/firmware/src/flamy_config.h").read_text()
        blk = cfg[cfg.index("#if defined(FLAMY_ROBOT_SHELL)"):cfg.index("// --- rear kickstand geometry")]
        num = {k: float(v) for k, v in re.findall(r"#define (\w+) (-?[\d.]+)f", blk)}
        g = load_sim("flamy_shell", REPO_ROOT)().geom
        self.assertAlmostEqual(num["STAND_PIVOT_X_M"], g.pivot_x, places=4)
        self.assertAlmostEqual(num["STAND_PIVOT_Z_M"], g.pivot_z, places=4)
        self.assertAlmostEqual(num["STAND_LEG_M"], g.leg, places=4)
        self.assertAlmostEqual(num["STAND_FOOT_R_M"], g.foot_r, places=4)
        self.assertAlmostEqual(num["STAND_WHEEL_R_M"], g.wheel_r, places=4)
        self.assertAlmostEqual(num["STAND_TAIL_DOWN_RAD"], g.q_down, places=3)
        self.assertAlmostEqual(num["DC_V_FULL_MM_S"], 200 / 60 * 7.4 / 6 * 3.14159265 * 100, delta=1.0)


class ShellSimTest(unittest.TestCase):
    def test_balance_park_and_stand_up(self):
        SR = import_package_file("flamy", "sim/skill_runtime.py")
        for rid in IDS:
            sim = load_sim(rid, REPO_ROOT)()
            self.assertEqual(sim.robot_id, rid)
            self.assertEqual(sim.p("wheel_diameter_mm"), 100)
            self.assertEqual(sim.geom.kind, SR.TAIL)
            park = sim.geom.park_pitch_deg()
            self.assertTrue(-8.0 < park < -5.0, park)
            sim.start_balancing(P.SRC_STUDIO)

            def upright():
                self.assertEqual(sim.fsm, S_BALANCING, f"{rid} fell at {sim.time:.2f} s")
                self.assertLess(abs(sim.ground_truth()["pitch_deg"]), 8.0)
            run(sim, 3.0, upright)
            sim.push(1.0, 0.2)
            run(sim, 3.0, upright)
            x0 = sim.ground_truth()["x"]
            sim.handle(P.ARM, P.arm(0), P.SRC_STUDIO)                  # disarm: tail down, lean back onto it
            run(sim, 5.0)
            self.assertEqual(sim.fsm, S_RESTING)
            self.assertAlmostEqual(sim.ground_truth()["pitch_deg"], park, delta=1.0)
            self.assertGreater(sim.stand_deg(), 175.0)
            run(sim, 2.0)                                              # motors off: it stays there
            self.assertAlmostEqual(sim.ground_truth()["pitch_deg"], park, delta=1.0)
            self.assertLess(abs(sim.ground_truth()["x"] - x0), 0.15)
            sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                  # arm: wheels stand it up, tail stows
            run(sim, 5.0)
            self.assertEqual(sim.fsm, S_BALANCING)
            self.assertLess(sim.stand_deg(), 5.0)
            run(sim, 2.0, upright)

    def test_parked_after_a_power_cycle_gets_up(self):
        sim = load_sim("flamy_shell", REPO_ROOT)()
        sim.place_resting()
        sim.sup.enter(S_IDLE)                                          # as after a reboot: IDLE, leaning on the tail
        run(sim, 0.5)
        self.assertEqual(sim.fsm, S_IDLE)
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)
        run(sim, 5.0)
        self.assertEqual(sim.fsm, S_BALANCING)

    def test_a_backward_fall_is_not_caught_and_the_tail_stays_up(self):
        sim = load_sim("flamy_shell", REPO_ROOT)()
        sim.start_balancing(P.SRC_STUDIO)
        run(sim, 2.0)
        sim.push(-25.0, 0.3)
        worst = 0.0
        for _ in range(60):
            run(sim, 0.1)
            worst = max(worst, sim.stand_deg())
        self.assertEqual(sim.fsm, S_FALLEN)
        self.assertLess(worst, 10.0, "the tail must not swing into the floor under a fallen robot")
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                      # it cannot get up by itself: it says so
        run(sim, 12.0)
        self.assertEqual(sim.fsm, S_FALLEN)


if __name__ == "__main__":
    unittest.main()
