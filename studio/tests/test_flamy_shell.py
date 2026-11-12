"""The shell Flamys (robots/flamy_shell, robots/flamy_shell_mag): the covered TT-motor body with a locked phone
holder or a MagSafe puck.  Two workspaces on one firmware profile; the kickstand is a tail in a centre slot on the back."""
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

    def test_models_have_the_tail_on_a_pitch_axis(self):
        for rid in IDS:
            root = ET.parse(REPO_ROOT / "robots" / rid / "mjcf" / "flamy.xml").getroot()
            j = {e.get("name"): e for e in root.iter("joint")}
            self.assertEqual(j["stand_joint"].get("axis"), "0 -1 0")     # parallel to the wheel axle, + = back and down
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
        SR = import_package_file("flamy", "sim/skill_runtime.py")
        for rid in IDS:
            g = load_sim(rid, REPO_ROOT)().geom
            self.assertEqual(g.kind, SR.SWING)
            self.assertAlmostEqual(num["STAND_PIVOT_X_M"], g.pivot_x, places=4)
            self.assertAlmostEqual(num["STAND_PIVOT_Z_M"], g.pivot_z, places=4)
            self.assertAlmostEqual(num["STAND_LEG_M"], g.leg, places=4)
            self.assertAlmostEqual(num["STAND_PHI0_RAD"], g.phi0, places=3)
            self.assertAlmostEqual(num["STAND_FOOT_R_M"], g.foot_r, places=4)
            self.assertAlmostEqual(num["STAND_WHEEL_R_M"], g.wheel_r, places=4)
        self.assertAlmostEqual(num["DC_V_FULL_MM_S"], 200 / 60 * 7.4 / 6 * 3.14159265 * 100, delta=1.0)

    def test_the_tail_reaches_past_the_centre_of_mass(self):
        """Flat on its back the foot must touch the floor further from the axle than the centre of mass,
        or the body see-saws on the foot instead of being lifted (why the tail stands above the roof)."""
        for rid in IDS:
            m = [r for r in registry.load_robots(REPO_ROOT / "robots") if r["id"] == rid][0]
            com_z = m["mass_properties"]["body"]["com_m"][2] * 1000
            piv = m["physical"]["stand_pivot"]
            self.assertGreater(piv[1] + m["physical"]["stand_leg_length"] * 0.97, com_z + 8.0)


def lay_flat(sim, pitch_deg):
    import math

    import mujoco
    th = math.radians(pitch_deg)
    sim.d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
    sim.d.qpos[2] = 0.06
    sim.d.qvel[:] = 0
    mujoco.mj_forward(sim.m, sim.d)
    sim._held = False


class ShellSimTest(unittest.TestCase):
    def test_balance_rest_on_the_tail_and_stand_up(self):
        for rid in IDS:
            sim = load_sim(rid, REPO_ROOT)()
            self.assertEqual(sim.robot_id, rid)
            self.assertEqual(sim.p("wheel_diameter_mm"), 100)
            sim.start_balancing(P.SRC_STUDIO)

            def upright():
                self.assertEqual(sim.fsm, S_BALANCING, f"{rid} fell at {sim.time:.2f} s")
                self.assertLess(abs(sim.ground_truth()["pitch_deg"]), 9.0)
            run(sim, 3.0, upright)
            sim.push(1.0, 0.2)
            run(sim, 3.0, upright)
            sim.handle(P.ARM, P.arm(0), P.SRC_STUDIO)                  # disarm: lean back onto the tail
            run(sim, 8.0)
            self.assertEqual(sim.fsm, S_RESTING)
            self.assertAlmostEqual(sim.ground_truth()["pitch_deg"], -30.0, delta=4.0)   # stand_rest_deg 60
            sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                  # arm: the tail pushes it up, then stows
            run(sim, 10.0)
            self.assertEqual(sim.fsm, S_BALANCING)
            self.assertLess(sim.stand_deg(), 5.0)
            run(sim, 2.0, upright)

    def test_gets_up_from_flat_on_its_back(self):
        for rid in IDS:
            sim = load_sim(rid, REPO_ROOT)()
            lay_flat(sim, -88.0)
            run(sim, 2.0)
            sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)
            run(sim, 14.0)
            self.assertEqual(sim.fsm, S_BALANCING, rid)

    def test_gets_up_after_a_shove_that_went_over_the_tail(self):
        sim = load_sim("flamy_shell", REPO_ROOT)()
        sim.start_balancing(P.SRC_STUDIO)
        run(sim, 2.0)
        sim.push(-6.0, 0.3)
        run(sim, 6.0)
        self.assertEqual(sim.fsm, S_FALLEN)                            # too fast to catch: flat on its back, leg out
        self.assertLess(sim.ground_truth()["pitch_deg"], -80.0)
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                      # folds the leg in, pushes from zero
        run(sim, 12.0)
        self.assertEqual(sim.fsm, S_BALANCING)

    def test_face_down_stays_down(self):
        """Known limit: nothing on this robot can lift it from its face (TT motors give a fifth of the torque)."""
        sim = load_sim("flamy_shell", REPO_ROOT)()
        lay_flat(sim, 88.0)
        run(sim, 2.0)
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)
        run(sim, 14.0)
        self.assertEqual(sim.fsm, S_FALLEN)


if __name__ == "__main__":
    unittest.main()
