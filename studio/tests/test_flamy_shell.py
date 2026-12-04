"""The shell Flamys (robots/flamy_shell, robots/flamy_shell_mag): the covered TT-motor body with a locked phone
holder or a MagSafe puck.  Two workspaces on one firmware profile; the kickstand is a parking tail in a centre slot on
the back, on an MG90S like the neck servos: it props the parked robot and cannot lift it."""
import json
import math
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
            # flamy_shell also has the 500 Hz motor PWM build to try (firmware/platformio.ini)
            self.assertEqual(fw["envs"][:2], [f"{rid}_esp32s3", f"{rid}_esp32dev"])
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

    def test_every_servo_is_an_mg90s(self):
        """The tail servo is an MG90S like the two neck servos: stall 0.18 N m on the 5 V rail, 600 deg/s."""
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        for rid in IDS:
            root = ET.parse(REPO_ROOT / "robots" / rid / "mjcf" / "flamy.xml").getroot()
            act = {e.get("name"): e for e in root.iter("position")}
            jnt = {e.get("name"): e for e in root.iter("joint")}
            for name in ("stand_servo", "neck_pan_servo", "neck_tilt_servo"):
                lo, hi = (float(v) for v in act[name].get("forcerange").split())
                self.assertAlmostEqual(hi, 0.18, places=3, msg=name)
                self.assertAlmostEqual(lo, -0.18, places=3, msg=name)
            for name in ("stand_joint", "neck_pan_joint", "neck_tilt_joint"):
                self.assertAlmostEqual(0.18 / float(jnt[name].get("damping")), 10.5, delta=0.1, msg=name)   # no-load rad/s
            comp = robots[rid]["components"]
            self.assertIn("MG90S", comp["tail_servo"]["type"])
            self.assertEqual(comp["tail_servo"]["supply_v"], 5.0)
            self.assertLess(comp["tail_servo"]["stall_torque_nm"], 0.25)
            self.assertNotIn("servo_regulator", comp)                    # the 6 V regulator went with the big servo
            self.assertNotIn("DS3218", json.dumps(comp))
            parts = {p.name for p in (REPO_ROOT / "robots" / rid / "cad" / "parts").iterdir()}
            self.assertIn("tail_mount.stl", parts)
            self.assertIn("tail_mount.step", parts)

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
        self.assertIn("#define STAND_TAIL 1", blk)                       # parking tail: no stand push, no get-up
        SR = import_package_file("flamy", "sim/skill_runtime.py")
        for rid in IDS:
            g = load_sim(rid, REPO_ROOT)().geom
            self.assertEqual(g.kind, SR.TAIL)
            self.assertAlmostEqual(num["STAND_PIVOT_X_M"], g.pivot_x, places=4)
            self.assertAlmostEqual(num["STAND_PIVOT_Z_M"], g.pivot_z, places=4)
            self.assertAlmostEqual(num["STAND_LEG_M"], g.leg, places=4)
            self.assertAlmostEqual(num["STAND_TAIL_DOWN_RAD"], g.q_down, places=3)
            self.assertAlmostEqual(num["STAND_MAX_TRAVEL_DEG"], g.max_deg, places=1)
            self.assertAlmostEqual(num["STAND_FOOT_R_M"], g.foot_r, places=4)
            self.assertAlmostEqual(num["STAND_WHEEL_R_M"], g.wheel_r, places=4)
        # the servo's own 180 deg cover the stop angle plus the horn offset
        self.assertLessEqual((num["STAND_PULSE_MIN_US"] - 500.0) / 11.111 + num["STAND_MAX_TRAVEL_DEG"], 180.0)
        self.assertAlmostEqual(num["DC_V_FULL_MM_S"], 200 / 60 * 7.4 / 6 * 3.14159265 * 100, delta=1.0)

    def test_the_parked_load_goes_into_the_body_not_the_servo(self):
        """An MG90S stalls at 0.18 N m. Parked, the floor force must pass close to the servo axis, on the side that
        turns the leg towards its hard stop, and the leg must not be able to lift the body (so nothing offers it)."""
        import math
        for rid in IDS:
            m = [r for r in registry.load_robots(REPO_ROOT / "robots") if r["id"] == rid][0]
            ph, mp = m["physical"], m["mass_properties"]
            self.assertTrue(0.0 < ph["park_axis_offset"] < 8.0, ph["park_axis_offset"])
            self.assertLess(ph["park_holding_torque_nm"], 0.07)          # a third of the stall torque
            self.assertTrue(0.0 < ph["stand_max_deg"] - ph["stand_down_deg"] <= 5.0)   # the stop is just past "down"
            self.assertLessEqual(ph["stand_max_deg"], 178.0)             # inside an MG90S's 180 deg
            # the same lever arm from the simulator's own model, not from the CAD report
            sim = load_sim(rid, REPO_ROOT)()
            g, p = sim.geom, math.radians(sim.geom.park_pitch_deg())
            self.assertAlmostEqual(-math.degrees(p), ph["park_lean_deg"], delta=0.3)
            foot = (g.pivot_x, g.pivot_z - g.leg)                        # foot centre, leg down (TAIL convention)
            axis = [v / 1000.0 for v in ph["stand_pivot"]]
            world_x = lambda x, z: x * math.cos(p) + z * math.sin(p)
            arm = world_x(*foot) - world_x(*axis)
            self.assertAlmostEqual(arm * 1000.0, ph["park_axis_offset"], delta=0.5)
            com = mp["com_from_axle_m"]
            n_foot = mp["total_mass_kg"] * 9.81 * world_x(com[0], com[2]) / world_x(*foot)
            self.assertLess(n_foot * arm, 0.07)
            # lifting the body from flat on its back is far beyond the servo: the reason there is no get-up
            body = mp["body"]
            lift = body["mass_kg"] * 9.81 * math.hypot(body["com_m"][0], body["com_m"][2])
            self.assertGreater(lift, 4 * m["components"]["tail_servo"]["stall_torque_nm"])
            self.assertIn("cannot", m["components"]["tail_servo"]["note"])
            tail_group = [g_ for g_ in m["workspace"]["tune"]["groups"] if "tail" in g_["title"].lower()][0]
            self.assertNotIn("stand_rest_deg", tail_group["params"])     # one park lean, fixed by the leg


def lay_flat(sim, pitch_deg):
    import mujoco
    th = math.radians(pitch_deg)
    sim.d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
    sim.d.qpos[2] = 0.06
    sim.d.qvel[:] = 0
    mujoco.mj_forward(sim.m, sim.d)
    sim._held = False


def stand_torque(sim):
    return float(sim.d.actuator_force[sim._sa_id])


class ShellSimTest(unittest.TestCase):
    def test_balance_park_on_the_tail_and_stand_up(self):
        SR = import_package_file("flamy", "sim/skill_runtime.py")
        for rid in IDS:
            sim = load_sim(rid, REPO_ROOT)()
            self.assertEqual(sim.robot_id, rid)
            self.assertEqual(sim.p("wheel_diameter_mm"), 100)
            self.assertEqual(sim.geom.kind, SR.TAIL)
            park = sim.geom.park_pitch_deg()
            self.assertAlmostEqual(park, -10.0, delta=0.5)
            q_down = math.degrees(sim.geom.q_down)
            sim.start_balancing(P.SRC_STUDIO)

            def upright():
                self.assertEqual(sim.fsm, S_BALANCING, f"{rid} fell at {sim.time:.2f} s")
                self.assertLess(abs(sim.ground_truth()["pitch_deg"]), 9.0)
            # the sim starts exactly upright, 4 deg ahead of this body's balance angle: it swings back to about
            # 11 deg once before it settles
            run(sim, 1.5, lambda: self.assertLess(abs(sim.ground_truth()["pitch_deg"]), 13.0))
            run(sim, 1.5, upright)
            sim.push(1.0, 0.2)
            run(sim, 3.0, upright)
            x0 = sim.ground_truth()["x"]
            sim.handle(P.ARM, P.arm(0), P.SRC_STUDIO)                  # disarm: tail down, the wheels lean it back onto it
            run(sim, 6.0)
            self.assertEqual(sim.fsm, S_RESTING)
            self.assertAlmostEqual(sim.ground_truth()["pitch_deg"], park, delta=1.0)
            self.assertAlmostEqual(sim.stand_deg(), q_down, delta=2.0)
            held = []
            run(sim, 3.0, lambda: held.append(abs(stand_torque(sim))))  # motors off: it stays there ...
            self.assertAlmostEqual(sim.ground_truth()["pitch_deg"], park, delta=1.0)
            self.assertLess(abs(sim.ground_truth()["x"] - x0), 0.20)
            self.assertLess(max(held), 0.07, "parked, the MG90S must hold well under a third of its stall torque")
            sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                  # arm: the wheels stand it up, the tail stows
            run(sim, 6.0)
            self.assertEqual(sim.fsm, S_BALANCING)
            self.assertLess(sim.stand_deg(), 5.0)
            run(sim, 2.0, upright)

    def test_parked_after_a_power_cycle_stands_up(self):
        sim = load_sim("flamy_shell", REPO_ROOT)()
        sim.place_resting()
        sim.sup.enter(S_IDLE)                                          # as after a reboot: IDLE, leaning on the tail
        run(sim, 0.5)
        self.assertEqual(sim.fsm, S_IDLE)
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)
        run(sim, 6.0)
        self.assertEqual(sim.fsm, S_BALANCING)

    def test_cannot_get_up_from_flat_on_its_back(self):
        """The MG90S tail cannot lift the body (0.18 N m against 0.95): the robot stays down, the leg is not driven
        into the floor under it, and it says so instead of failing silently."""
        for rid in IDS:
            sim = load_sim(rid, REPO_ROOT)()
            lay_flat(sim, -88.0)
            run(sim, 2.0)
            sim.drain_logs()
            sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)
            worst, logs = 0.0, []
            for _ in range(140):
                run(sim, 0.1)
                worst = max(worst, sim.stand_deg())
                logs += [t for _, t in sim.drain_logs()]
            self.assertEqual(sim.fsm, S_FALLEN, rid)
            self.assertLess(sim.ground_truth()["pitch_deg"], -80.0)
            self.assertLess(worst, 10.0, "the tail must not swing into the floor under a fallen robot")
            self.assertTrue(any("help me up" in t for t in logs), logs)

    def test_a_backward_shove_is_not_caught_and_it_stays_down(self):
        sim = load_sim("flamy_shell", REPO_ROOT)()
        sim.start_balancing(P.SRC_STUDIO)
        run(sim, 2.0)
        sim.push(-6.0, 0.3)
        worst = 0.0
        for _ in range(60):
            run(sim, 0.1)
            worst = max(worst, sim.stand_deg())
        self.assertEqual(sim.fsm, S_FALLEN)                            # too fast for the tail: flat on its back
        self.assertLess(sim.ground_truth()["pitch_deg"], -80.0)
        self.assertLess(worst, 10.0, "the tail must not swing into the floor under a fallen robot")
        sim.handle(P.ARM, P.arm(1), P.SRC_STUDIO)                      # it cannot get up by itself
        run(sim, 14.0)
        self.assertEqual(sim.fsm, S_FALLEN)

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
