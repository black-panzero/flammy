"""Flamy 1 (robots/flamy_dc): the TT DC robot is its own workspace with its own firmware envs, pins and sim."""
import os
import tempfile
import unittest
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio import registry, workspace
from perceptx_studio.server import Config, Studio
from perceptx_studio.sims import load_sim, sim_status

from .fakes import FakeSim
from .test_server import Client, free_udp_port

REPO_ROOT = Path(__file__).resolve().parents[2]


class FlamyDcWorkspaceTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.ws = workspace.discover(REPO_ROOT, Path(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_four_robots_two_flamies(self):
        ids = [r["id"] for r in registry.load_robots(REPO_ROOT / "robots")]
        self.assertEqual(ids[:3], ["flamy", "rover", "crab"])
        self.assertIn("flamy_dc", ids)
        self.assertNotEqual(self.ws["flamy"].name, self.ws["flamy_dc"].name)

    def test_firmware_envs_are_branched(self):
        dc, st = self.ws["flamy_dc"].firmware(), self.ws["flamy"].firmware()
        self.assertTrue(dc["project_exists"])
        self.assertEqual(dc["envs"], ["flamy_dc_esp32s3", "flamy_dc_esp32dev"])
        self.assertEqual(dc["default_env"], "flamy_dc_esp32s3")
        self.assertFalse([e for e in st["envs"] if e.endswith("_dc")], "the stepper robot must not offer DC builds")
        self.assertIn("esp32s3", st["envs"])
        for board in dc["pins"].values():            # DC signals, no STEP/DIR
            self.assertIn("l_in1", board)
            self.assertNotIn("step_l", board)
        self.assertIn("step_l", st["pins"]["esp32"])

    def test_descriptor_and_assets(self):
        w = self.ws["flamy_dc"]
        d = w.descriptor("offline", sim_status("flamy_dc", REPO_ROOT))
        self.assertEqual(d["kind"], "two_wheel_balancer")
        self.assertTrue(d["sim"]["available"], d["sim"]["error"])
        self.assertEqual(d["hardware"]["urdf_url"], "/robots/flamy_dc/urdf/flamy_dc.urdf")
        self.assertTrue(d["hardware"]["renders"])
        self.assertEqual(d["live"]["instrument_url"], "/robots/flamy_dc/ui/instrument.js")
        self.assertEqual({j["kind"] for j in d["training"]["jobs"]}, {"lqr", "eval"})
        self.assertEqual(d["physical"]["wheel_diameter"], 66)
        self.assertEqual(len(d["params_schema"]), len(self.ws["flamy"].descriptor("offline", (True, None))["params_schema"]))


class FlamyDcDefaultsTest(unittest.TestCase):
    """One set of Flamy 1 defaults in three places: the JSON file, Studio's schema, the firmware profile."""

    def setUp(self):
        import json
        self.want = json.loads((REPO_ROOT / "robots/flamy_dc/params/flamy_dc_defaults.json").read_text())["params"]

    def test_studio_schema_uses_them(self):
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        dc = {p["name"]: p["default"] for p in registry.params_schema(robots["flamy_dc"])}
        st = {p["name"]: p["default"] for p in registry.params_schema(robots["flamy"])}
        for name, value in self.want.items():
            self.assertAlmostEqual(dc[name], value, places=4, msg=name)
        self.assertEqual((st["wheel_diameter_mm"], st["vbat_low_mv"]), (90, 10500))

    def test_firmware_profile_matches(self):
        import re
        from perceptx_studio import protocol
        src = (REPO_ROOT / "robots/flamy/firmware/lib/params/src/param_table.cpp").read_text()
        block = src[src.index("PROFILE-BEGIN"):src.index("PROFILE-END")]
        got = {protocol.PARAMS[int(i)][0]: float(v) for i, v in re.findall(r"\{(\d+),\s*([-\d.]+)f\}", block)}
        self.assertEqual(set(got), set(self.want))
        for name, value in self.want.items():
            self.assertAlmostEqual(got[name], value, places=4, msg=name)


class NeckTest(unittest.TestCase):
    """Neck pan / tilt are params 35-37 on both Flamies; the head goes straight when the robot is down."""

    def test_params_and_tune_group(self):
        from perceptx_studio import protocol as P
        self.assertEqual([P.PARAMS[i][0] for i in (35, 36, 37)], ["neck_pan_deg", "neck_tilt_deg", "neck_speed_dps"])
        self.assertEqual(P.PARAMS[36][2:], (-30, 60))
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        for rid in ("flamy", "flamy_dc"):
            groups = {g["title"]: g["params"] for g in robots[rid]["workspace"]["tune"]["groups"]}
            self.assertEqual(groups["Neck"], ["neck_pan_deg", "neck_tilt_deg", "neck_speed_dps"])

    def test_sim_follows_and_tucks_on_estop(self):
        from perceptx_studio import protocol as P
        for rid in ("flamy", "flamy_dc"):
            sim = load_sim(rid, REPO_ROOT)()
            sim.start_balancing(P.SRC_STUDIO)
            sim.handle(P.PARAM_SET, P.param_set(35, 40.0), P.SRC_STUDIO)
            sim.handle(P.PARAM_SET, P.param_set(36, 999.0), P.SRC_STUDIO)      # clamped to +60
            for i in range(100):
                if i % 10 == 0:
                    sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
                sim.step(0.01)
            self.assertAlmostEqual(sim.neck_deg[0], 40.0, places=3, msg=rid)
            self.assertAlmostEqual(sim.neck_deg[1], 60.0, places=3, msg=rid)
            sim.handle(P.ESTOP, b"", P.SRC_STUDIO)
            for _ in range(30):
                sim.step(0.01)
            self.assertEqual(sim.neck_deg, [0.0, 0.0], rid)

    def test_model_has_moving_neck(self):
        """The head is two jointed bodies with servos in the sim model and two revolute joints in the URDF."""
        import math
        import xml.etree.ElementTree as ET
        from perceptx_studio import protocol as P
        for rid in ("flamy", "flamy_dc"):
            sim = load_sim(rid, REPO_ROOT)()
            self.assertTrue(sim.has_neck, rid)
            sim.start_balancing(P.SRC_STUDIO)
            sim.handle(P.PARAM_SET, P.param_set(35, -60.0), P.SRC_STUDIO)
            sim.handle(P.PARAM_SET, P.param_set(36, 30.0), P.SRC_STUDIO)
            for i in range(150):
                if i % 10 == 0:
                    sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
                sim.step(0.01)
            q = [math.degrees(float(sim.d.qpos[sim.m.joint(n).qposadr[0]])) for n in ("neck_pan_joint", "neck_tilt_joint")]
            self.assertAlmostEqual(q[0], -60.0, delta=1.5, msg=rid)
            self.assertAlmostEqual(q[1], 30.0, delta=1.5, msg=rid)
            self.assertEqual(sim.sup.state, 3, f"{rid} fell while the head moved")
            self.assertEqual(len(sim.joints()), 1, "JOINTS still carries the stand only")
            urdf = ET.parse(REPO_ROOT / "robots" / rid / "urdf" / f"{rid}.urdf").getroot()
            joints = {j.get("name"): j for j in urdf.findall("joint")}
            self.assertEqual(joints["neck_pan_joint"].get("type"), "revolute")
            self.assertEqual(joints["neck_tilt_joint"].find("parent").get("link"), "neck_pan")
            self.assertEqual(joints["phone_joint"].find("parent").get("link"), "neck_tilt")
            for mesh in ("neck_pan.stl", "neck_tilt.stl"):
                self.assertTrue((REPO_ROOT / "robots" / rid / "meshes" / mesh).is_file(), mesh)


class FlamyDcSimTest(unittest.TestCase):
    def test_balances_without_encoders_and_with_its_own_gains(self):
        from perceptx_studio import protocol as P
        sim = load_sim("flamy_dc", REPO_ROOT)()
        self.assertEqual(sim.robot_id, "flamy_dc")
        self.assertEqual(sim.p("wheel_diameter_mm"), 66)
        self.assertEqual(sim.runtime.balance_gains(), {}, "Flamy 2's stepper-trained balance package must not load here")
        self.assertLess(sim.sim_cfg["stall_torque_nm"], 0.1)
        S_BALANCING = sim.sup.state.__class__(3) if not isinstance(sim.sup.state, int) else 3
        sim.start_balancing(P.SRC_STUDIO)
        worst = 0.0
        for i in range(600):
            if i % 10 == 0:
                sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
            if i == 300:
                sim.push(1.0, 0.2)
            sim.step(0.01)
            self.assertEqual(sim.fsm, S_BALANCING, f"fell at {sim.time:.2f} s")
            worst = max(worst, abs(sim.ground_truth()["pitch_deg"]))
        self.assertLess(worst, 8.0)


class FlamyDcKickstandTest(unittest.TestCase):
    """Flamy 1's stand is an MG90S parking leg: it parks the robot and nothing more."""

    def _run(self, sim, seconds, hb=True):
        from perceptx_studio import protocol as P
        for i in range(int(seconds / 0.01)):
            if hb and i % 10 == 0:
                sim.handle(P.HEARTBEAT, P.heartbeat(int(sim.time * 1000)), P.SRC_STUDIO)
            sim.step(0.01)

    def test_model_and_firmware_numbers(self):
        import json
        import re
        sim = load_sim("flamy_dc", REPO_ROOT)()
        SR = sim.runtime.__class__.__module__ and __import__("sys").modules[sim.runtime.__class__.__module__]
        mp = json.loads((REPO_ROOT / "robots/flamy_dc/cad/mass_properties.json").read_text())
        self.assertIn("MG90S", mp["stand"]["servo"]["model"])
        self.assertAlmostEqual(float(sim.m.actuator_forcerange[sim._sa_id][1]), 0.2157, places=3)   # was 1.96 (DS3218MG)
        self.assertEqual(sim.geom.kind, SR.TAIL)
        self.assertAlmostEqual(sim.geom.park_pitch_deg(), -9.0, places=1)
        self.assertEqual(mp["stand"]["parking"]["servo_holding_torque_nm"], 0.0)
        self.assertLess(mp["stand"]["parking"]["park"]["torque_about_axis_nm"], 0.0)   # the floor pushes the leg into its stop
        cfg = (REPO_ROOT / "robots/flamy/firmware/src/flamy_config.h").read_text()
        blk = cfg[cfg.index("#if defined(FLAMY_ROBOT_DC)"):cfg.index("// --- robot profile, no -DFLAMY_ROBOT_*")]
        val = lambda name: float(re.search(rf"#define {name} (-?[\d.]+)f", blk).group(1))
        self.assertIn("#define STAND_TAIL 1", blk)
        for name, want in (("STAND_PIVOT_X_M", sim.geom.pivot_x), ("STAND_PIVOT_Z_M", sim.geom.pivot_z),
                           ("STAND_LEG_M", sim.geom.leg), ("STAND_TAIL_DOWN_RAD", sim.geom.q_down)):
            self.assertAlmostEqual(val(name), want, places=5, msg=name)
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        for rid in ("flamy", "flamy_dc"):
            r = robots[rid]
            self.assertIn("MG90S", r["components"]["stand_servo"]["type"], rid)
            self.assertAlmostEqual(r["components"]["stand_servo"]["stall_torque_nm"], 0.216, msg=rid)
            self.assertEqual(r["limits"], {"self_righting": False, "fall_catch": False, "park": "stand"}, rid)
            groups = {g["title"]: g["params"] for g in r["workspace"]["tune"]["groups"]}
            self.assertNotIn("stand_rest_deg", groups["Kickstand"], rid)    # one lean: nothing to set

    def test_park_stand_up_and_no_get_up_from_the_back(self):
        from perceptx_studio import protocol as P
        sim = load_sim("flamy_dc", REPO_ROOT)()
        sim.start_balancing(P.SRC_STUDIO)
        self._run(sim, 1.5)
        sim.handle(P.ARM, P.arm(False), P.SRC_STUDIO)                # disarm: rest down onto the leg
        self._run(sim, 7.0)
        self.assertEqual(sim.fsm, 10, "resting")
        self.assertAlmostEqual(sim.true_pitch_deg(), -9.0, delta=1.0)
        hold = []
        for _ in range(100):
            sim.step(0.01)
            hold.append(abs(float(sim.d.actuator_force[sim._sa_id])))
        self.assertLess(max(hold), 0.07)                             # under a third of the MG90S stall torque
        sim.handle(P.ARM, P.arm(True), P.SRC_STUDIO)                 # arm: the wheels stand it up
        self._run(sim, 5.0)
        self.assertEqual(sim.fsm, 3, "balancing")
        self.assertLess(sim.stand_deg(), 5.0)
        sim.push(-3.5, 0.3)                                          # knocked over backward: no catch
        self._run(sim, 5.0)
        self.assertEqual(sim.fsm, 4, "fallen")
        sim.drain_logs()
        sim.handle(P.ARM, P.arm(False), P.SRC_STUDIO)
        self._run(sim, 0.3)
        sim.handle(P.ARM, P.arm(True), P.SRC_STUDIO)                 # get-up from the back: tries, fails, says so
        self._run(sim, 4.0)
        self.assertEqual(sim.fsm, 4, "fallen")
        self.assertLess(sim.stand_cmd, 1.0)
        self.assertTrue(any("help me up" in t for _, t in sim.drain_logs()))


class FlamyDcStudioTest(unittest.IsolatedAsyncioTestCase):
    """Through the real server: pick Flamy 1 in the switcher, its own simulator starts and reports state."""

    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        (tmp / "repo").mkdir()
        os.symlink(REPO_ROOT / "robots", tmp / "repo" / "robots")
        web = tmp / "web"
        web.mkdir()
        (web / "index.html").write_text("<!doctype html><title>t</title>")
        cfg = Config(http_port=0, ws_port=0, host="127.0.0.1", sim=True, robot_addr="none", web_dir=web,
                     data_dir=tmp / "data", repo_root=tmp / "repo", sim_port=free_udp_port(), sim_factory=FakeSim,
                     sim_factories={"flamy_dc": load_sim("flamy_dc", REPO_ROOT)})
        self.studio = Studio(cfg)
        await self.studio.start()
        self.ui = Client(await connect(f"ws://127.0.0.1:{self.studio.ws_port}/ui"))

    async def asyncTearDown(self) -> None:
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    async def test_select_flamy_dc_runs_its_sim(self) -> None:
        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        cards = {w["id"]: w for w in hello["workspaces"]}
        self.assertEqual(set(cards) >= {"flamy", "flamy_dc", "rover", "crab"}, True)
        self.assertTrue(cards["flamy_dc"]["sim_available"])
        self.assertEqual(cards["flamy_dc"]["firmware_status"], "ready")
        await self.ui.wait(lambda m: m["type"] == "state")
        n = len(self.ui.msgs)
        await self.ui.send(type="workspace", action="select", id="flamy_dc")
        new = lambda pred: (lambda m: m in self.ui.msgs[n:] and pred(m))
        ws = await self.ui.wait(new(lambda m: m["type"] == "workspace" and m.get("id") == "flamy_dc"), 10)
        self.assertEqual(ws["firmware"]["envs"], ["flamy_dc_esp32s3", "flamy_dc_esp32dev"])
        await self.ui.wait(new(lambda m: m["type"] == "sim" and m["running"] and m.get("robot") == "flamy_dc"), 10)
        await self.ui.wait(new(lambda m: m["type"] == "state"), 10)
        self.assertEqual(type(self.studio.sim.sim).__name__, "FlamyDcSim")


if __name__ == "__main__":
    unittest.main()
