"""Flamy skill runtime (robots/flamy/sim/skill_runtime.py): package loading, policy maths, firmware header export.
The C++ twin (firmware lib/skills) is checked against the same numbers in firmware/test/test_skills."""
import importlib.util
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SR_PATH = REPO / "robots" / "flamy" / "sim" / "skill_runtime.py"


def load_runtime():
    spec = importlib.util.spec_from_file_location("flamy_skill_runtime_test", SR_PATH)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


MLP = {"kind": "mlp", "obs": ["pitch", "pitch_rate", "stand"], "act": ["balance_trim", "stand", "done"],
       "obs_mean": [0.1, 0.0, 0.5], "obs_std": [0.5, 2.0, 1.0],
       "layers": [{"W": [[0.5, -0.25, 1.0], [0.1, 0.2, -0.3], [-0.7, 0.4, 0.05], [0.3, 0.3, 0.3]],
                   "b": [0.01, -0.02, 0.03, 0.0], "act": "tanh"},
                  {"W": [[1.0, 0.5, -0.5, 0.2], [0.3, -0.1, 0.2, 0.4], [-1.0, 0.0, 0.5, 0.1]],
                   "b": [0.0, 0.1, -0.2], "act": "linear"}],
       "act_scale": [5.0, 1.0, 1.0], "act_offset": [0.0, 1.0, 0.0]}


@unittest.skipUnless(SR_PATH.is_file(), "flamy skill runtime not present")
class FlamySkillRuntime(unittest.TestCase):
    def setUp(self) -> None:
        self.sr = load_runtime()

    def test_mlp_matches_firmware_fixture(self) -> None:
        sr = self.sr
        y = sr.PolicyNet(MLP)(sr.obs_vector(sr.Obs(pitch=-20.0, pitch_rate=15.0, stand=60.0), MLP["obs"]))
        for got, want in zip(y, [-1.867161733720795, 1.2461345955193612, 0.03223673012773956]):  # test_skills.cpp
            self.assertAlmostEqual(got, want, places=9)

    def test_package_replaces_builtin_and_bad_package_is_skipped(self) -> None:
        sr = self.sr
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            (root / "get_up_v2").mkdir()
            (root / "get_up_v2" / "skill.yaml").write_text("id: 2\nname: get_up\nversion: 3\nkind: mlp\n")
            (root / "get_up_v2" / "policy.json").write_text(json.dumps(MLP))
            (root / "broken").mkdir()
            (root / "broken" / "skill.yaml").write_text("id: 40\nname: broken\n")
            (root / "broken" / "policy.json").write_text(json.dumps({"kind": "mlp", "obs": ["nope"], "act": []}))
            (root / "index.yaml").write_text("skills: [get_up_v2, broken]\n")
            logs = []
            rt = sr.SkillRuntime(skills_dir=str(root), log=logs.append)
            self.assertIn(2, rt.packages)
            self.assertNotIn(40, rt.packages)
            self.assertTrue(any("broken" in l for l in logs), logs)
            self.assertEqual(rt.skill(2).source, "package")
            self.assertTrue(rt.known(2) and rt.known(3) and not rt.known(40))
            row = [r for r in rt.listing() if r["id"] == 2][0]
            self.assertEqual((row["source"], row["version"]), ("package", "3"))

    def test_policy_header_is_valid_c(self) -> None:
        sr = self.sr
        h = sr.policy_header({"id": 33, "name": "demo", "timeout_s": 5}, MLP)
        self.assertIn("static const skills::Policy demo_policy", h)
        self.assertNotRegex(h, r"[^.\w]\d+f\b")  # every float literal has a decimal point ("1.0f", not "1f")
        self.assertIn("NAN", h)                  # unset gains

    def test_builtin_controllers_cover_the_contract(self) -> None:
        sr = self.sr
        rt = sr.SkillRuntime()
        for sid in (sr.SK_GET_UP, sr.SK_REST_DOWN, sr.SK_CATCH, sr.SK_TURN_LEFT, sr.SK_TURN_RIGHT, sr.SK_SPIN,
                    sr.SK_DRIVE_STRAIGHT):
            self.assertTrue(rt.start(sid, sr.Obs()), sid)
            rt.step(sr.Obs())
        # the swing-leg maths (a leg on a servo strong enough to hold any rest angle; no Flamy has one any more)
        g = sr.StandGeometry(pivot_x=-0.033, pivot_z=0.02, leg=0.160611, phi0=0.0872777, foot_r=0.006)
        self.assertAlmostEqual(g.q_touch_deg(-45), 50.6948, places=2)  # the old 161 mm leg: rest angle 45 -> q 50.69
        self.assertAlmostEqual(sr.rest_pitch_deg(45), -45.0)

    def test_gains_package_tunes_the_builtin(self) -> None:
        sr = self.sr
        meta = {"id": 2, "name": "get_up", "kind": "gains"}
        sk = sr.PackageSkill(sr.StandGeometry(), meta, {"kind": "gains", "gains": {"GETUP_HANDOVER_DEG": 4.5}})
        self.assertIsInstance(sk.inner, sr.GetUp)
        self.assertEqual(sk.inner.k("GETUP_HANDOVER_DEG"), 4.5)
        self.assertEqual(sk.inner.k("SWING_ACCEL"), sr.SWING_ACCEL)      # untouched default
        o = sr.Obs(pitch=-6.0)                                            # between 4.5 and the default 7
        sk.start(o)
        a = sk.step(o)
        self.assertEqual((a.status, a.phase), (sr.RUNNING, sr.PH_DETECT))   # not an instant DONE any more
        for _ in range(100):
            a = sk.step(o)
        self.assertEqual(a.phase, sr.PH_STAND_PUSH)
        a = sk.step(sr.Obs(pitch=-4.0))
        self.assertEqual(a.phase, sr.PH_BALANCE)
        with self.assertRaises(ValueError):
            sr.PackageSkill(sr.StandGeometry(), meta, {"kind": "gains", "gains": {"NOT_A_CONSTANT": 1}})
        h = sr.policy_header(meta, {"kind": "gains", "gains": {"GETUP_HANDOVER_DEG": 4.5}})
        self.assertIn('get_up_tune_names[] = {"GETUP_HANDOVER_DEG"}', h)

    def test_cmd_v_action(self) -> None:
        sr = self.sr
        sk = sr.PackageSkill(sr.StandGeometry(), {"id": 35, "name": "go"},
                             {"kind": "sequence", "act": ["cmd_v", "yaw_rate"], "keyframes": [{"t": 0, "v": [0.3, 0.1]}]})
        sk.start(sr.Obs())
        a = sk.step(sr.Obs())
        self.assertEqual(a.wheels, sr.W_BALANCE)
        self.assertAlmostEqual(a.cmd_v, 300.0)
        self.assertAlmostEqual(a.cmd_w, 100.0)

    def test_face_down_keeps_the_stand_in(self) -> None:
        sr = self.sr
        g = sr.StandGeometry()
        m = sr.StandManager(g)
        nose = sr.Obs(pitch=47.0)
        for state, mode in ((1, 2), (4, 2), (1, 1)):   # IDLE auto, FALLEN auto, IDLE manual deploy
            self.assertEqual(m.target(state, mode, 0.0, nose, 30.0), 0.0)
        self.assertAlmostEqual(m.target(4, 2, 0.0, sr.Obs(pitch=-60.0), 0.0), g.q_touch_deg(-45.0))
        c = sr.Catch(g)
        c.start(sr.Obs(pitch=42.0))
        self.assertEqual(c.step(sr.Obs(pitch=42.0)).stand, 0.0)


SIM_PATH = REPO / "robots" / "flamy" / "sim" / "flamy_sim.py"


@unittest.skipUnless(SIM_PATH.is_file() and importlib.util.find_spec("mujoco"), "flamy sim / mujoco not available")
class FlamySimFixes(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        spec = importlib.util.spec_from_file_location("flamy_sim_fixes_test", SIM_PATH)
        cls.mod = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = cls.mod
        spec.loader.exec_module(cls.mod)

    def test_armed_wait_lying_goes_to_get_up(self) -> None:
        m = self.mod
        cfg = {name: float(d) for _, (name, d, _, _) in m.P.PARAMS.items()}
        sup = m.Supervisor(lambda: cfg)
        sup.tick(10, 0.005, 37.0, 12000)           # levered up to 37 deg as ARM arrives
        sup.on_frame(20, 2, m.P.ARM, m.P.arm(True))
        self.assertEqual(sup.state, m.S_ARMED_WAIT)
        sup.tick(30, 0.005, 47.0, 12000)           # ... falls back onto the nose
        self.assertEqual((sup.state, sup.skill_req), (m.S_GETTING_UP, m.SK_GET_UP))
        cfg["getup_enable"] = 0.0                  # no get-up: keep waiting for a hand, as before
        sup2 = m.Supervisor(lambda: cfg)
        sup2.tick(10, 0.005, 30.0, 12000)
        sup2.on_frame(20, 2, m.P.ARM, m.P.arm(True))
        sup2.tick(30, 0.005, 60.0, 12000)
        self.assertEqual(sup2.state, m.S_ARMED_WAIT)

    def test_randomized_friction_reaches_the_floor(self) -> None:
        s = self.mod.FlamySim(seed=3)
        s.reset(randomize=True)
        floor = s.m.geom("floor").id
        f = s.sim_cfg["friction"]
        self.assertNotAlmostEqual(f, 1.0, places=2)
        self.assertAlmostEqual(float(s.m.geom_friction[floor, 0]), f, places=6)   # contact = max(tyre, floor) = f
        self.assertAlmostEqual(float(s.m.geom_friction[s._tire_geoms[0], 0]), f, places=6)

    def test_installed_skills_load(self) -> None:
        s = self.mod.FlamySim()
        rows = {r["name"]: r for r in s.skills()}
        for name in ("balance", "get_up", "rest_down", "turn_left", "turn_right"):
            if (REPO / "robots" / "flamy" / "skills" / name / "skill.yaml").is_file():
                self.assertEqual(rows[name]["source"], "package", name)
        if "get_up" in s.runtime.packages:
            self.assertIsNotNone(s.runtime.packages[2].inner)  # tuned built-in, not an instant DONE
        # rest_down and catch were tuned for the strong stand servo: with the MG90S leg the built-ins run
        self.assertEqual(rows["rest_down"]["source"], "builtin")
        self.assertFalse((REPO / "robots" / "flamy" / "skills" / "rest_down").exists())
        import yaml
        idx = yaml.safe_load((REPO / "robots" / "flamy" / "skills" / "index.yaml").read_text())
        self.assertEqual(idx["skills"], ["balance", "get_up", "turn_left", "turn_right"])
        meta = yaml.safe_load((REPO / "robots" / "flamy" / "skills" / "get_up" / "skill.yaml").read_text())
        self.assertGreaterEqual(meta["version"], 2)                 # retrained on the parking-leg robot
        for sc, ev in meta["eval"].items():                         # no result from the 1.96 N m servo left in it
            self.assertLess(ev.get("peak_servo_max_nm", 0.0), 0.23, sc)

    def test_kickstand_is_an_mg90s_parking_leg(self) -> None:
        """Flamy 2's stand: an MG90S (0.216 N m) that only parks the robot. Model, geometry, firmware numbers."""
        import json
        import re
        import mujoco
        m, SR = self.mod, self.mod.SR
        s = m.FlamySim()
        mp = json.loads((REPO / "robots/flamy/cad/mass_properties.json").read_text())
        self.assertIn("MG90S", mp["stand"]["servo"]["model"])
        self.assertAlmostEqual(mp["stand"]["servo"]["stall_torque_nm_6v"], 0.2157, places=3)
        self.assertAlmostEqual(float(s.m.actuator_forcerange[s._sa_id][1]), 0.2157, places=3)     # was 1.96
        self.assertEqual(s.geom.kind, SR.TAIL)                       # stowed or down, one lean, no push, no catch
        self.assertAlmostEqual(s.geom.park_pitch_deg(), -13.0, places=1)
        self.assertAlmostEqual(math.degrees(s.geom.q_down), 165.0, places=1)
        self.assertAlmostEqual(s._park_pitch(), -13.0, places=1)     # supervisor: ARM from this lean = stand up
        # CAD statics: parked, the floor pushes the leg into the stop; the servo holds nothing
        pk = mp["stand"]["parking"]
        self.assertEqual(pk["servo_holding_torque_nm"], 0.0)
        self.assertLess(pk["park"]["torque_about_axis_nm"], 0.0)
        self.assertLess(pk["stop_torque_nm"], 0.07)
        self.assertGreater(min(pk["tip_forward_margin_deg"], pk["tip_back_margin_deg"]), 10.0)
        # firmware profile (flamy_config.h, default = Flamy 2) = the same geometry
        cfg = (REPO / "robots/flamy/firmware/src/flamy_config.h").read_text()
        blk = cfg[cfg.index("#if !defined(FLAMY_ROBOT_DC) && !defined(FLAMY_ROBOT_SHELL)"):cfg.index("// -DFLAMY_ROBOT_SHELL")]
        val = lambda name: float(re.search(rf"#define {name} (-?[\d.]+)f", blk).group(1))
        self.assertIn("#define STAND_TAIL 1", blk)
        self.assertAlmostEqual(val("STAND_PIVOT_X_M"), s.geom.pivot_x, places=5)
        self.assertAlmostEqual(val("STAND_PIVOT_Z_M"), s.geom.pivot_z, places=5)
        self.assertAlmostEqual(val("STAND_LEG_M"), s.geom.leg, places=5)
        self.assertAlmostEqual(val("STAND_TAIL_DOWN_RAD"), s.geom.q_down, places=5)
        self.assertAlmostEqual(val("STAND_MAX_TRAVEL_DEG"), s.geom.max_deg, places=3)

    def _run(self, s, seconds, hb=True):
        P = self.mod.P
        for i in range(int(seconds / 0.01)):
            if hb and i % 10 == 0:
                s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), P.SRC_STUDIO)
            s.step(0.01)

    def test_parks_on_the_leg_and_stands_up_again(self) -> None:
        """Disarm = lean back onto the leg (servo nearly unloaded: the stop carries it); arm = the wheels stand it up."""
        m, P = self.mod, self.mod.P
        s = m.FlamySim(seed=2)
        s.start_balancing(P.SRC_STUDIO)
        self._run(s, 1.5)
        self.assertEqual(s.fsm, m.S_BALANCING)
        s.handle(P.ARM, P.arm(False), P.SRC_STUDIO)
        self._run(s, 6.0)
        self.assertEqual(s.fsm, m.S_RESTING)
        self.assertAlmostEqual(s.true_pitch_deg(), -13.0, delta=1.0)
        self.assertGreater(s.stand_deg(), 160.0)
        hold = []
        for _ in range(100):
            s.step(0.01)
            hold.append(abs(float(s.d.actuator_force[s._sa_id])))
        self.assertLess(max(hold), 0.07, "parked: the servo must hold less than a third of its stall torque")
        s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
        phases = set()
        for i in range(500):
            if i % 10 == 0:
                s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), P.SRC_STUDIO)
            s.step(0.01)
            phases.add(s.phase)
        self.assertEqual(s.fsm, m.S_BALANCING)
        self.assertLess(abs(s.true_pitch_deg()), 6.0)
        self.assertLess(s.stand_deg(), 5.0)                          # leg stowed again
        self.assertNotIn(m.SR.PH_STAND_PUSH, phases)                 # the leg never pushes

    def test_no_get_up_from_the_back_and_no_catch(self) -> None:
        """What the MG90S cannot do must fail in the open: FALLEN + a log line, the leg never driven into the floor."""
        import mujoco
        m, P = self.mod, self.mod.P
        s = m.FlamySim(seed=4)
        s.start_balancing(P.SRC_STUDIO)
        self._run(s, 1.5)
        s.push(-6.0, 0.3)                                            # a backward fall: nothing catches it
        self._run(s, 5.0)
        self.assertEqual(s.fsm, m.S_FALLEN)
        self.assertLess(s.true_pitch_deg(), -70.0)                   # on its back (rear guard + stowed foot)
        self.assertLess(s.stand_deg(), 5.0)
        s.drain_logs()
        s.handle(P.ARM, P.arm(False), P.SRC_STUDIO)
        self._run(s, 0.3)
        s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)                   # "get up": it tries, cannot, and says so
        peak, seen = 0.0, set()
        for i in range(400):
            if i % 10 == 0:
                s.handle(P.HEARTBEAT, P.heartbeat(int(s.time * 1000)), P.SRC_STUDIO)
            s.step(0.01)
            seen.add(s.fsm)
            peak = max(peak, s.stand_cmd)
        self.assertIn(m.S_GETTING_UP, seen)
        self.assertEqual(s.fsm, m.S_FALLEN)
        self.assertLess(peak, 1.0, "the leg must not be driven into the floor under a lying robot")
        self.assertTrue(any("help me up" in t for _, t in s.drain_logs()))


if __name__ == "__main__":
    unittest.main()
