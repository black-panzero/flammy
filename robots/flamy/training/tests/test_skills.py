"""Fast checks for the skill-training stack (envs / es / skillpack).  python3 -m unittest discover robots/flamy/training/tests"""
import math
import os
import shutil
import sys
import tempfile
import unittest

import numpy as np

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)
import envs  # noqa: E402
import es as ES  # noqa: E402
import skillpack as SP  # noqa: E402


class TerrainTest(unittest.TestCase):
    def test_every_terrain_compiles_and_has_a_scene(self):
        for k in envs.TERRAINS:
            m = envs.mujoco.MjModel.from_xml_path(envs.terrain_model_path(k))
            self.assertIn("stand_joint", [m.joint(i).name for i in range(m.njnt)])
            sc = envs.terrain_scene(k)
            self.assertEqual(sc["kind"], k)
            self.assertEqual(sc["size"], [envs.HALF[0], envs.HALF[1]])
            if k == "rough":
                hf = sc["hfield"]
                self.assertEqual(len(hf["data"]), hf["nrow"] * hf["ncol"])
                self.assertLessEqual(max(hf["data"]), 1.0)
            if k in ("step", "ramp", "rocks"):
                self.assertTrue(sc["boxes"])

    def test_step_height_and_ray(self):
        env = envs.FlamyEnv("step")
        env.reset(1)
        self.assertAlmostEqual(env.ground_z(1.0, 0.0), envs.STEP_H, places=3)
        self.assertAlmostEqual(env.ground_z(-1.0, 0.0), 0.0, places=3)


class EnvTest(unittest.TestCase):
    def test_reset_randomizes_and_steps(self):
        env = envs.FlamyEnv("rough")
        env.reset(3, randomize=True)
        f = env.cfg["friction"]
        floor = env.sim.m.geom("floor").id
        self.assertAlmostEqual(float(env.sim.m.geom_friction[floor, 0]), f)
        self.assertTrue(0.80 <= env.cfg["servo_torque"] <= 1.0)          # MG90S: 0.8 = on a 5 V rail
        env._begin(None)
        frames = []
        env._on_frame = lambda e, info: frames.append(info)
        self.assertTrue(env.balance_start())
        env.tick(200)                     # 1 s balancing on bumps
        self.assertEqual(env.sim.fsm, envs.S_BALANCING)
        self.assertGreater(len(frames), 25)
        p = env.pose()
        self.assertEqual(set(p["joints"]), {"left_wheel_joint", "right_wheel_joint", "stand_joint"})
        self.assertEqual(len(p["bodies"]["base"]["q"]), 4)

    def test_overrides_are_restored(self):
        env = envs.FlamyEnv("flat")
        old = envs.SR.SWING_ACCEL
        undo = env._install({"type": "overrides", "values": {"SWING_ACCEL": 12.5}})
        self.assertEqual(envs.SR.SWING_ACCEL, 12.5)
        undo()
        self.assertEqual(envs.SR.SWING_ACCEL, old)

    def test_bad_task_and_worker_never_raises(self):
        r = envs.evaluate(dict(task="nope", terrain="flat", seed=0))
        self.assertFalse(r["success"])
        self.assertIn("error", r)


class ESTest(unittest.TestCase):
    def test_cmaes_minimises_a_quadratic(self):
        opt = ES.CMAES([0.9, 0.1, 0.5], 0.3, pop=8, seed=1)
        target = np.array([0.3, 0.6, 0.45])
        for _ in range(40):
            X = opt.ask()
            opt.tell(X, [float(np.sum((x - target) ** 2)) for x in X])
        self.assertLess(np.linalg.norm(opt.mean - target), 0.02)

    def test_openai_es_improves(self):
        opt = ES.OpenAIES([0.9, 0.9], 0.1, pop=10, lr=0.05, seed=0)
        f = lambda x: float(np.sum((x - 0.2) ** 2))  # noqa: E731
        f0 = f(opt.mean)
        for _ in range(30):
            X = opt.ask()
            opt.tell(X, [f(x) for x in X])
        self.assertLess(f(opt.mean), 0.5 * f0)

    def test_space_roundtrip(self):
        sp = SP.SPACES["balance"]
        v = SP.baseline_values("balance")
        back = ES.decode(sp, ES.encode(sp, v))
        for k in v:
            self.assertAlmostEqual(back[k], v[k], places=6)


class SkillpackTest(unittest.TestCase):
    def test_turn_mlp_matches_structured_controller(self):
        p = dict(K=4.0, W=1.2, lead=0.12, tol_deg=1.5, rtol=0.2)
        for name, s in (("turn_left", 1.0), ("turn_right", -1.0)):
            net = envs.SR.PolicyNet(SP.make_pj(name, p))
            for arg in (0, 3000, -12000, 18000):
                for prog in (0.0, 0.7 * s):
                    for yr in (0.0, 0.5 * s):
                        e = math.pi / 18000 * abs(arg) + math.pi / 2 * max(0, 1 - abs(arg) / 100) - s * prog - p["lead"] * s * yr
                        y = net([arg, prog, yr])
                        self.assertAlmostEqual(y[0], s * p["W"] * math.tanh(p["K"] * e / p["W"]), places=3)
                        self.assertEqual(y[1] > 0.5, abs(e) < math.radians(1.5) and abs(yr) < 0.2)

    def test_runtime_readiness(self):
        pj = SP.make_pj("turn_left", SP.TURN_BASELINE)
        self.assertTrue(SP.runtime_can_run(SP.make_meta("turn_left", pj), pj)[0])
        pj = SP.make_pj("balance", SP.baseline_values("balance"))
        self.assertTrue(SP.runtime_can_run(SP.make_meta("balance", pj), pj)[0])

    def test_package_promote_and_list(self):
        tmp = tempfile.mkdtemp()
        old = SP.SKILLS_DIR, SP.RUNS_DIR
        SP.SKILLS_DIR, SP.RUNS_DIR = os.path.join(tmp, "skills"), os.path.join(tmp, "runs")
        try:
            pj = SP.make_pj("turn_left", SP.TURN_BASELINE)
            meta = SP.make_meta("turn_left", pj, verdict={"beats_or_matches": True})
            SP.write_package(os.path.join(SP.RUNS_DIR, "job1", "turn_left"), meta, pj, {"turn_left@flat": {"n": 1}})
            self.assertTrue(os.path.isfile(os.path.join(SP.RUNS_DIR, "job1", "turn_left", "policy.h")))
            out = SP.promote("job1", "turn_left", regen_firmware=False)
            self.assertEqual(out["version"], 1)
            self.assertEqual(SP.promote("job1", "turn_left", regen_firmware=False)["version"], 2)
            ls = SP.list_skills()
            self.assertEqual([e["name"] for e in ls["installed"]], ["turn_left"])
            self.assertEqual(ls["candidates"][0]["job"], "job1")
            rt = envs.SR.SkillRuntime(envs.SR.StandGeometry(), SP.SKILLS_DIR)
            self.assertIn(envs.SK["turn_left"], rt.packages)
            bad = SP.make_meta("turn_left", pj, verdict={"beats_or_matches": False})
            SP.write_package(os.path.join(SP.RUNS_DIR, "job2", "turn_left"), bad, pj)
            with self.assertRaises(ValueError):
                SP.promote("job2", "turn_left", regen_firmware=False)
        finally:
            SP.SKILLS_DIR, SP.RUNS_DIR = old
            shutil.rmtree(tmp, ignore_errors=True)

    def test_summarize_and_verdict(self):
        rows = [dict(success=True, reward=1.0, phone_clear_mm=20.0, peak_servo_nm=1.0),
                dict(success=False, reward=-1.0, phone_clear_mm=5.0, peak_servo_nm=1.9)]
        s = SP.summarize(rows)
        self.assertEqual(s["success_pct"], 50.0)
        self.assertEqual(s["phone_clear_min_mm"], 5.0)
        v = SP.verdict({"a": dict(s)}, {"a": dict(s)})
        self.assertTrue(v["beats_or_matches"])
        self.assertFalse(v["beats"])


if __name__ == "__main__":
    unittest.main()
