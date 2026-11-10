"""Flamy skill runtime (robots/flamy/sim/skill_runtime.py): package loading, policy maths, firmware header export.
The C++ twin (firmware lib/skills) is checked against the same numbers in firmware/test/test_skills."""
import importlib.util
import json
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
        g = sr.StandGeometry(pivot_x=-0.033, pivot_z=0.02, leg=0.160611, phi0=0.0872777, foot_r=0.006)
        self.assertAlmostEqual(g.q_touch_deg(-45), 50.6948, places=2)  # = cad stand_rest_map_deg 45 -> 50.69
        self.assertAlmostEqual(sr.rest_pitch_deg(45), -45.0)


if __name__ == "__main__":
    unittest.main()
