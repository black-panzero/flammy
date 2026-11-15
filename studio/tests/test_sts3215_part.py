"""The Feetech STS3215 is one shared part (robots/parts/sts3215): Rover 6 and the Crab take its dimensions from that
module, each names exactly one electrical variant, and every torque figure they carry is that variant's."""
import importlib.util
import json
import re
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parents[2]
ROBOTS = REPO_ROOT / "robots"


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


STS = _load("sts3215_part", ROBOTS / "parts" / "sts3215" / "sts3215.py")


def _forcerange(mjcf):
    root = ET.parse(mjcf).getroot()
    d = next(e for e in root.iter("default") if e.get("class") == "sts3215")
    lo, hi = (float(x) for x in d.find("position").get("forcerange").split())
    return lo, hi


class SharedServoTest(unittest.TestCase):
    def test_part_data(self):
        self.assertEqual((STS.L, STS.W, STS.H), (45.23, 24.73, 35.0))
        self.assertAlmostEqual(STS.NEAR + STS.FAR, STS.L)
        self.assertAlmostEqual(STS.HORN_SPAN, 37.25)
        self.assertEqual(len(STS.mount_holes("top")), 4)
        self.assertEqual(len(STS.mount_holes("bottom")), 4)
        self.assertEqual(set(STS.VARIANTS), {"7.4V", "12V"})
        self.assertAlmostEqual(STS.VARIANTS["7.4V"]["stall_nm"], 19.5 * 0.0980665, places=2)
        self.assertAlmostEqual(STS.VARIANTS["12V"]["stall_nm"], 30.0 * 0.0980665, places=2)
        self.assertLess(STS.VARIANTS["7.4V"]["stall_nm"], STS.VARIANTS["12V"]["stall_nm"])
        readme = (ROBOTS / "parts" / "sts3215" / "README.md").read_text()
        for word in ("feetechrc.com", "waveshare.com", "unconfirmed", "no mounting ears"):
            self.assertIn(word, readme)

    def test_both_cad_scripts_use_the_shared_model(self):
        for path in (ROBOTS / "rover6" / "cad" / "build_rover6.py", ROBOTS / "crab" / "cad" / "build_crab.py"):
            src = path.read_text()
            self.assertIn("import sts3215 as STS", src, path.name)
            self.assertNotIn("ears =", src, f"{path.name}: the servo has no ears")
            self.assertIsNone(re.search(r"\b45\.2\b|\b24\.7\b", src), f"{path.name}: servo dimensions belong to the shared part")

    def _check(self, rid, key, mjcf, yaml_model, torque_keys, other_torque):
        v = STS.VARIANTS[key]
        mp = json.loads((ROBOTS / rid / "cad" / "mass_properties.json").read_text())
        s = mp["servo"]
        self.assertEqual(s["variant"], key)
        self.assertEqual(s["case_mm"], [STS.L, STS.W, STS.H])
        self.assertEqual(s["shaft_from_end_mm"], STS.NEAR)
        self.assertEqual(s["stall_nm"], v["stall_nm"])
        self.assertEqual(s["stall_a"], v["stall_a"])
        self.assertEqual(_forcerange(mjcf), (-v["stall_nm"], v["stall_nm"]))
        man = yaml.safe_load((ROBOTS / rid / "robot.yaml").read_text())
        model = man["physical"][yaml_model]
        self.assertEqual(model["variant"], key)
        self.assertEqual(model[torque_keys], v["stall_nm"])
        self.assertIn(f"{v['rated_v']:g} V", man["components"]["servos"]["type"])
        self.assertIn(f"{v['stall_kgcm']:g} kg cm", man["components"]["servos"]["type"])
        # the docs name this variant's torque and never the other one's
        for doc in ("README.md", "docs/WIRING.md", "docs/ASSEMBLY.md", "docs/BRINGUP.md", "robot.yaml"):
            text = "\n".join(ln for ln in (ROBOTS / rid / doc).read_text().splitlines() if "Do not fit" not in ln)
            self.assertIsNone(re.search(other_torque, text), f"{rid}/{doc} quotes the other variant's figures")
        self.assertIn(f"{v['stall_nm']:g} N m", (ROBOTS / rid / "README.md").read_text())
        return mp, man

    def test_rover6_uses_the_7v4_variant(self):
        mp, man = self._check("rover6", "7.4V", ROBOTS / "rover6" / "mjcf" / "rover6.xml", "servo_model", "stall_torque_nm",
                              r"\b30\s*kg|\b2\.94\b|\b12 V")
        geo = _load("rover6_geometry_t", ROBOTS / "rover6" / "cad" / "rover6_geometry.py")
        self.assertEqual(geo.P["servo_stall_nm"], STS.VARIANTS["7.4V"]["stall_nm"])
        self.assertEqual(geo.P["servo_speed_rad_s"], STS.VARIANTS["7.4V"]["no_load_rad_s"])
        self.assertIn("2S", man["components"]["battery"]["type"])
        urdf = (ROBOTS / "rover6" / "urdf" / "rover6.urdf").read_text()
        self.assertIn('effort="1.91"', urdf)

    def test_crab_uses_the_12v_variant(self):
        mp, man = self._check("crab", "12V", ROBOTS / "crab" / "mjcf" / "crab.xml", "servo", "stall_nm",
                              r"\b19(\.5)?\s*kg|\b1\.9\d?\s*N|7\.4 V")
        p = mp["params"]
        self.assertEqual((p["servo_L"], p["servo_W"], p["servo_H"], p["servo_shaft"], p["servo_mass"]),
                         (STS.L, STS.W, STS.H, STS.NEAR, STS.MASS_G))
        self.assertIn("3S", man["components"]["battery"]["type"])
        sim = (ROBOTS / "crab" / "sim" / "crab_sim.py").read_text()
        self.assertIsNotNone(re.search(r"^SERVO_STALL_NM = 2\.94\b", sim, re.M))
        # the joint frames did not move with the new servo model
        k = mp["kinematics"]
        self.assertEqual([round(x, 6) for x in k["coxa_joint_xyz_m"]], [0.07, 0.0, -0.029])
        self.assertEqual([round(x, 6) for x in k["femur_joint_xyz_m"]], [0.045, 0.0, -0.0165])
        self.assertEqual([round(x, 6) for x in k["tibia_joint_xyz_m"]], [0.08, 0.0, 0.0])


if __name__ == "__main__":
    unittest.main()
