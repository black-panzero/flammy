"""Hardware page "CAD files": the descriptor lists a robot's CAD (whole robot, exploded views, one row per part)
and /robots/<id>/cad.zip packs every STEP and STL."""
import io
import tempfile
import unittest
import urllib.error
import urllib.request
import zipfile
from pathlib import Path

from perceptx_studio import registry, workspace
from perceptx_studio.http_static import StaticServer

REPO_ROOT = Path(__file__).resolve().parents[2]


class CadDescriptorTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory()
        cls.ws = workspace.discover(REPO_ROOT, Path(cls.tmp.name))

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_every_robot_has_a_step_file_and_individual_files(self):
        for r in registry.load_robots(REPO_ROOT / "robots"):
            c = self.ws[r["id"]].cad()
            self.assertTrue([f for f in c["assembly"] if f["format"] == "STEP"], r["id"])
            self.assertTrue(c["parts"], r["id"])
            self.assertEqual(c["zip_url"], f"/robots/{r['id']}/cad.zip")
            self.assertGreater(c["zip_files"], 1)
            for f in c["assembly"] + [f for p in c["parts"] for f in p["files"]]:
                self.assertTrue((REPO_ROOT / f["url"].lstrip("/")).is_file(), f["url"])
                self.assertGreater(f["bytes"], 0)

    def test_shell_flamys_list_printed_parts_as_step_and_stl(self):
        for rid, extra in (("flamy_shell", None), ("flamy_shell_mag", "mag_face")):
            c = self.ws[rid].cad()
            self.assertEqual(c["parts_kind"], "printed parts")
            parts = {p["name"]: {f["format"] for f in p["files"]} for p in c["parts"]}
            for name in ("shell_front", "shell_rear", "wheel", "tyre", "tail_leg", "neck_turret", "neck_mast"):
                self.assertEqual(parts.get(name), {"STEP", "STL"}, f"{rid} {name}")
            self.assertEqual(parts.get("shaft_fit_gauge"), {"STL"})        # a print aid, not a part of the robot
            if extra:
                self.assertIn(extra, parts)
            self.assertTrue(c["exploded"], "the disassembled view")
            self.assertEqual({f["name"] for f in c["assembly"]}, {f"{rid}.step", f"{rid}.FCStd"})
        self.assertNotIn("mag_face", {p["name"] for p in self.ws["flamy_shell"].cad()["parts"]})

    def test_the_other_robots_list_every_distinct_part_as_step_and_stl(self):
        import json
        for rid, some in (("flamy", "chassis"), ("flamy_dc", "chassis"), ("rover", None), ("rover6", None), ("crab", None)):
            c = self.ws[rid].cad()
            self.assertEqual(c["parts_kind"], "parts", rid)
            self.assertGreater(len(c["parts"]), 30, rid)
            for p in c["parts"]:
                self.assertEqual({f["format"] for f in p["files"]}, {"STEP", "STL"}, f"{rid} {p['name']}")
                self.assertTrue(all(f["url"].startswith(f"/robots/{rid}/cad/parts/") for f in p["files"]))
            man = json.loads((REPO_ROOT / "robots" / rid / "cad" / "parts" / "parts.json").read_text())
            self.assertEqual({p["file"] for p in man["parts"]}, {p["name"] for p in c["parts"]})
            self.assertGreaterEqual(sum(p["count"] for p in man["parts"]), len(man["parts"]))
            if some:
                self.assertIn(some, {p["name"] for p in c["parts"]})
        d = self.ws["crab"].descriptor("offline", (True, None))
        self.assertEqual(d["hardware"]["cad"]["zip_name"], "crab_cad.zip")

    def test_a_robot_without_part_files_falls_back_to_its_link_meshes(self):
        import shutil
        with tempfile.TemporaryDirectory() as t:
            root = Path(t)
            shutil.copytree(REPO_ROOT / "robots" / "crab", root / "robots" / "crab", ignore=shutil.ignore_patterns("parts", "build", "__pycache__"))
            c = workspace.discover(root, root / "data")["crab"].cad()
            self.assertEqual(c["parts_kind"], "link meshes")
            self.assertTrue(c["parts"])
            self.assertTrue(all(f["url"].startswith("/robots/crab/meshes/") for p in c["parts"] for f in p["files"]))


class CadHttpTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.srv = StaticServer(REPO_ROOT / "studio" / "web", host="127.0.0.1", port=0, robots_dir=REPO_ROOT / "robots")
        cls.srv.start()
        cls.base = f"http://127.0.0.1:{cls.srv.port}"

    @classmethod
    def tearDownClass(cls):
        cls.srv.stop()

    def get(self, path):
        try:
            with urllib.request.urlopen(self.base + path, timeout=30) as r:
                return r.status, r.headers, r.read()
        except urllib.error.HTTPError as e:
            return e.code, e.headers, b""

    def test_zip_holds_every_step_and_stl(self):
        status, headers, body = self.get("/robots/flamy_shell/cad.zip")
        self.assertEqual(status, 200)
        self.assertEqual(headers["Content-Type"], "application/zip")
        self.assertIn("flamy_shell_cad.zip", headers["Content-Disposition"])
        z = zipfile.ZipFile(io.BytesIO(body))
        self.assertIsNone(z.testzip())
        names = z.namelist()
        self.assertIn("flamy_shell_cad/flamy_shell.step", names)
        self.assertIn("flamy_shell_cad/parts/wheel.stl", names)
        self.assertIn("flamy_shell_cad/parts/wheel.step", names)
        self.assertTrue(all(n.endswith((".step", ".stl")) for n in names), "STEP and STL only")
        src = REPO_ROOT / "robots/flamy_shell/cad/parts/wheel.stl"
        self.assertEqual(z.read("flamy_shell_cad/parts/wheel.stl"), src.read_bytes())
        status, _, body = self.get("/robots/rover/cad.zip")
        self.assertEqual(status, 200)
        names = zipfile.ZipFile(io.BytesIO(body)).namelist()
        self.assertIn("rover_cad/rover.step", names)
        self.assertGreater(len([n for n in names if n.startswith("rover_cad/parts/") and n.endswith(".step")]), 30)

    def test_single_files_and_what_stays_private(self):
        self.assertEqual(self.get("/robots/flamy_shell/cad/flamy_shell.step")[0], 200)
        self.assertEqual(self.get("/robots/flamy_shell/cad/flamy_shell.FCStd")[0], 200)
        self.assertEqual(self.get("/robots/flamy_shell/cad/parts/tail_leg.stl")[0], 200)
        for path in ("/robots/flamy_dc/cad/body/build_body.py", "/robots/flamy_dc/cad/body/flamy1_body_lock.step",
                     "/robots/flamy/cad/build_flamy.py", "/robots/flamy/cad/mass_properties.json",
                     "/robots/flamy_shell/cad/parts/../../robot.yaml", "/robots/nope/cad.zip", "/robots/..%2f/cad.zip",
                     "/robots/flamy_shell/cad/parts/x/cad.zip"):
            self.assertEqual(self.get(path)[0], 404, path)


if __name__ == "__main__":
    unittest.main()
