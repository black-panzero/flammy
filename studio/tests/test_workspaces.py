"""Robot workspaces (protocol/WORKSPACE_CONTRACT.md): descriptors, switch flow, setup persistence, per-robot
data dirs + legacy migration, JOBS per robot, HTTP whitelist, session restore, and a 4th robot package that
shows up with no Studio change. In-process server with kinematic fakes behind UDP."""
import asyncio
import json
import os
import re
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio.server import REPO_ROOT, Config, Studio
from perceptx_studio.workspace import PAGES, Workspace, discover, migrate_legacy

from .fakes import FakeSim, walker_factory
from .test_server import Client, free_udp_port

ROBOTS = ("flamy", "rover", "crab")
# no train_catch: Flamy's stand is an MG90S parking leg, it cannot catch a fall
JOB_KINDS = {"flamy": {"lqr", "cem_gains", "eval", "train_balance", "train_get_up", "train_rest_down",
                       "train_turn_left", "train_turn_right", "train_drive_straight", "eval_skills", "promote_skill"}, "rover": {"eval", "terrain_sweep"},
             "crab": {"eval", "gait_search"}}
DESCRIPTOR_KEYS = {"id", "name", "kind", "glyph", "version", "status", "capabilities", "drive", "holonomic", "joints",
                   "physical", "mass_properties", "components", "params_schema", "tune_groups", "pages", "live",
                   "setup", "firmware", "training", "sim", "missions", "hardware", "link", "data_dir"}
CARD_KEYS = {"id", "name", "kind", "glyph", "render_url", "status", "sim_available", "setup_progress",
             "last_session", "firmware_status"}

TOY_YAML = """id: toy
name: Toy
kind: test_cart
version: 0.0.1
drive: {interface: skid_steer, max_speed_m_s: 0.2, max_turn_rad_s: 1.0}
capabilities: [drive]
params:
  - {id: 32, name: max_speed_mm_s, default: 200, min: 10, max: 400, unit: mm/s}
sim: {file: sim/toy_sim.py, class: ToySim, mjcf: mjcf/scene.xml}
workspace:
  accent_glyph: cart
  live: {instrument: ui/instrument.js, controls: [drive]}
  setup:
    - {id: build, title: Build it, doc: docs/ASSEMBLY.md}
    - {id: flash, title: Flash firmware, action: firmware.upload}
  firmware: {project: firmware, envs: [toy_env], default_env: toy_env, monitor_baud: 115200}
  training: {module: training/jobs.py}
  tune: {groups: [{title: Driving, params: [max_speed_mm_s]}]}
  missions: {skills: [go_to]}
  sim: {scenarios: [default], terrains: []}
"""
TOY_JOBS = ("JOBS = {'spin': {'title': 'Spin', 'description': 'spins', 'config': {'turns': 2},\n"
            "                 'run': lambda config, cb: {'turns': config['turns']}}}\n")


def make_repo(tmp: Path, toy: bool = True) -> Path:
    """A repo_root whose robots/ holds the three real packages (symlinks) + optionally a fake 4th one."""
    repo = tmp / "repo"
    (repo / "robots").mkdir(parents=True)
    for rid in ROBOTS:
        os.symlink(REPO_ROOT / "robots" / rid, repo / "robots" / rid)
    if toy:
        pkg = repo / "robots" / "toy"
        for d in ("docs", "ui", "training", "cad/renders"):
            (pkg / d).mkdir(parents=True)
        (pkg / "robot.yaml").write_text(TOY_YAML)
        (pkg / "docs" / "ASSEMBLY.md").write_text("# Toy assembly\n\nGlue it.\n")
        (pkg / "docs" / "secret.yaml").write_text("password: no\n")
        (pkg / "ui" / "instrument.js").write_text("export function mount(el, ctx) { return {}; }\n")
        (pkg / "cad" / "renders" / "toy_front34.png").write_bytes(b"\x89PNG\r\n\x1a\nfake")
        (pkg / "training" / "jobs.py").write_text(TOY_JOBS)
        (pkg / "secret.txt").write_text("not served\n")
    return repo


class WorkspaceDescriptorTest(unittest.TestCase):
    def setUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.data = Path(self.tmp.name) / "data"
        self.ws = discover(REPO_ROOT, self.data)

    def tearDown(self) -> None:
        self.tmp.cleanup()

    def test_descriptors_all_robots(self) -> None:
        self.assertEqual(list(self.ws)[:3], list(ROBOTS))
        for rid in ROBOTS:
            w = self.ws[rid]
            d = w.descriptor("offline", (True, None))
            self.assertEqual(d["type"], "workspace")
            self.assertTrue(DESCRIPTOR_KEYS <= set(d), DESCRIPTOR_KEYS - set(d))
            self.assertEqual(d["pages"], PAGES)
            json.dumps(d)  # JSON-clean
            names = {p["name"] for p in d["params_schema"]}
            self.assertTrue(d["tune_groups"], rid)
            for g in d["tune_groups"]:
                self.assertTrue(set(g["params"]) <= names, (rid, set(g["params"]) - names))
            self.assertTrue(d["setup"]["steps"])
            self.assertEqual(d["setup"]["progress"], 0.0)
            for s in d["setup"]["steps"]:
                self.assertLessEqual({"id", "title", "doc_url", "action", "done", "done_at", "auto"}, set(s))
                if s["doc_url"]:  # every setup doc resolves inside the package
                    self.assertTrue(s["doc_url"].startswith(f"/robots/{rid}/docs/"), s)
                    self.assertTrue((REPO_ROOT / "robots" / rid / s["doc_url"].split(f"/robots/{rid}/", 1)[1]
                                     .split("#")[0]).is_file(), s)
            self.assertEqual({j["kind"] for j in d["training"]["jobs"]}, JOB_KINDS[rid])
            for j in d["training"]["jobs"]:
                self.assertEqual({"kind", "title", "description", "config"} <= set(j), True)
                self.assertNotIn("run", j)
            self.assertTrue(d["hardware"]["renders"])
            self.assertEqual({doc["file"] for doc in d["hardware"]["docs"]} >= {"ASSEMBLY.md", "WIRING.md", "BRINGUP.md"},
                             True, rid)
            self.assertTrue(d["sim"]["available"])
            self.assertTrue(d["missions"]["skills"])
            self.assertEqual(d["data_dir"], str(self.data / "workspaces" / rid))
            card = w.card("offline", (True, None))
            self.assertEqual(set(card), CARD_KEYS)
            self.assertIn("front34", card["render_url"])
        flamy = self.ws["flamy"].descriptor("sim", (True, None))
        self.assertEqual(len(flamy["params_schema"]), 44)  # FWP1 1-25 + kickstand 26-31 + front kickstand 32-34 + neck 35-37 + direct balance 38-41 + imu_cal 42 + dc_pulse_band 43 + k_accel_lean 44
        self.assertEqual((flamy["firmware"]["project_exists"], flamy["firmware"]["status"]), (True, "ready"))
        self.assertIn("esp32s3", flamy["firmware"]["envs"])  # parsed from platformio.ini
        self.assertIsInstance(flamy["firmware"]["pio_available"], bool)
        self.assertFalse(flamy["holonomic"])
        crab = self.ws["crab"].descriptor("offline", (True, None))
        self.assertTrue(crab["holonomic"])
        self.assertEqual(len(crab["joints"]), 18)
        self.assertEqual((crab["firmware"]["project_exists"], crab["firmware"]["status"]), (True, "ready"))
        self.assertEqual(crab["firmware"]["envs"], ["crab_esp32s3"])
        self.assertIn("ramp", crab["sim"]["terrains"])
        rover = self.ws["rover"].descriptor("offline", (True, None))
        self.assertIn("step", rover["sim"]["terrains"])
        self.assertEqual((rover["firmware"]["project_exists"], rover["firmware"]["status"]), (True, "ready"))
        # the face (Live -> Face tab) follows how each robot carries its phone
        self.assertEqual({rid: self.ws[rid].descriptor("offline", (True, None))["face"]["orientation"] for rid in self.ws},
                         {**{rid: "landscape" for rid in self.ws}, "rover": "portrait"})

    def test_setup_persistence(self) -> None:
        w = self.ws["crab"]
        msg = w.set_setup("print", True)
        self.assertEqual((msg["type"], msg["robot"]), ("setup", "crab"))
        self.assertAlmostEqual(msg["progress"], 1 / len(msg["steps"]), places=3)
        again = Workspace(w.manifest, REPO_ROOT, self.data)  # fresh object, same data dir
        step = next(s for s in again.setup_steps() if s["id"] == "print")
        self.assertTrue(step["done"])
        self.assertTrue(step["done_at"])
        self.assertTrue((self.data / "workspaces" / "crab" / "setup.json").is_file())
        self.assertEqual(self.ws["rover"].setup_progress(), 0.0)  # per robot
        again.set_setup("print", False)
        self.assertEqual(Workspace(w.manifest, REPO_ROOT, self.data).setup_progress(), 0.0)
        with self.assertRaises(KeyError):
            w.set_setup("nope", True)

    def test_migration(self) -> None:
        (self.data / "recordings").mkdir(parents=True)
        (self.data / "recordings" / "old.jsonl").write_text("{}\n")
        (self.data / "train").mkdir()
        (self.data / "train" / "job1.json").write_text(json.dumps({"job_id": "job1", "kind": "lqr", "result": {}}))
        (self.data / "places.json").write_text(json.dumps({"places": [{"id": "p1", "name": "Door"}]}))
        moved = migrate_legacy(self.data)
        self.assertEqual(len(moved), 3)
        self.assertTrue((self.data / "workspaces" / "flamy" / "recordings" / "old.jsonl").is_file())
        self.assertTrue((self.data / "workspaces" / "flamy" / "train" / "job1.json").is_file())
        self.assertTrue((self.data / "shared" / "places.json").is_file())
        self.assertFalse((self.data / "recordings").exists())
        self.assertFalse((self.data / "places.json").exists())
        self.assertEqual(migrate_legacy(self.data), [])  # one-time
        self.assertEqual([h["job_id"] for h in self.ws["flamy"].training_history()], ["job1"])


class WorkspaceServerTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        self.repo = make_repo(tmp)
        web = tmp / "web"
        web.mkdir()
        (web / "index.html").write_text("<!doctype html><title>t</title>")
        self.data = tmp / "data"
        (self.data / "recordings").mkdir(parents=True)          # legacy v0.1 layout
        (self.data / "recordings" / "old.jsonl").write_text("{}\n")
        (self.data / "places.json").write_text(json.dumps({"places": [{"id": "p1", "name": "Door", "x": 0, "y": 0,
                                                                        "yaw": 0}]}))
        self.cfg = Config(http_port=0, ws_port=0, host="127.0.0.1", sim=True, robot_addr="none", web_dir=web,
                          data_dir=self.data, repo_root=self.repo, sim_port=free_udp_port(), sim_factory=FakeSim,
                          sim_factories={"rover": walker_factory("rover", self.repo),
                                         "crab": walker_factory("crab", self.repo)})
        self.studio = Studio(self.cfg)
        await self.studio.start()
        self.ui = Client(await connect(f"ws://127.0.0.1:{self.studio.ws_port}/ui"))

    async def asyncTearDown(self) -> None:
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    def after(self, n, pred):
        return lambda m: m in self.ui.msgs[n:] and pred(m)

    async def select(self, rid, **kw):
        n = len(self.ui.msgs)
        await self.ui.send(type="workspace", action="select", id=rid, **kw)
        return n, await self.ui.wait(self.after(n, lambda m: m["type"] == "workspace_switch"), 8)

    async def test_hello_and_descriptor(self) -> None:
        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        self.assertEqual(hello["active_workspace"], "flamy")
        cards = {c["id"]: c for c in hello["workspaces"]}
        self.assertEqual(list(cards)[:3], list(ROBOTS))
        self.assertIn("toy", cards)  # a 4th package shows up by itself
        for c in cards.values():
            self.assertEqual(set(c), CARD_KEYS)
        ws = await self.ui.wait(lambda m: m["type"] == "workspace")
        self.assertEqual(ws["id"], "flamy")
        for t in ("setup", "firmware", "places"):
            self.assertTrue(self.ui.of(t), t)
        fw = self.ui.of("firmware")[-1]
        self.assertEqual(set(fw) >= {"robot", "project_exists", "envs", "default_env", "pio_available"}, True)
        # legacy data migrated on start: recordings -> flamy, places -> shared
        self.assertTrue((self.data / "workspaces" / "flamy" / "recordings" / "old.jsonl").is_file())
        self.assertEqual(self.ui.of("places")[-1]["places"][0]["name"], "Door")
        self.assertTrue((self.data / "shared" / "places.json").is_file())

    async def test_switch_ok_and_data_dirs(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        n, sw = await self.select("rover")
        self.assertEqual((sw["status"], sw["from"], sw["to"]), ("ok", "flamy", "rover"))
        for t in ("workspace", "robot", "link", "sim", "setup", "firmware"):
            await self.ui.wait(self.after(n, lambda m, t=t: m["type"] == t and
                                          (m.get("id") or m.get("active") or m.get("robot")) == "rover"), 5)
        await self.ui.wait(self.after(n, lambda m: m["type"] == "link" and m["connected"] and m["robot"] == "rover"), 5)
        desc = [m for m in self.ui.msgs[n:] if m["type"] == "workspace"][-1]
        self.assertEqual(desc["status"], "sim")
        self.assertEqual({j["kind"] for j in desc["training"]["jobs"]}, JOB_KINDS["rover"])
        # recording lands in the rover workspace; places stay shared
        await self.ui.send(type="record", on=True)
        rec = await self.ui.wait(self.after(n, lambda m: m["type"] == "recording" and m["active"]))
        self.assertEqual(Path(rec["file"]).parent, self.data / "workspaces" / "rover" / "recordings")
        await self.ui.send(type="place", action="add", name="Garage", x=1, y=0, yaw=0)
        await self.ui.wait(lambda m: m["type"] == "places" and len(m["places"]) == 2)
        # switching stops the recorder; places persist across the switch
        n2, sw = await self.select("crab")
        self.assertEqual(sw["status"], "ok")
        await self.ui.wait(self.after(n2, lambda m: m["type"] == "recording" and not m["active"]))
        self.assertEqual(len(self.studio.places.items), 2)
        self.assertTrue(self.studio.active.session().get("activated_at"))
        self.assertEqual(self.studio.recorder.dir, self.data / "workspaces" / "crab" / "recordings")
        # the old alias still switches (and answers workspace_switch too)
        n3 = len(self.ui.msgs)
        await self.ui.send(type="robot", action="select", id="flamy")
        await self.ui.wait(self.after(n3, lambda m: m["type"] == "workspace_switch" and m["status"] == "ok"))
        await self.ui.wait(self.after(n3, lambda m: m["type"] == "robot" and m["active"] == "flamy"))

    async def test_switch_refused_while_armed(self) -> None:
        _, sw = await self.select("rover")
        self.assertEqual(sw["status"], "ok")
        await self.ui.wait(lambda m: m["type"] == "link" and m["connected"] and m["robot"] == "rover", 5)
        await self.ui.send(type="arm", on=True)
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "active")
        _, sw = await self.select("crab")
        self.assertEqual((sw["status"], sw["reason"]), ("refused", "Disarm first"))
        self.assertEqual(self.studio.robot_id, "rover")
        n = len(self.ui.msgs)
        await self.ui.send(type="arm", on=False)
        await self.ui.wait(self.after(n, lambda m: m["type"] == "state" and m["state_name"] == "idle"))
        await asyncio.sleep(0.1)
        _, sw = await self.select("crab")
        self.assertEqual(sw["status"], "ok")
        _, sw = await self.select("dragon")
        self.assertEqual(sw["status"], "refused")

    async def test_switch_confirm_while_job_runs(self) -> None:
        job = asyncio.create_task(asyncio.sleep(60))  # stands in for a running training job
        self.studio.trainer._tasks["fake"] = job
        _, sw = await self.select("crab")
        self.assertEqual(sw["status"], "confirm")
        self.assertIn("Training job running", sw["reason"])
        self.assertEqual(self.studio.robot_id, "flamy")
        self.assertFalse(job.done())
        _, sw = await self.select("crab", confirm=True)
        self.assertEqual(sw["status"], "ok")
        self.assertTrue(job.cancelled())
        self.assertEqual(self.studio.robot_id, "crab")

    async def test_setup_message_persists(self) -> None:
        await self.ui.send(type="setup", action="set", step="wire", done=True)
        m = await self.ui.wait(lambda m: m["type"] == "setup" and m["progress"] > 0)
        self.assertEqual(m["robot"], "flamy")
        self.assertTrue(next(s for s in m["steps"] if s["id"] == "wire")["done"])
        saved = json.loads((self.data / "workspaces" / "flamy" / "setup.json").read_text())
        self.assertTrue(saved["steps"]["wire"]["done"])
        await self.ui.send(type="setup", action="set", step="bogus", done=True)
        await self.ui.wait(lambda m: m["type"] == "log" and "no setup step" in m["text"])

    async def test_fourth_robot_and_its_job(self) -> None:
        n, sw = await self.select("toy")
        self.assertEqual(sw["status"], "ok")
        desc = await self.ui.wait(self.after(n, lambda m: m["type"] == "workspace" and m["id"] == "toy"))
        self.assertEqual(desc["live"]["instrument_url"], "/robots/toy/ui/instrument.js")
        self.assertEqual(desc["training"]["jobs"][0]["kind"], "spin")
        self.assertEqual(desc["tune_groups"], [{"title": "Driving", "params": ["max_speed_mm_s"]}])
        self.assertFalse(desc["sim"]["available"])  # no sim file: degrades, never crashes
        self.assertIn("not written yet", desc["sim"]["error"])
        self.assertEqual(desc["firmware"]["status"], "planned")
        await self.ui.wait(self.after(n, lambda m: m["type"] == "log" and "sim unavailable" in m["text"]))
        # train resolves against the active workspace's JOBS and stores into its data dir
        await self.ui.send(type="train", kind="spin", config={"turns": 5})
        done = await self.ui.wait(lambda m: m["type"] == "train" and m["status"] in ("done", "failed"), 20)
        self.assertEqual((done["status"], done["robot"], done["result"]["turns"]), ("done", "toy", 5))
        self.assertEqual(Path(done["result"]["file"]).parent, self.data / "workspaces" / "toy" / "train")
        await self.ui.send(type="train", kind="lqr", config={})  # Flamy's job: not here
        bad = await self.ui.wait(lambda m: m["type"] == "train" and m["kind"] == "lqr")
        self.assertEqual(bad["status"], "failed")

    async def test_http_whitelist(self) -> None:
        port = self.studio._http.port
        loop = asyncio.get_running_loop()

        def get(path):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}") as r:
                    return r.status, r.headers.get("Content-Type"), r.read()
            except urllib.error.HTTPError as e:
                return e.code, None, b""

        ok = {"/robots/toy/ui/instrument.js": "text/javascript; charset=utf-8",
              "/robots/flamy/docs/ASSEMBLY.md": "text/markdown; charset=utf-8",
              "/robots/rover/docs/WIRING.md": "text/markdown; charset=utf-8",
              "/robots/crab/cad/renders/crab_front34.png": "image/png",
              "/assets/robots/flamy/cad/renders/flamy_front34.png": "image/png"}
        for path, ctype in ok.items():
            status, got, body = await loop.run_in_executor(None, get, path)
            self.assertEqual((status, got), (200, ctype), path)
            self.assertTrue(body)
        for bad in ("/robots/toy/docs/secret.yaml", "/robots/toy/robot.yaml", "/robots/toy/secret.txt",
                    "/robots/flamy/robot.yaml", "/robots/flamy/sim/flamy_sim.py", "/robots/flamy/training/jobs.py",
                    "/robots/flamy/docs/../robot.yaml", "/robots/flamy/docs/%2e%2e/robot.yaml",
                    "/robots/flamy/cad/renders/../../robot.yaml", "/robots/%2e%2e/robots/flamy/docs/ASSEMBLY.md",
                    "/robots/flamy/firmware/platformio.ini", "/robots/nope/docs/ASSEMBLY.md",
                    "/robots/flamy/docs/.hidden.md", "/assets/robots/flamy/docs/ASSEMBLY.md"):
            status, _, _ = await loop.run_in_executor(None, get, bad)
            self.assertEqual(status, 404, bad)

    async def test_http_cad_model(self) -> None:
        """The Overview's CAD view: urdf/*.urdf and meshes/*.stl are served read-only, nothing else nearby."""
        port = self.studio._http.port
        loop = asyncio.get_running_loop()

        def get(path, method="GET"):
            try:
                req = urllib.request.Request(f"http://127.0.0.1:{port}{path}", method=method)
                with urllib.request.urlopen(req) as r:
                    return r.status, r.headers.get("Content-Type"), r.read()
            except urllib.error.HTTPError as e:
                return e.code, None, b""

        for rid in ROBOTS:
            desc = self.studio.workspaces[rid].descriptor("offline", (True, None))
            url = desc["hardware"]["urdf_url"]
            self.assertEqual(url, f"/robots/{rid}/urdf/{rid}.urdf")
            status, ctype, body = await loop.run_in_executor(None, get, url)
            self.assertEqual((status, ctype), (200, "application/xml; charset=utf-8"), url)
            self.assertIn(b"<robot", body)
            # every mesh the URDF names is reachable at /robots/<id>/meshes/<file> as binary STL
            names = set(re.findall(rb'filename="[^"]*?meshes/([\w.-]+\.stl)"', body))
            self.assertTrue(names, rid)
            for n in sorted(names):
                status, ctype, stl = await loop.run_in_executor(None, get, f"/robots/{rid}/meshes/{n.decode()}")
                self.assertEqual((status, ctype), (200, "model/stl"), n)
                self.assertEqual(len(stl), 84 + 50 * int.from_bytes(stl[80:84], "little"), n)  # binary STL, complete
        self.assertIsNone(self.studio.workspaces["toy"].descriptor("offline", (False, None))["hardware"]["urdf_url"])
        status, _, body = await loop.run_in_executor(None, lambda: get("/robots/flamy/meshes/wheel.stl", "HEAD"))
        self.assertEqual((status, body), (200, b""))
        for bad in ("/robots/flamy/urdf/flamy.urdf.xacro", "/robots/flamy/urdf/flamy_properties.xacro",
                    "/robots/flamy/meshes/../robot.yaml", "/robots/flamy/meshes/%2e%2e/robot.yaml",
                    "/robots/flamy/meshes/..%2f..%2frobot.yaml", "/robots/flamy/urdf/../cad/Flamy.FCStd",
                    "/robots/flamy/meshes/%2e%2e/urdf/flamy.urdf", "/robots/flamy/mjcf/scene.xml",
                    "/robots/flamy/cad/build_flamy.py", "/robots/flamy/cad/mass_properties.json", "/robots/flamy/urdf/.hidden.urdf", "/robots/nope/urdf/nope.urdf",
                    "/robots/flamy/meshes/wheel.STL.py", "/assets/robots/flamy/meshes/wheel.stl",
                    "/robots/flamy/urdf/flamy.stl", "/robots/flamy/meshes/flamy.urdf"):
            status, _, _ = await loop.run_in_executor(None, get, bad)
            self.assertEqual(status, 404, bad)


class SessionRestoreTest(unittest.IsolatedAsyncioTestCase):
    async def test_reopens_last_workspace_and_cli_overrides(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d)
            repo = make_repo(tmp, toy=False)
            data = tmp / "data"

            def cfg(robot=None):
                return Config(http=False, ws_port=0, host="127.0.0.1", sim=False, robot_addr="none",
                              data_dir=data, repo_root=repo, sim_port=free_udp_port(), robot=robot)

            s = Studio(cfg())
            self.assertEqual(s.robot_id, "flamy")  # nothing saved yet: first in order
            await s.start()
            self.assertEqual(await s.switch_workspace("crab"), "ok")
            await s.stop()
            sess = json.loads((data / "workspaces" / "crab" / "session.json").read_text())
            self.assertTrue(sess["last_session"])
            self.assertEqual(Studio(cfg()).robot_id, "crab")           # reopens the last workspace
            self.assertEqual(Studio(cfg("rover")).robot_id, "rover")   # --robot overrides session.json
            self.assertEqual(Studio(cfg("dragon")).robot_id, "crab")   # unknown --robot: last session


if __name__ == "__main__":
    unittest.main()
