"""WS API smoke tests: a real Studio server (in-process) with the kinematic FakeSim behind UDP."""
import asyncio
import json
import os
import socket
import tempfile
import time
import unittest
import urllib.request
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio.server import REPO_ROOT, Config, Studio
from perceptx_studio.trainer import Trainer

from .fakes import FakeSim


def free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


class Client:
    def __init__(self, ws) -> None:
        self.ws = ws
        self.msgs = []
        self.task = asyncio.create_task(self._rx())

    async def _rx(self) -> None:
        async for raw in self.ws:
            self.msgs.append(json.loads(raw))

    async def send(self, **msg) -> None:
        await self.ws.send(json.dumps(msg))

    def of(self, t):
        return [m for m in self.msgs if m.get("type") == t]

    async def wait(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for m in reversed(self.msgs):
                if pred(m):
                    return m
            await asyncio.sleep(0.02)
        raise AssertionError("timed out waiting; last msgs: %r" % [m.get("type") for m in self.msgs[-15:]])

    async def close(self) -> None:
        await self.ws.close()
        self.task.cancel()


class StudioApiTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        (tmp / "repo").mkdir()
        os.symlink(REPO_ROOT / "robots", tmp / "repo" / "robots")
        web = tmp / "web"
        (web / "js").mkdir(parents=True)
        (web / "index.html").write_text("<!doctype html><title>t</title>")
        (web / "js" / "app.js").write_text("export const x = 1;")
        self.cfg = Config(http_port=0, ws_port=0, host="127.0.0.1", sim=True, robot_addr="none",
                          web_dir=web, data_dir=tmp / "data", repo_root=tmp / "repo",
                          sim_port=free_udp_port(), sim_factory=FakeSim)
        self.studio = Studio(self.cfg)
        await self.studio.start()
        self.url = f"ws://127.0.0.1:{self.studio.ws_port}"
        self.ui = Client(await connect(self.url + "/ui"))

    async def asyncTearDown(self) -> None:
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    async def test_hello_and_welcome(self) -> None:
        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        self.assertEqual(hello["robots"][0]["id"], "flamy")
        self.assertEqual(len(hello["params_schema"]), 37)  # FWP1 1-25 + kickstand 26-31 + front kickstand 32-34 + neck 35-37
        self.assertEqual(set(hello["params_schema"][0]), {"id", "name", "default", "min", "max"})
        for t in ("link", "sim", "phone", "recording", "places"):
            self.assertTrue(self.ui.of(t), t)
        link = await self.ui.wait(lambda m: m["type"] == "link" and m["connected"])
        self.assertEqual((link["target"], link["transport"]), ("sim", "udp"))
        await self.ui.wait(lambda m: m["type"] == "param" and m["name"] == "kp_pitch")
        await self.ui.wait(lambda m: m["type"] == "info" and m["board"] == "sim")
        sim = await self.ui.wait(lambda m: m["type"] == "sim" and m["realtime_factor"] > 0.5, 3)
        self.assertTrue(sim["running"])

    async def test_drive_balance_and_state_rate(self) -> None:
        await self.ui.send(type="arm", on=True)
        await self.ui.send(type="mode", mode="balance")
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "balancing")
        x0 = self.ui.of("state")[-1]["x_mm"]
        n0, t0 = len(self.ui.of("state")), time.monotonic()
        for _ in range(30):
            await self.ui.send(type="drive", v=0.3, w=0.0)
            await asyncio.sleep(0.05)
        st = self.ui.of("state")[-1]
        rate = (len(self.ui.of("state")) - n0) / (time.monotonic() - t0)
        self.assertGreater(st["x_mm"], x0 + 150)
        self.assertLessEqual(rate, 32)
        self.assertGreater(st["rx_hz"], 40)
        await asyncio.sleep(0.6)  # UI silent → robot TTL → setpoint 0
        self.assertEqual(self.ui.of("state")[-1]["cmd_v"], 0)
        await self.ui.send(type="estop")
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "estop")
        await self.ui.wait(lambda m: m["type"] == "log" and m["text"] == "E-STOP")

    async def test_imu_actuators_relay_and_record(self) -> None:
        await self.ui.send(type="record", on=True)
        rec = await self.ui.wait(lambda m: m["type"] == "recording" and m["active"])
        imu = await self.ui.wait(lambda m: m["type"] == "imu")
        act = await self.ui.wait(lambda m: m["type"] == "actuators")
        for k in ("t_ms", "ax", "ay", "az", "gx", "gy", "gz", "pitch", "roll", "accel_trust", "robot", "rx_hz"):
            self.assertIn(k, imu)
        self.assertAlmostEqual(imu["az"], 1.0)
        self.assertAlmostEqual(imu["pitch"], -2.0)
        for k in ("thrust_l", "thrust_r", "duty_l", "duty_r", "stand_deg", "stand_cmd_deg", "phase", "phase_name",
                  "skill_id", "skill", "skill_t_ms"):
            self.assertIn(k, act)
        self.assertEqual((act["phase_name"], act["skill"], act["stand_deg"]), ("balance", "none", 12.5))
        n0, t0 = len(self.ui.of("imu")), time.monotonic()
        await asyncio.sleep(1.0)
        self.assertLessEqual((len(self.ui.of("imu")) - n0) / (time.monotonic() - t0), 32)
        await self.ui.send(type="record", on=False)
        await self.ui.wait(lambda m: m["type"] == "recording" and not m["active"] and m["file"])
        kinds = {json.loads(l)["kind"] for l in Path(rec["file"]).read_text().splitlines()}
        self.assertTrue({"imu", "actuators", "state"} <= kinds, kinds)
        # a fresh UI gets the last ones in the welcome
        ui2 = Client(await connect(self.url + "/ui"))
        await ui2.wait(lambda m: m["type"] == "actuators")
        await ui2.close()

    async def test_stand_and_skill_commands(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "link" and m["connected"])
        sim = self.studio.sim.sim
        await self.ui.send(type="stand", mode="deploy", angle_deg=30)
        await self.ui.send(type="stand", mode="auto")
        await self.ui.send(type="skill", skill="turn_left", action="start", arg=45)
        await self.ui.send(type="skill", skill="drive_straight", arg=0.4)
        await self.ui.send(type="skill", skill="get_up", action="stop")
        end = time.monotonic() + 3
        while (len(sim.stand_cmds) < 2 or len(sim.skill_cmds) < 3) and time.monotonic() < end:
            await asyncio.sleep(0.05)
        self.assertEqual(sim.stand_cmds, [(1, 3000), (2, 0)])
        self.assertEqual(sim.skill_cmds, [(4, 1, 4500), (7, 1, 400), (2, 0, 0)])
        await self.ui.send(type="skill", skill="moonwalk")
        await self.ui.wait(lambda m: m["type"] == "log" and "unknown skill" in m["text"])
        await self.ui.send(type="stand", mode="deploy", angle_deg=75)
        await self.ui.wait(lambda m: m["type"] == "log" and "outside 1..60" in m["text"])
        await self.ui.send(type="skill", skill=40)
        await self.ui.wait(lambda m: m["type"] == "log" and "robot" in m["text"] and "skill" in m["text"])

    async def test_param_set_by_name(self) -> None:
        await self.ui.send(type="param_set", name="kp_pitch", value=0.5)
        await self.ui.wait(lambda m: m["type"] == "param" and m["id"] == 1 and abs(m["value"] - 0.5) < 1e-6)
        await self.ui.send(type="param_set", id=1, value=99)  # clamped by robot
        await self.ui.wait(lambda m: m["type"] == "param" and m["id"] == 1 and m["value"] == 5.0)

    async def test_record(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        await self.ui.send(type="record", on=True)
        rec = await self.ui.wait(lambda m: m["type"] == "recording" and m["active"])
        await self.ui.send(type="drive", v=0.1, w=0)
        await asyncio.sleep(0.5)
        await self.ui.send(type="record", on=False)
        await self.ui.wait(lambda m: m["type"] == "recording" and not m["active"] and m["file"])
        lines = [json.loads(l) for l in Path(rec["file"]).read_text().splitlines()]
        kinds = {l["kind"] for l in lines}
        self.assertTrue({"meta", "state", "cmd"} <= kinds, kinds)

    async def test_sim_actions(self) -> None:
        await self.ui.send(type="sim", action="push", force_n=3)
        await asyncio.sleep(0.2)
        self.assertEqual(self.studio.sim.sim.pushes, 1)
        await self.ui.send(type="sim", action="reset", scenario="heavy_phone")
        await asyncio.sleep(0.2)
        self.assertEqual(self.studio.sim.sim.phone_g, 214.0)
        await self.ui.send(type="sim", action="reset", scenario="flat_floor", phone_mass_g=150)
        m = await self.ui.wait(lambda m: m["type"] == "sim" and m["phone_mass_g"] == 150)
        self.assertEqual(m["scenario"], "flat_floor")
        await asyncio.sleep(0.2)
        self.assertEqual(self.studio.sim.sim.phone_g, 150.0)
        await self.ui.send(type="sim", action="stop")
        await self.ui.wait(lambda m: m["type"] == "sim" and not m["running"])
        await self.ui.wait(lambda m: m["type"] == "link" and not m["connected"], 3)
        await self.ui.send(type="sim", action="start")
        await self.ui.wait(lambda m: m["type"] == "link" and m["connected"], 3)

    async def test_places_and_studio_mission(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        await self.ui.send(type="place", action="add", name="Kitchen", x=0.5, y=0.0, yaw=0.0)
        pl = await self.ui.wait(lambda m: m["type"] == "places" and m["places"])
        pid = pl["places"][0]["id"]
        await self.ui.send(type="place", action="rename", id=pid, new_name="Front door")
        await self.ui.wait(lambda m: m["type"] == "places" and m["places"] and m["places"][0]["name"] == "Front door")
        self.assertIn("Front door", (Path(self.cfg.data_dir) / "shared" / "places.json").read_text())
        await self.ui.send(type="mission", action="start", text="go to the front door then turn around")
        done = await self.ui.wait(lambda m: m["type"] == "mission" and m["status"] in ("done", "failed"), 20)
        self.assertEqual(done["status"], "done", done)
        self.assertTrue(all(s["status"] == "done" for s in done["steps"]))
        st = self.ui.of("state")[-1]
        self.assertAlmostEqual(st["x_mm"], 500, delta=60)
        self.assertGreater(abs(st["heading_deg"]), 170)
        await self.ui.send(type="mission", action="start", text="dance the tango")
        bad = await self.ui.wait(lambda m: m["type"] == "mission" and m["title"] == "dance the tango")
        self.assertEqual(bad["status"], "failed")
        await self.ui.send(type="place", action="delete", name="front door")
        await self.ui.wait(lambda m: m["type"] == "places" and not m["places"])

    async def test_mission_abort(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        await self.ui.send(type="mission", action="start", text="drive forward 3 m")
        await self.ui.wait(lambda m: m["type"] == "mission" and m["status"] == "running")
        await asyncio.sleep(0.5)
        await self.ui.send(type="mission", action="abort")
        await self.ui.wait(lambda m: m["type"] == "mission" and m["status"] == "aborted")

    async def test_train_unknown_kind(self) -> None:
        await self.ui.send(type="train", kind="gait_search", config={})  # a crab job: not Flamy's
        m = await self.ui.wait(lambda m: m["type"] == "train")
        self.assertEqual((m["status"], m["robot"]), ("failed", "flamy"))
        self.assertIn("unknown kind", m["result"]["error"])

    async def test_phone_relay_and_via_phone_routing(self) -> None:
        phone = Client(await connect(self.url + "/phone"))
        await phone.send(type="hello", name="Test iPhone", model="iPhone14,5", app_version="0.1")
        await self.ui.wait(lambda m: m["type"] == "phone" and m["connected"] and m["name"] == "Test iPhone")
        await phone.send(type="phone_pose", x=1.0, y=0.0, z=0.2, yaw=0.5, tracking="normal")
        await phone.send(type="speech", role="user", text="hey flamy", final=True)
        await phone.send(type="log", level="info", text="brain up")
        await phone.send(type="phone", battery=0.8, thermal="nominal", brain_state="listening")
        await self.ui.wait(lambda m: m["type"] == "phone_pose" and m["tracking"] == "normal")
        await self.ui.wait(lambda m: m["type"] == "speech" and m["text"] == "hey flamy")
        await self.ui.wait(lambda m: m["type"] == "log" and m["source"] == "phone")
        await self.ui.wait(lambda m: m["type"] == "phone" and m["brain_state"] == "listening")
        # phone relays STATE showing it owns the robot → Studio routes via the phone
        for _ in range(5):
            await phone.send(type="state", t_ms=1, x_mm=4242, y_mm=0, heading_deg=0, state=3,
                             state_name="balancing", owner=1, src=3)
            await asyncio.sleep(0.04)
        await self.ui.wait(lambda m: m["type"] == "link" and m["transport"] == "via_phone")
        await self.ui.wait(lambda m: m["type"] == "state" and m["x_mm"] == 4242)
        await self.ui.send(type="drive", v=0.2, w=0.1)
        await self.ui.send(type="say", text="hello")
        await phone.send(type="state", t_ms=2, x_mm=4242, state=3, owner=1, src=3)
        await self.ui.send(type="estop")
        await phone.wait(lambda m: m["type"] == "drive" and m["v"] == 0.2)
        await phone.wait(lambda m: m["type"] == "say" and m["text"] == "hello")
        await phone.wait(lambda m: m["type"] == "estop")
        await self.ui.send(type="mission", action="start", text="check the front door")
        await phone.wait(lambda m: m["type"] == "mission" and m["action"] == "start")
        await phone.send(type="mission", id="x1", title="check the front door", status="done",
                         steps=[{"label": "look", "status": "done"}],
                         report={"text": "Open", "verdict": "open", "confidence": 0.92})
        await self.ui.wait(lambda m: m["type"] == "mission" and m["id"] == "x1")
        await phone.close()
        await self.ui.wait(lambda m: m["type"] == "phone" and not m["connected"])

    async def test_shared_face_and_face_displays(self) -> None:
        # welcome carries the face and (no) face displays, with the address to open on the phone
        f0 = await self.ui.wait(lambda m: m["type"] == "face")
        self.assertEqual((f0["expr"], f0["theme"], f0["robot"]), ("neutral", "classic", "flamy"))
        d0 = await self.ui.wait(lambda m: m["type"] == "face_displays")
        self.assertEqual(d0["displays"], [])
        self.assertTrue(all(u.endswith("/face.html") for u in d0["urls"]))
        # the phone screen connects: it gets the face only, and Studio windows see it listed
        face = Client(await connect(self.url + "/face"))
        try:
            await face.wait(lambda m: m["type"] == "face" and m["expr"] == "neutral")
            await face.send(type="hello", name="iPhone", standalone=True, w=844, h=390)
            d = await self.ui.wait(lambda m: m["type"] == "face_displays" and m["displays"]
                                   and m["displays"][0]["name"] == "iPhone")
            self.assertEqual((d["displays"][0]["standalone"], d["displays"][0]["w"]), (True, 844))
            # a face picked in Studio shows on the phone, in every Studio window, and for late joiners
            await self.ui.send(type="face", expr="love")
            got = await face.wait(lambda m: m["type"] == "face" and m["expr"] == "love")
            self.assertEqual((got["from"], got["orientation"]), ("studio", "landscape"))
            await self.ui.send(type="face", theme="neon")
            await face.wait(lambda m: m["type"] == "face" and m["theme"] == "neon" and m["expr"] == "love")
            ui2 = Client(await connect(self.url + "/ui"))
            await ui2.wait(lambda m: m["type"] == "face" and m["expr"] == "love" and m["theme"] == "neon")
            await ui2.close()
            # ... and the other way: a pick on the phone shows in Studio
            await face.send(type="face", expr="sleepy")
            back = await self.ui.wait(lambda m: m["type"] == "face" and m["expr"] == "sleepy")
            self.assertEqual(back["from"], "phone screen")
            # junk is refused and changes nothing; the phone screen gets no telemetry
            await face.send(type="face", expr="<b>")
            await self.ui.send(type="face", expr="no way")
            await self.ui.send(type="face")
            await face.send(type="ping")
            await face.wait(lambda m: m["type"] == "pong")
            self.assertEqual(self.studio.face["expr"], "sleepy")
            self.assertEqual({m["type"] for m in face.msgs}, {"face", "pong"})
            # the phone app's own emote also drives the shared face
            phone = Client(await connect(self.url + "/phone"))
            await phone.send(type="hello", name="t")
            await phone.send(type="emote", name="happy")
            got = await face.wait(lambda m: m["type"] == "face" and m["expr"] == "happy")
            self.assertEqual(got["from"], "phone")
            await phone.close()
            self.assertEqual(json.loads((self.studio.shared_dir / "face.json").read_text())["theme"], "neon")
        finally:
            await face.close()
        await self.ui.wait(lambda m: m["type"] == "face_displays" and not m["displays"]
                           and m is self.ui.of("face_displays")[-1])

    async def test_http_static(self) -> None:
        port = self.studio._http.port
        loop = asyncio.get_running_loop()

        def get(path):
            with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}") as r:
                return r.headers.get("Content-Type"), r.headers.get("Cache-Control"), r.read()

        ctype, cache, body = await loop.run_in_executor(None, get, "/js/app.js")
        self.assertTrue(ctype.startswith("text/javascript"))
        self.assertIn("no-store", cache)
        ctype, _, body = await loop.run_in_executor(None, get, "/")
        self.assertIn(b"<title>t</title>", body)
        _, _, body = await loop.run_in_executor(None, get, "/api/config")
        self.assertEqual(json.loads(body)["ws_port"], self.studio.ws_port)
        self.assertEqual(json.loads(body)["ws_face"], "/face")


FAKE_JOBS = (
    "import os\n"
    "def _run(kind):\n"
    "    def run(config, progress_cb):\n"
    "        for i in range(5):\n"
    "            print('noise on stdout')\n"
    "            progress_cb((i + 1) / 5, {'cost': 10 - i})\n"
    "        if kind == 'eval':\n"
    "            raise RuntimeError('boom')\n"
    "        return {'gains': {'kp_pitch': 0.3}, 'n': config.get('n'), 'm': config.get('m'), 'cwd': os.getcwd()}\n"
    "    return run\n"
    "JOBS = {'lqr': {'title': 'L', 'description': 'd', 'config': {'n': 1, 'm': 2}, 'run': _run('lqr')},\n"
    "        'eval': {'title': 'E', 'config': {}, 'run': _run('eval')}}\n")


class TrainerTest(unittest.IsolatedAsyncioTestCase):
    async def test_job_with_fake_jobs_py(self) -> None:
        from perceptx_studio.workspace import Workspace
        with tempfile.TemporaryDirectory() as d:
            root = Path(d)
            pkg = root / "robots" / "toy"
            (pkg / "training").mkdir(parents=True)
            (pkg / "training" / "jobs.py").write_text(FAKE_JOBS)
            ws = Workspace({"id": "toy", "name": "Toy"}, root, root / "data")
            self.assertEqual([j["kind"] for j in ws.job_list()], ["lqr", "eval"])
            msgs = []
            tr = Trainer(msgs.append, ws)
            tr.start("lqr", {"n": 3})
            tr.start("eval", {})
            tr.start("nope", {})
            for _ in range(200):
                if sum(m["status"] in ("done", "failed") for m in msgs) >= 3:
                    break
                await asyncio.sleep(0.05)
            final = {m["kind"]: m for m in msgs if m["status"] in ("done", "failed")}
            self.assertEqual(final["lqr"]["status"], "done")
            self.assertEqual((final["lqr"]["result"]["n"], final["lqr"]["result"]["m"]), (3, 2))  # defaults merged
            self.assertEqual(Path(final["lqr"]["result"]["cwd"]).resolve(), pkg.resolve())
            f = Path(final["lqr"]["result"]["file"])
            self.assertTrue(f.is_file())
            self.assertEqual(f.parent, root / "data" / "workspaces" / "toy" / "train")
            self.assertEqual(final["eval"]["status"], "failed")
            self.assertIn("boom", final["eval"]["result"]["error"])
            self.assertEqual(final["nope"]["status"], "failed")
            self.assertTrue(any(m["status"] == "running" and m["progress"] > 0 for m in msgs))
            hist = ws.training_history()
            self.assertEqual({h["kind"]: h["status"] for h in hist}, {"lqr": "done", "eval": "failed"})


if __name__ == "__main__":
    unittest.main()
