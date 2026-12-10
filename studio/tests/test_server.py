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


class TlsTest(unittest.IsolatedAsyncioTestCase):
    """The secure address the phone needs for its sensors: https + wss with Studio's own CA."""

    async def test_https_and_wss_with_own_ca(self) -> None:
        import ssl
        with tempfile.TemporaryDirectory() as d:
            tmp = Path(d)
            (tmp / "repo").mkdir()
            os.symlink(REPO_ROOT / "robots", tmp / "repo" / "robots")
            web = tmp / "web"
            web.mkdir()
            (web / "index.html").write_text("<!doctype html><title>t</title>")
            studio = Studio(Config(http_port=0, ws_port=0, https_port=0, wss_port=0, host="127.0.0.1", robot_addr="none",
                                   web_dir=web, data_dir=tmp / "data", repo_root=tmp / "repo", sim_port=free_udp_port()))
            await studio.start()
            try:
                self.assertIsNotNone(studio.tls)
                hp, wp = studio.tls["https_port"], studio.tls["wss_port"]
                loop = asyncio.get_running_loop()
                plain = f"http://127.0.0.1:{studio._http.port}"
                ca_pem = await loop.run_in_executor(None, lambda: urllib.request.urlopen(plain + "/ca.crt", timeout=5).read())
                self.assertIn(b"BEGIN CERTIFICATE", ca_pem)
                self.assertNotIn(b"PRIVATE", ca_pem)
                ctx = ssl.create_default_context(cadata=ca_pem.decode())       # trust only what the phone would install
                cfg = json.loads(await loop.run_in_executor(
                    None, lambda: urllib.request.urlopen(f"https://127.0.0.1:{hp}/api/config", timeout=5, context=ctx).read()))
                self.assertEqual((cfg["ws_scheme"], cfg["ws_port"]), ("wss", wp))
                cfg = json.loads(await loop.run_in_executor(
                    None, lambda: urllib.request.urlopen(plain + "/api/config", timeout=5).read()))
                self.assertEqual((cfg["ws_scheme"], cfg["https_port"]), ("ws", hp))
                face = Client(await connect(f"wss://127.0.0.1:{wp}/face", ssl=ctx))
                await face.wait(lambda m: m["type"] == "face")
                await face.close()
                with self.assertRaises(Exception):                              # an untrusting client is refused
                    await connect(f"wss://127.0.0.1:{wp}/face", ssl=ssl.create_default_context())
                self.assertEqual(oct((studio.shared_dir / "tls" / "ca.key").stat().st_mode)[-3:], "600")
                d2 = studio.face_displays_message()
                self.assertTrue(all(u.startswith("https://") for u in d2["secure_urls"]))
            finally:
                await studio.stop()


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
        self.assertEqual(len(hello["params_schema"]), 44)  # FWP1 1-25 + kickstand 26-31 + front kickstand 32-34 + neck 35-37 + direct balance 38-41 + imu_cal 42 + dc_pulse_band 43 + k_accel_lean 44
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

    async def test_map_path_plan_run_save(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        self.assertTrue(self.ui.of("paths") and self.ui.of("odom"))
        await self.ui.send(type="path", action="plan", req=7, cell=0.25, waypoints=[[0.5, 0], [0.5, 0.5]], blocked=[])
        p = await self.ui.wait(lambda m: m["type"] == "path_plan" and m.get("req") == 7)
        self.assertTrue(p["ok"], p)
        self.assertEqual(len(p["legs"]), 2)
        self.assertAlmostEqual(p["legs"][1]["turn_deg"], 90, delta=3)
        circ = p["geometry"]["circumference_mm"] / 1000
        self.assertAlmostEqual(p["legs"][1]["wheel_turns"], 0.5 / circ, places=2)
        await self.ui.send(type="path", action="save", name="L", cell=0.25, waypoints=[[0.5, 0], [0.5, 0.5]])
        saved = await self.ui.wait(lambda m: m["type"] == "paths" and m["paths"])
        self.assertEqual(saved["paths"][0]["name"], "L")
        self.assertTrue((Path(self.cfg.data_dir) / "workspaces" / "flamy" / "paths.json").exists())
        await self.ui.send(type="path", action="run", name="L", cell=0.25, waypoints=[[0.5, 0], [0.5, 0.5]])
        run = await self.ui.wait(lambda m: m["type"] == "mission" and m.get("path") and m["status"] == "running")
        self.assertEqual(len(run["steps"]), 3)
        done = await self.ui.wait(lambda m: m["type"] == "mission" and m.get("path")
                                  and m["status"] in ("done", "failed"), 30)
        self.assertEqual(done["status"], "done", done)
        self.assertEqual(done["path"]["leg"], 2)
        od = self.ui.of("odom")[-1]
        self.assertAlmostEqual(od["x"], 0.5, delta=0.06)
        self.assertAlmostEqual(od["y"], 0.5, delta=0.06)
        self.assertGreater(od["trip_m"], 0.9)
        self.assertGreater(od["revs_left"], 0.5)
        await self.ui.send(type="path", action="delete", id=saved["paths"][0]["id"])
        await self.ui.wait(lambda m: m["type"] == "paths" and not m["paths"])

    async def test_obstacle_on_the_path_is_driven_round(self) -> None:
        """A block painted on the map before the run, and an obstacle a sensor reports while the robot drives."""
        await self.ui.wait(lambda m: m["type"] == "state")
        self.assertEqual(self.ui.of("obstacles")[-1]["items"], [])
        wp = [[2.0, 0]]
        await self.ui.send(type="path", action="plan", req=9, cell=0.25, waypoints=wp, blocked=[[2, 0], [2, -1]])
        p = await self.ui.wait(lambda m: m["type"] == "path_plan" and m.get("req") == 9)
        self.assertTrue(p["ok"], p)
        self.assertEqual(p["true_route"][-1], [2.0, 0.0])
        self.assertEqual(len(p["diversions"]), 1)                     # leaves the drawn line and is back on it
        self.assertLess(p["diversions"][0]["to"][0], 2.0)
        self.assertTrue(any(lg["divert"] for lg in p["legs"]) and not p["legs"][-1]["divert"])
        await self.ui.send(type="path", action="run", cell=0.25, waypoints=wp, blocked=[[2, 0], [2, -1]])
        run = await self.ui.wait(lambda m: m["type"] == "mission" and m.get("path") and m["status"] == "running")
        n0 = len(run["path"]["legs"])
        # back on the line behind the first block: something is reported 0.35 m ahead of the robot
        await self.ui.wait(lambda m: m["type"] == "mission" and m.get("path") and m["path"]["leg"] == n0 - 1, 60)
        back_x = p["diversions"][0]["to"][0]
        await self.ui.wait(lambda m: m["type"] == "odom" and m["x"] > back_x + 0.08 and abs(m["heading_deg"]) < 6, 30)
        await self.ui.send(type="obstacle", action="add", frame="robot", x=0.45, y=0.0, w=0.2, source="test")
        ob = await self.ui.wait(lambda m: m["type"] == "obstacles" and m["items"])
        self.assertEqual(ob["items"][0]["source"], "test")
        self.assertAlmostEqual(ob["items"][0]["y"], 0.0, delta=0.08)
        done = await self.ui.wait(lambda m: m["type"] == "mission" and m.get("path")
                                  and m["status"] in ("done", "failed"), 90)
        self.assertEqual(done["status"], "done", done.get("report"))
        self.assertEqual(done["path"]["reroutes"], 1)
        self.assertEqual(len(done["path"]["diversions"]), 2)
        od = self.ui.of("odom")[-1]
        self.assertAlmostEqual(od["x"], 2.0, delta=0.08)
        self.assertAlmostEqual(od["y"], 0.0, delta=0.08)
        await self.ui.send(type="obstacle", action="clear")
        await self.ui.wait(lambda m: m["type"] == "obstacles" and not m["items"])

    async def test_odometry_calibration_and_zero(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "odom")
        await self.ui.send(type="odom", action="calibrate", commanded_m=1.0, measured_m=0.8)
        od = await self.ui.wait(lambda m: m["type"] == "odom" and abs(m["scale"] - 0.8) < 1e-6)
        self.assertEqual(od["calibration"]["measured_m"], 0.8)
        self.assertIn("0.8", (Path(self.cfg.data_dir) / "workspaces" / "flamy" / "odometry.json").read_text())
        await self.ui.send(type="odom", action="scale", value=1.0)
        await self.ui.wait(lambda m: m["type"] == "odom" and m["scale"] == 1.0)
        await self.ui.send(type="odom", action="zero")
        await self.ui.wait(lambda m: m["type"] == "odom" and m["x"] == 0 and m["y"] == 0 and m["trip_m"] >= 0)

    async def test_controller_buttons_are_kept_per_robot(self) -> None:
        first = await self.ui.wait(lambda m: m["type"] == "pad_profile")
        self.assertEqual((first["robot"], first["profile"]), ("flamy", None))
        prof = {"bindings": {"drive": "ly", "drive2": "ry"}, "invert": {"drive": True}, "deadzone": 0.1, "speed": "normal"}
        await self.ui.send(type="pad_profile", action="save", robot="flamy", profile=prof)
        await self.ui.send(type="pad_profile", action="get", robot="flamy")
        got = await self.ui.wait(lambda m: m["type"] == "pad_profile" and m["profile"])
        self.assertEqual(got["profile"]["bindings"], prof["bindings"])
        await self.ui.send(type="pad_profile", action="get", robot="rover")
        other = await self.ui.wait(lambda m: m["type"] == "pad_profile" and m["robot"] == "rover")
        self.assertIsNone(other["profile"])          # the rover keeps its own, still unset
        self.assertTrue((Path(self.cfg.data_dir) / "workspaces" / "flamy" / "controller.json").exists())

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
            self.assertLessEqual({m["type"] for m in face.msgs}, {"face", "pong", "face_look", "face_blink"})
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

    async def test_face_eyes_move_together_and_phone_sensors(self) -> None:
        face = Client(await connect(self.url + "/face"))
        try:
            await face.send(type="hello", name="iPhone", standalone=True, secure=True, w=844, h=390)
            # glances and blinks are decided once by Studio and reach the window and the phone as the same message
            b = await face.wait(lambda m: m["type"] == "face_blink", 12)
            await self.ui.wait(lambda m: m["type"] == "face_blink", 2)
            n = len(face.of("face_look"))
            look = await face.wait(lambda m: m["type"] == "face_look" and m is not face.of("face_look")[0]
                                   and len(face.of("face_look")) > n, 12)
            same = await self.ui.wait(lambda m: m["type"] == "face_look" and (m["x"], m["y"]) == (look["x"], look["y"]), 2)
            self.assertLessEqual(abs(same["x"]), 0.5)
            # follow: the pointer of one window moves the eyes of the phone (not echoed to the sender)
            await self.ui.send(type="face", look="follow")
            await face.wait(lambda m: m["type"] == "face" and m.get("look") == "follow")
            k = len(self.ui.of("face_look"))
            await self.ui.send(type="face_look", x=0.77, y=-3)
            got = await face.wait(lambda m: m["type"] == "face_look" and m["x"] == 0.77)
            self.assertEqual(got["y"], -1.0)
            await asyncio.sleep(0.2)
            self.assertFalse([m for m in self.ui.of("face_look")[k:] if m["x"] == 0.77])
            await self.ui.send(type="face", look="still")
            await face.wait(lambda m: m["type"] == "face_look" and (m["x"], m["y"]) == (0, 0) and m is face.of("face_look")[-1])
            await self.ui.send(type="face_blink")
            c = len(face.of("face_blink"))
            await face.wait(lambda m: m["type"] == "face_blink" and len(face.of("face_blink")) > c - 1)
            await self.ui.send(type="face", look="wander")
            # the phone reacts (shaken): shown everywhere, the shared face itself does not change
            await face.send(type="face_react", expr="dizzy", ms=900)
            r = await self.ui.wait(lambda m: m["type"] == "face_react")
            self.assertEqual((r["expr"], r["ms"], r["from"]), ("dizzy", 900, "phone screen"))
            await face.wait(lambda m: m["type"] == "face_react" and m["expr"] == "dizzy")
            self.assertEqual(self.studio.face["expr"], "neutral")
            # sensors: relayed as phone_sensors, the status shows on the display list, junk is dropped
            await face.send(type="sensors", status={"motion": "on", "camera": "on", "mic": "denied"},
                            motion={"ax": 0.01, "ay": -0.98, "az": 0.12, "shake": 0.03, "junk": [1, 2]},
                            att={"beta": 88.5, "gamma": 1.0, "heading": 271.0}, mic={"db": -41.2, "level": 0.31},
                            geo={"lat": 1.234567, "lon": 2.345678, "acc": 12.0}, evil={"x": 1})
            ps = await self.ui.wait(lambda m: m["type"] == "phone_sensors")
            self.assertEqual((ps["name"], ps["motion"]["ay"], ps["att"]["heading"], ps["mic"]["db"]),
                             ("iPhone", -0.98, 271.0, -41.2))
            self.assertIsNone(ps["motion"]["junk"])
            self.assertNotIn("evil", ps)
            d = await self.ui.wait(lambda m: m["type"] == "face_displays" and m["displays"]
                                   and m["displays"][0]["sensors"].get("camera") == "on")
            self.assertTrue(d["displays"][0]["secure"])
            # its camera shows up as the phone camera; a broken frame is dropped
            await face.send(type="frame", jpeg_b64="x" * 10, w=4, h=3)
            await face.send(type="frame", jpeg_b64="A" * 400, w=480, h=360, camera="front")
            fr = await self.ui.wait(lambda m: m["type"] == "phone_frame")
            self.assertEqual((fr["w"], fr["camera"], fr["source"], len(self.ui.of("phone_frame"))), (480, "front", "iPhone", 1))
            # say: with no phone app connected, the phone page speaks
            await self.ui.send(type="say", text="hello there")
            say = await face.wait(lambda m: m["type"] == "say")
            self.assertEqual(say["text"], "hello there")
            self.assertFalse((self.studio.shared_dir / "sensors.json").exists())
        finally:
            await face.close()

    async def _phone_app(self, **kw):
        ph = Client(await connect(self.url + "/ui"))
        await ph.wait(lambda m: m["type"] == "hello")
        await ph.send(type="client", role="phone", **{"name": "Test phone", "standalone": True, "secure": True,
                                                       "w": 390, "h": 844, "showing": "control", **kw})
        await self.ui.wait(lambda m: m["type"] == "phone" and any(w["role"] == "phone" for w in m.get("web", [])))
        return ph

    async def test_phone_app_client_filter_and_listing(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        p0 = self.ui.of("phone")[0]
        self.assertEqual((p0["connected"], p0["web"]), (False, []))
        ph = await self._phone_app(want=["state", "link", "face"])
        try:
            web = self.ui.of("phone")[-1]
            self.assertFalse(web["connected"])                     # `connected` stays the native app
            self.assertEqual(web["web"], [{"name": "Test phone", "addr": "127.0.0.1", "role": "phone", "standalone": True,
                                           "secure": True, "showing": "control", "sensors": {}}])
            self.assertEqual(self.studio.transport(), "udp")
            # only wanted types from here on, and state at 10 Hz (the desktop keeps its 30 Hz and everything)
            await asyncio.sleep(0.3)
            n_ph, n_ui, k_ph, k_ui, t0 = len(ph.msgs), len(self.ui.msgs), len(ph.of("state")), len(self.ui.of("state")), time.monotonic()
            await self.ui.send(type="face", expr="happy")
            await asyncio.sleep(1.5)
            dt = time.monotonic() - t0
            self.assertLessEqual({m["type"] for m in ph.msgs[n_ph:]}, {"state", "link", "face"})
            self.assertTrue([m for m in ph.msgs[n_ph:] if m["type"] == "face" and m["expr"] == "happy"])
            rate = (len(ph.of("state")) - k_ph) / dt
            self.assertTrue(4 <= rate <= 11, rate)
            self.assertGreater((len(self.ui.of("state")) - k_ui) / dt, rate * 1.4)   # ~30 Hz on a quiet machine
            self.assertTrue({"imu", "actuators"} <= {m["type"] for m in self.ui.msgs[n_ui:]})
            # an update: showing the face makes it a face display too; a face it picks is "phone screen"
            await ph.send(type="client", role="phone", showing="face", want=["face", "say"])
            d = await self.ui.wait(lambda m: m["type"] == "face_displays" and m["displays"])
            self.assertEqual((d["displays"][0]["name"], d["displays"][0]["role"], d["displays"][0]["w"]), ("Test phone", "phone", 390))
            await self.ui.wait(lambda m: m["type"] == "phone" and m["web"] and m["web"][0]["showing"] == "face")
            await ph.send(type="face", expr="sleepy")
            f = await self.ui.wait(lambda m: m["type"] == "face" and m["expr"] == "sleepy")
            self.assertEqual(f["from"], "phone screen")
            await self.ui.send(type="say", text="hi")
            await ph.wait(lambda m: m["type"] == "say" and m["text"] == "hi")
            # a /face display is listed next to it
            face = Client(await connect(self.url + "/face"))
            await face.send(type="hello", name="Old page")
            both = await self.ui.wait(lambda m: m["type"] == "phone" and len(m["web"]) == 2 and m["web"][1]["name"] == "Old page")
            self.assertEqual([w["role"] for w in both["web"]], ["phone", "face"])
            await face.close()
        finally:
            await ph.close()
        gone = await self.ui.wait(lambda m: m["type"] == "phone" and m["web"] == [] and m is self.ui.of("phone")[-1])
        self.assertFalse(gone["connected"])
        self.assertEqual(self.studio._ui_plain, self.studio.ui)

    async def test_phone_app_sensors_frame_and_nav(self) -> None:
        ph = await self._phone_app(want=["phone_nav"], showing="autopilot")
        try:
            await ph.send(type="sensors", status={"motion": "on", "camera": "on"}, motion={"ax": 0.5}, evil={"x": 1})
            ps = await self.ui.wait(lambda m: m["type"] == "phone_sensors")
            self.assertEqual((ps["name"], ps["motion"]["ax"]), ("Test phone", 0.5))
            self.assertNotIn("evil", ps)
            await self.ui.wait(lambda m: m["type"] == "phone" and m["web"] and m["web"][0]["sensors"].get("camera") == "on")
            dets = [{"label": "ball", "conf": 0.87, "box": [0.1, 0.2, 0.3, 0.4]}, {"label": "x" * 99, "conf": 7, "box": [0, 0, 1, 1]},
                    {"label": "bad", "box": [1, 2, 3]}, {"box": ["a", 0, 0, 0]}, "junk"] + [{"label": "n", "conf": 0.5, "box": [0, 0, 0.1, 0.1]}] * 40
            await ph.send(type="frame", jpeg_b64="A" * 400, w=320, h=240, camera="rear", detections=dets)
            fr = await self.ui.wait(lambda m: m["type"] == "phone_frame")
            self.assertEqual((fr["source"], fr["camera"], len(fr["detections"])), ("Test phone", "rear", 20))
            self.assertEqual(fr["detections"][0], {"label": "ball", "conf": 0.87, "box": [0.1, 0.2, 0.3, 0.4]})
            self.assertEqual((len(fr["detections"][1]["label"]), fr["detections"][1]["conf"]), (24, 1.0))
            await ph.send(type="nav", mode="explore", status="moving", reason="x" * 200, free=[0.8, "0.35", 5e9], blocked=0,
                          target={"x": 0.4, "y": 0.5, "junk": [1]}, v=0.123456, w="nan", extra=1)
            nav = await self.ui.wait(lambda m: m["type"] == "phone_nav")
            self.assertEqual((nav["name"], nav["mode"], nav["status"], nav["free"], nav["blocked"], nav["target"], nav["v"], nav["w"]),
                             ("Test phone", "explore", "moving", [0.8, 0.35, 100.0], False, {"x": 0.4, "y": 0.5}, 0.123, 0.0))
            self.assertEqual(len(nav["reason"]), 80)
            self.assertNotIn("extra", nav)
            ui2 = Client(await connect(self.url + "/ui"))                 # fresh: in the welcome
            await ui2.wait(lambda m: m["type"] == "phone_nav" and m["mode"] == "explore")
            await ui2.close()
            await asyncio.sleep(0.2)
            self.assertFalse(ph.of("phone_nav"))                          # not echoed to the sender
            # a desktop window may not send these
            await self.ui.send(type="nav", mode="follow")
            await self.ui.wait(lambda m: m["type"] == "log" and "unknown UI message type 'nav'" in m["text"])
            self.assertEqual(self.studio.phone_nav["mode"], "explore")
        finally:
            await ph.close()

    async def test_phone_app_drop_mid_drive_stops_the_robot(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "link" and m["connected"])
        sim, link = self.studio.sim.sim, self.studio.link
        ph = await self._phone_app(want=["state"])
        await ph.send(type="arm", on=True)
        await ph.send(type="mode", mode="balance")
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "balancing")
        for _ in range(8):
            await ph.send(type="drive", v=0.3, w=0.0)
            await asyncio.sleep(0.05)
        await self.ui.wait(lambda m: m["type"] == "state" and m["cmd_v"] == 300)
        self.assertEqual(sim.cmd, (0.3, 0.0))
        t0 = time.monotonic()
        ph.ws.transport.abort()                    # the socket just dies (no close handshake)
        ph.task.cancel()
        await self.ui.wait(lambda m: m["type"] == "log" and "disconnected while driving" in m["text"], 2)
        end = time.monotonic() + 0.25
        while sim.cmd != (0.0, 0.0) and time.monotonic() < end:
            await asyncio.sleep(0.01)
        # zero setpoint right away: well inside the 0.3 s re-send + 0.3 s ttl the robot would otherwise coast on
        self.assertEqual(sim.cmd, (0.0, 0.0))
        self.assertLess(time.monotonic() - t0, 0.3)
        self.assertEqual((link._drive, link._last_ui_drive), ((0.0, 0.0), 0.0))
        await self.ui.wait(lambda m: m["type"] == "state" and m["cmd_v"] == 0 and m is self.ui.of("state")[-1], 2)
        x = self.ui.of("state")[-1]["x_mm"]
        await asyncio.sleep(0.8)
        self.assertLess(abs(self.ui.of("state")[-1]["x_mm"] - x), 60)      # it only coasts to a stop
        # silent but still connected after a non-zero drive: stopped and logged too
        ph2 = await self._phone_app(want=[])
        try:
            await ph2.send(type="drive", v=0.2, w=0.0)
            await self.ui.wait(lambda m: m["type"] == "log" and "stopped sending drive" in m["text"], 2)
            # a desktop window that is driving is not cut off by a phone leaving
            await ph2.send(type="drive", v=0.2, w=0.0)
            await asyncio.sleep(0.05)
            n = len([m for m in self.ui.of("log") if "drive stopped" in m["text"]])
            for _ in range(4):
                await self.ui.send(type="drive", v=0.1, w=0.0)
                await asyncio.sleep(0.05)
        finally:
            await ph2.close()
        await self.ui.send(type="drive", v=0.1, w=0.0)
        await asyncio.sleep(0.15)
        self.assertEqual(link._drive, (100.0, 0.0))
        self.assertEqual(len([m for m in self.ui.of("log") if "drive stopped" in m["text"]]), n)

    async def test_discover_robots(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "link" and m["connected"])
        link = self.studio.link
        link.broadcast_addr, link.robot_port = "127.0.0.1", self.cfg.sim_port   # the "network" is the fake robot
        addr = link.addr
        t0 = time.monotonic()
        await self.ui.send(type="discover")
        await self.ui.send(type="discover")                                      # joins the running scan, no second one
        got = await self.ui.wait(lambda m: m["type"] == "discovered", 4)
        self.assertGreater(time.monotonic() - t0, 1.2)
        self.assertEqual(got["robots"], [{"addr": f"127.0.0.1:{self.cfg.sim_port}", "name": "Flamy-SIM", "board": "sim",
                                          "fw": "fake", "robot": "flamy"}])
        await asyncio.sleep(0.3)
        self.assertEqual(len(self.ui.of("discovered")), 1)                       # one answer per connection
        self.assertEqual(link.addr, addr)                                        # the live link was left alone
        self.assertTrue(link.connected)

    async def test_sessions_devices_roles_and_disconnect(self) -> None:
        import socket as so
        iphone = ("Mozilla/5.0 (iPhone; CPU iPhone OS 17_5 like Mac OS X) AppleWebKit/605.1.15 (KHTML, like Gecko) "
                  "Version/17.5 Mobile/15E148 Safari/604.1")
        edge = ("Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/141.0.0.0 "
                "Safari/537.36 Edg/141.0.0.0")
        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        s0 = await self.ui.wait(lambda m: m["type"] == "sessions")
        host, me = s0["sessions"][0], s0["sessions"][1]
        self.assertEqual((host["id"], host["kind"], host["role"], host["name"], host["computing"]),
                         ("studio", "host", "host", f"Studio on {so.gethostname()}", ["virtual robot"]))
        self.assertEqual((me["id"], me["kind"], me["role"], me["network"], me["secure"], me["browser"]),
                         (hello["session"], "studio", "viewer", "this PC", False, "Script"))
        self.assertIsNone(s0["brain"])
        # three devices: different browsers, different addresses
        win = Client(await connect(self.url + "/ui", user_agent_header=edge, local_addr=("127.0.0.2", 0)))
        ph = Client(await connect(self.url + "/ui", user_agent_header=iphone, local_addr=("127.0.0.3", 0)))
        face = Client(await connect(self.url + "/face", user_agent_header=iphone.replace(" Version/17.5", "").replace(" Safari/604.1", "")))
        try:
            await ph.send(type="client", role="phone", name="Dara's iPhone", showing="control", want=[])
            await face.send(type="hello", name="Docked phone")
            ph_id = (await ph.wait(lambda m: m["type"] == "hello"))["session"]

            def rows(m):
                return {r["id"]: r for r in m["sessions"]}
            got = await self.ui.wait(lambda m: m["type"] == "sessions" and len(m["sessions"]) == 5
                                     and rows(m)[ph_id]["kind"] == "phone" and any(r["name"] == "Docked phone" for r in m["sessions"]))
            by_kind = {(r["kind"], r["device"]): r for r in got["sessions"]}
            w, p, f = by_kind[("studio", "Windows PC")], by_kind[("phone", "iPhone")], by_kind[("face", "iPhone")]
            self.assertEqual((w["browser"], w["addr"], w["role"]), ("Edge 141", "127.0.0.2", "viewer"))
            self.assertEqual((p["browser"], p["addr"], p["name"], p["role"], p["id"]),
                             ("Safari 17", "127.0.0.3", "Dara's iPhone", "viewer", ph_id))
            self.assertEqual((f["browser"], f["role"], f["name"]), ("Home Screen app (iOS 17)", "face", "Docked phone"))
            self.assertEqual(len({r["id"] for r in got["sessions"]}), 5)
            self.assertLessEqual(abs(p["since"] - time.time()), 10)
            # roles follow what a device does: autopilot -> brain, the joystick -> controller, then viewer again
            for _ in range(6):
                await ph.send(type="nav", mode="explore", status="moving", free=[1, 1, 1], blocked=False)
                await asyncio.sleep(0.2)
            b = await self.ui.wait(lambda m: m["type"] == "sessions" and m["brain"] == ph_id)
            self.assertEqual((rows(b)[ph_id]["role"], rows(b)[ph_id]["computing"]), ("brain", ["perception", "navigation"]))
            await ph.send(type="nav", mode="off")
            for _ in range(6):
                await ph.send(type="drive", v=0.1, w=0.0)
                await asyncio.sleep(0.2)
            c = await self.ui.wait(lambda m: m["type"] == "sessions" and rows(m).get(ph_id, {}).get("role") == "controller")
            self.assertIsNone(c["brain"])
            await ph.send(type="drive", v=0, w=0)
            await self.ui.wait(lambda m: m["type"] == "sessions" and m is self.ui.of("sessions")[-1]
                               and rows(m).get(ph_id, {}).get("role") == "viewer", 6)
            n = len(self.ui.of("sessions"))
            await asyncio.sleep(2.5)                              # nothing changes: nothing is sent
            self.assertEqual(len(self.ui.of("sessions")), n)
            # a Studio mission is computed by the host
            await self.ui.send(type="mission", action="start", text="drive forward 3 m")
            await self.ui.wait(lambda m: m["type"] == "sessions" and "missions" in m["sessions"][0]["computing"], 6)
            await self.ui.send(type="mission", action="abort")
        finally:
            await ph.close()
            await win.close()
            await face.close()
        left = await self.ui.wait(lambda m: m["type"] == "sessions" and m is self.ui.of("sessions")[-1]
                                  and [r["id"] for r in m["sessions"]] == ["studio", hello["session"]])
        self.assertIsNone(left["brain"])
        self.assertEqual(len(self.studio.sessions), 1)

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
