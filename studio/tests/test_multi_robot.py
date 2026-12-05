"""Multi-robot Studio: robot switching, manifest params, DRIVE3 forwarding, JOINTS relay, terrain,
graceful "sim unavailable", CAD render assets. Real server in-process, kinematic fakes behind UDP."""
import asyncio
import os
import tempfile
import unittest
import urllib.error
import urllib.request
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio import protocol as P, registry
from perceptx_studio.server import REPO_ROOT, Config, Studio
from perceptx_studio.sims import load_sim, sim_status, SimUnavailable

from .fakes import FakeSim, FakeWalkerSim, walker_factory
from .test_server import Client, free_udp_port


class ManifestParamsTest(unittest.TestCase):
    def test_schema_per_robot(self) -> None:
        robots = {r["id"]: r for r in registry.load_robots(REPO_ROOT / "robots")}
        self.assertEqual([r["id"] for r in registry.load_robots(REPO_ROOT / "robots")][:3], ["flamy", "rover", "crab"])
        flamy = registry.params_schema(robots["flamy"])
        self.assertEqual(len(flamy), 44)  # FWP1 1-25 + kickstand 26-31 + front kickstand 32-34 + neck 35-37 + direct balance 38-41 + imu_cal 42 + dc_pulse_band 43 + k_accel_lean 44
        self.assertEqual(flamy, registry.params_schema())
        for rid in ("rover", "crab"):
            schema = registry.params_schema(robots[rid])
            self.assertTrue(schema, rid)
            self.assertTrue(all(32 <= p["id"] <= 127 for p in schema), rid)
            want = {p["name"]: p for p in robots[rid]["params"]}
            for p in schema:
                self.assertEqual(p["default"], float(want[p["name"]]["default"]))
                self.assertEqual(registry.resolve_param(p["name"], schema), p["id"])
            with self.assertRaises(KeyError):
                registry.resolve_param("kp_pitch", schema)
            with self.assertRaises(KeyError):
                registry.resolve_param(1, schema)
        self.assertEqual(registry.resolve_param("gait", registry.params_schema(robots["crab"])), 32)

    def test_load_sim_from_manifest(self) -> None:
        ok, why = sim_status("flamy")
        self.assertTrue(ok, why)
        self.assertEqual(load_sim("nope").robot_id, "nope")
        with self.assertRaises(SimUnavailable):
            load_sim("nope")()
        for rid in ("rover", "crab"):
            ok, why = sim_status(rid)
            if not ok:  # not written yet: must fail with a clear, typed error, never an ImportError
                self.assertIsInstance(why, str)
                with self.assertRaises(SimUnavailable):
                    load_sim(rid)()


class MultiRobotApiTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        (tmp / "repo").mkdir()
        os.symlink(REPO_ROOT / "robots", tmp / "repo" / "robots")
        web = tmp / "web"
        web.mkdir()
        (web / "index.html").write_text("<!doctype html><title>t</title>")
        self.repo = tmp / "repo"
        self.cfg = Config(http_port=0, ws_port=0, host="127.0.0.1", sim=True, robot_addr="none", web_dir=web,
                          data_dir=tmp / "data", repo_root=self.repo, sim_port=free_udp_port(), sim_factory=FakeSim,
                          sim_factories={"rover": walker_factory("rover", self.repo),
                                         "crab": walker_factory("crab", self.repo)})
        self.studio = Studio(self.cfg)
        await self.studio.start()
        self.ui = Client(await connect(f"ws://127.0.0.1:{self.studio.ws_port}/ui"))

    async def asyncTearDown(self) -> None:
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    async def _select(self, rid: str) -> None:
        n = len(self.ui.msgs)
        after = lambda pred: (lambda m: m in self.ui.msgs[n:] and pred(m))
        await self.ui.send(type="robot", action="select", id=rid)
        await self.ui.wait(after(lambda m: m["type"] == "robot" and m["active"] == rid))
        await self.ui.wait(after(lambda m: m["type"] == "link" and m["connected"] and m.get("robot") == rid), 5)
        await self.ui.wait(after(lambda m: m["type"] == "sim" and m["running"] and m.get("robot") == rid))

    async def test_hello_lists_robots_and_active(self) -> None:
        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        self.assertEqual(hello["active_robot"], "flamy")
        self.assertEqual([r["id"] for r in hello["robots"]][:3], ["flamy", "rover", "crab"])
        self.assertTrue(all("sim_available" in r for r in hello["robots"]))
        self.assertEqual(len(hello["params_schema"]), 44)  # FWP1 1-25 + kickstand 26-31 + front kickstand 32-34 + neck 35-37 + direct balance 38-41 + imu_cal 42 + dc_pulse_band 43 + k_accel_lean 44
        robot = await self.ui.wait(lambda m: m["type"] == "robot")
        self.assertEqual((robot["active"], robot["holonomic"], robot["joints"]), ("flamy", False, ["stand_joint"]))  # A1 kickstand
        link = await self.ui.wait(lambda m: m["type"] == "link" and m["connected"])
        self.assertEqual(link["robot"], "flamy")

    async def test_switch_robot_params_and_joints(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        await self._select("rover")
        robot = [m for m in self.ui.of("robot") if m["active"] == "rover"][-1]
        self.assertFalse(robot["holonomic"])
        self.assertEqual(len(robot["joints"]), 12)
        self.assertEqual({p["id"] for p in robot["params_schema"]}, {32, 33, 34, 35, 36, 37})
        self.assertIsInstance(self.studio.sim.sim, FakeWalkerSim)
        # PARAM frames named from the rover manifest; param_set by name resolves against it
        await self.ui.wait(lambda m: m["type"] == "param" and m["id"] == 36 and m["name"] == "turn_slip_gain")
        await self.ui.send(type="param_set", name="turn_slip_gain", value=9)
        await self.ui.wait(lambda m: m["type"] == "param" and m["id"] == 36 and m["value"] == 3.0)
        n_err = len([m for m in self.ui.of("log") if m["level"] == "error"])
        await self.ui.send(type="param_set", name="kp_pitch", value=1)  # Flamy-only: rejected with a log
        await self.ui.wait(lambda m: m["type"] == "log" and "has no param" in m["text"])
        self.assertGreater(len([m for m in self.ui.of("log") if m["level"] == "error"]), n_err)
        # joints relayed with manifest names at <= 20 Hz
        j = await self.ui.wait(lambda m: m["type"] == "joints" and m["robot"] == "rover")
        self.assertEqual(j["names"][0], "left_front_bogie")
        self.assertEqual(len(j["angles_rad"]), 12)
        n0 = len(self.ui.of("joints"))
        await asyncio.sleep(1.0)
        self.assertLessEqual(len(self.ui.of("joints")) - n0, 22)
        self.assertGreater(len(self.ui.of("joints")) - n0, 10)
        # arm -> ACTIVE, skid-steer drive is plain DRIVE
        await self.ui.send(type="arm", on=True)
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "active")
        for _ in range(10):
            await self.ui.send(type="drive", v=0.2, w=0.0)
            await asyncio.sleep(0.05)
        sim = self.studio.sim.sim
        self.assertIn(P.DRIVE, sim.rx_types)
        self.assertNotIn(P.DRIVE3, sim.rx_types)
        st = await self.ui.wait(lambda m: m["type"] == "state" and m["x_mm"] > 50)
        self.assertEqual(st["state_name"], "active")
        # RTT probe uses a rover param (no "bad payload" ACK spam for Flamy's telem_hz)
        self.assertEqual(self.studio.link.rtt_param_id, 32)
        self.assertFalse([m for m in self.ui.of("log") if "bad payload: param_get" in m.get("text", "")])

    async def test_crab_drive3_strafe(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        await self._select("crab")
        robot = [m for m in self.ui.of("robot") if m["active"] == "crab"][-1]
        self.assertTrue(robot["holonomic"])
        self.assertEqual(len(robot["joints"]), 18)
        await self.ui.send(type="arm", on=True)
        await self.ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "active")
        for _ in range(12):
            await self.ui.send(type="drive", v=0.0, vy=0.12, w=0.0)
            await asyncio.sleep(0.05)
        sim = self.studio.sim.sim
        self.assertIn(P.DRIVE3, sim.rx_types)
        self.assertNotIn(P.DRIVE, sim.rx_types)
        st = await self.ui.wait(lambda m: m["type"] == "state" and m["y_mm"] > 40)  # sideways, not forward
        self.assertLess(abs(st["x_mm"]), 10)
        # holonomic robot: even vy == 0 goes out as DRIVE3
        sim.rx_types.clear()
        await self.ui.send(type="drive", v=0.1, w=0.0)
        await asyncio.sleep(0.15)
        self.assertIn(P.DRIVE3, sim.rx_types)
        self.assertNotIn(P.DRIVE, sim.rx_types)
        await self.ui.wait(lambda m: m["type"] == "param" and m["name"] == "gait")

    async def test_flamy_strafe_request_is_drive3(self) -> None:
        await self.ui.wait(lambda m: m["type"] == "state")
        sent = []
        orig = self.studio.link.send
        self.studio.link.send = lambda t, p=b"", addr=None: (sent.append(t), orig(t, p, addr))[1]
        await self.ui.send(type="drive", v=0.1, w=0.0)
        await self.ui.send(type="drive", v=0.1, w=0.0, vy=0.05)
        await asyncio.sleep(0.1)
        self.assertIn(P.DRIVE, sent)
        self.assertIn(P.DRIVE3, sent)

    async def test_terrain_and_back_to_flamy(self) -> None:
        await self._select("rover")
        await self.ui.send(type="sim", action="terrain", name="rocks")
        await self.ui.wait(lambda m: m["type"] == "sim" and m["terrain"] == "rocks")
        await asyncio.sleep(0.1)
        self.assertEqual(self.studio.sim.sim.terrain, "rocks")
        await self.ui.send(type="sim", action="terrain", name="lava")
        await self.ui.wait(lambda m: m["type"] == "log" and "unknown terrain" in m["text"])
        await self._select("flamy")
        self.assertIsInstance(self.studio.sim.sim, FakeSim)
        hello_schema = [m for m in self.ui.of("robot") if m["active"] == "flamy"][-1]["params_schema"]
        self.assertEqual(len(hello_schema), 44)
        await self.ui.wait(lambda m: m["type"] == "param" and m["name"] == "kp_pitch")

    async def test_unavailable_sim_degrades(self) -> None:
        self.studio.cfg.sim_factories["crab"] = load_sim("nope", self.repo)  # stands in for "not written yet"
        await self.ui.wait(lambda m: m["type"] == "state")
        await self.ui.send(type="robot", action="select", id="crab")
        await self.ui.wait(lambda m: m["type"] == "robot" and m["active"] == "crab")
        await self.ui.wait(lambda m: m["type"] == "log" and "sim unavailable" in m["text"])
        sim = await self.ui.wait(lambda m: m["type"] == "sim" and m.get("robot") == "crab" and not m["running"])
        self.assertTrue(sim["error"])
        link = await self.ui.wait(lambda m: m["type"] == "link" and m.get("robot") == "crab")
        self.assertFalse(link["connected"])
        # still usable: switch back works, unknown robot is a logged error
        await self.ui.send(type="robot", action="select", id="dragon")
        await self.ui.wait(lambda m: m["type"] == "log" and "unknown robot" in m["text"])
        await self._select("flamy")

    async def test_render_assets(self) -> None:
        port = self.studio._http.port
        loop = asyncio.get_running_loop()

        def get(path):
            try:
                with urllib.request.urlopen(f"http://127.0.0.1:{port}{path}") as r:
                    return r.status, r.headers.get("Content-Type"), r.read()
            except urllib.error.HTTPError as e:
                return e.code, None, b""

        hello = await self.ui.wait(lambda m: m["type"] == "hello")
        flamy = hello["robots"][0]
        self.assertTrue(flamy["renders"])
        status, ctype, body = await loop.run_in_executor(None, get, flamy["renders"][0])
        self.assertEqual((status, ctype), (200, "image/png"))
        self.assertEqual(body[:4], b"\x89PNG")
        for bad in ("/assets/robots/flamy/robot.yaml", "/assets/robots/flamy/cad/renders/../../robot.yaml",
                    "/assets/robots/flamy/cad/build_flamy.py", "/assets/robots/%2e%2e/flamy/cad/renders/x.png"):
            status, _, _ = await loop.run_in_executor(None, get, bad)
            self.assertEqual(status, 404, bad)


if __name__ == "__main__":
    unittest.main()
