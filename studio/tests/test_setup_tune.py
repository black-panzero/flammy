"""W4 Setup + Tune backend: setup skills end-to-end against the real rover / crab sims, `needs:` refusals,
the check-expression parser, auto-pass persistence, and param snapshots (save / restore / diff / export / import /
apply_result). Skipped per robot while its sim is unavailable."""
import asyncio
import json
import tempfile
import unittest
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio import setup as S
from perceptx_studio.server import REPO_ROOT, Config, Studio
from perceptx_studio.sims import sim_status
from perceptx_studio.tune import TuneError, TuneStore
from perceptx_studio.workspace import Workspace, discover

from .test_server import Client, free_udp_port

NAMES = S.allowed_names(["servo_scan", "imu_check"], ["gait", "max_speed_mm_s"])


class CheckParserTest(unittest.TestCase):
    NS = {"state": "idle", "faults": [], "vbat_mv": 7400, "pitch_deg": 0.4, "link": "real", "connected": True,
          "servo_scan.pass": True, "param.gait": 0}

    def ok(self, expr):
        return S.evaluate(S.compile_check(expr, NAMES), self.NS)

    def test_valid(self):
        self.assertTrue(self.ok("state != 'boot' and 'imu' not in faults"))
        self.assertTrue(self.ok("vbat_mv > 7000"))
        self.assertTrue(self.ok("servo_scan.pass"))
        self.assertTrue(self.ok('state in ["idle", "active"]'))
        self.assertTrue(self.ok("-1 < pitch_deg < 1 and not (vbat_mv < 6600)"))
        self.assertTrue(self.ok("param.gait == 0 or false"))
        self.assertTrue(self.ok("vbat_mv / 2 >= 3700.0"))
        self.assertFalse(self.ok("link == 'sim'"))

    def test_rejects(self):
        for bad in ("__import__('os')", "state.__class__", "faults.__len__", "faults.count", "len(faults)",
                    "servo_scan.pass()", "vbat_mv[0]", "open", "x.y.z", "lambda: 1", "1 +", "(vbat_mv > 1",
                    "vbat_mv > 1; 2", "a = 1", "'a' * 10 ** 9", "state if 1 else 2", "_secret", "servo_scan._x",
                    "1e9", ""):
            with self.subTest(bad=bad), self.assertRaises(S.CheckError):
                S.compile_check(bad, NAMES)

    def test_status(self):
        self.assertEqual(S.run_check("vbat_mv > 7000", {"vbat_mv": 7400}, NAMES)[0], "pass")
        self.assertEqual(S.run_check("vbat_mv > 7000", {"vbat_mv": 6000}, NAMES)[0], "fail")
        self.assertEqual(S.run_check("vbat_mv > 7000", {}, NAMES)[0], "unknown")       # no telemetry yet
        st, err = S.run_check("vbat_mv.real", {}, NAMES)
        self.assertEqual(st, "unknown")
        self.assertIn("attribute", err)
        self.assertEqual(S.run_check("state > 3", {"state": "idle"}, NAMES)[0], "unknown")   # type error

    def test_manifest_checks_compile(self):
        for rid, ws in discover(REPO_ROOT, Path(tempfile.mkdtemp())).items():
            for step, expr in ws.setup_checks().items():
                with self.subTest(robot=rid, step=step):
                    S.compile_check(expr, ws.check_names())


class SkillRunTest(unittest.TestCase):
    SPEC = {"name": "servo_scan", "id": 65, "arg": 0, "title": "Scan", "needs": ["disarmed"], "timeout_s": 5,
            "expect": 18}

    def test_lines_items_done(self):
        r = S.SkillRun("crab", self.SPEC, "scan", "sim")
        self.assertFalse(r.feed("skill servo_scan start"))
        self.assertFalse(r.feed("servo 7 id=7 joint=leg2_coxa pos=2048 volt=12.1 temp=31 ok"))
        self.assertEqual(r.message()["result"]["total"], 18)            # while running: expected item count
        self.assertFalse(r.feed("servo 11 id=11 pos=2048 volt=11.9 temp=72 FAIL - over temperature"))
        self.assertTrue(r.feed("skill servo_scan done PASS 18/18 servos answer"))
        m = r.message()
        self.assertEqual((m["result"]["passed"], m["result"]["failed"], m["result"]["total"]), (1, 1, 18))
        self.assertEqual(m["result"]["items"][1]["note"], "over temperature")
        self.assertEqual((m["status"], m["step"], m["action"]), ("done", "scan", "skill.servo_scan"))
        self.assertTrue(m["result"]["pass"])
        self.assertEqual(m["result"]["items"][0], {"label": "servo 7", "kind": "servo", "id": 7, "joint": "leg2_coxa",
                                                  "pos": 2048, "volt": 12.1, "temp": 31, "verdict": "ok"})
        self.assertEqual(m["result"]["summary"], "18/18 servos answer")

    def test_fail_and_refusal(self):
        r = S.SkillRun("crab", self.SPEC, None, "real")
        r.feed("skill servo_scan done FAIL 17/18 ok, check id 4")
        self.assertEqual(r.status, "failed")
        r = S.SkillRun("rover", {**self.SPEC, "name": "suspension_check"}, None, "real")
        r.ack(1)
        r.feed("suspension_check is a manual check on the hardware: swing each bogie by hand")
        self.assertTrue(r.settle(grace_s=0))
        self.assertEqual(r.status, "refused")
        self.assertIn("manual check", r.result["summary"])

    def test_needs(self):
        idle, active = {"state_name": "idle"}, {"state_name": "active"}
        spec = {"needs": ["disarmed", "lifted"]}
        self.assertIn("No robot", S.check_needs(spec, None, False, True)[0])
        self.assertIn("Disarm", S.check_needs(spec, active, True, True)[0])
        self.assertIn("E-stop", S.check_needs(spec, {"state_name": "estop"}, True, True)[0])
        self.assertEqual(S.check_needs(spec, idle, True, False)[1], True)        # lifted: ask to confirm
        self.assertIsNone(S.check_needs(spec, idle, True, True))
        self.assertIn("Arm", S.check_needs({"needs": ["armed"]}, idle, True, False)[0])


class TuneStoreTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.ws = discover(REPO_ROOT, Path(self.tmp.name))["rover"]
        self.store = TuneStore(self.ws)

    def tearDown(self):
        self.tmp.cleanup()

    def test_list_is_newest_first_even_for_back_to_back_saves(self):
        """Saves a few microseconds apart used to share a file time and come back in either order."""
        names = [f"s{i:02d}" for i in range(25)]
        for n in names:
            self.store.save(n, {"max_speed_mm_s": 350})
        self.assertEqual([s["name"] for s in self.store.list()], names[::-1])

    def test_round_trip(self):
        a = self.store.save("base", {"max_speed_mm_s": 350, "turn_slip_gain": 1.6, "friction": 1.0})
        b = self.store.save("fast", {"max_speed_mm_s": 500, "turn_slip_gain": 1.6})
        self.assertEqual(a["count"], 2)                    # sim-only key dropped
        self.assertEqual([s["name"] for s in self.store.list()][:2], ["fast", "base"])
        d = self.store.diff(self.store.resolve(b["id"], {})[1], self.store.resolve(a["id"], {})[1])
        self.assertEqual([(r["name"], r["a"], r["b"], r["delta"]) for r in d["rows"]],
                         [("max_speed_mm_s", 500.0, 350.0, -150.0)])
        vs_def = self.store.diff(self.store.resolve(b["id"], {})[1], self.store.resolve("defaults", {})[1])
        self.assertEqual(vs_def["rows"][0]["group"], "Driving")
        data = json.loads(json.dumps(self.store.export(b["id"], {})))
        self.assertEqual((data["format"], data["robot"], data["params"]["max_speed_mm_s"]),
                         ("perceptx-params", "rover", 500.0))
        snap, skipped = self.store.import_(data, "imported")
        self.assertEqual((snap["count"], skipped), (2, []))
        back = self.store.get(snap["id"])
        self.assertEqual(back["source"], "import")
        self.assertEqual(self.store.diff(self.store.resolve(snap["id"], {})[1],
                                         self.store.resolve(b["id"], {})[1])["changed"], 0)
        with self.assertRaises(TuneError):
            self.store.import_({**data, "robot": "crab"})
        with self.assertRaises(TuneError):
            self.store.get("../setup")
        self.store.delete(a["id"])
        self.assertNotIn(a["id"], [s["id"] for s in self.store.list()])

    def test_legacy_param_save_file(self):
        from perceptx_studio.workspace import write_json
        write_json(self.ws.data_dir / "params" / "20260101-120000.json",
                   {"robot": "rover", "t": "2026-01-01T12:00:00", "params": {"max_speed_mm_s": 300}})
        s = self.store.list()[0]
        self.assertEqual((s["source"], s["count"]), ("param_save", 1))


class _SimStudio(unittest.IsolatedAsyncioTestCase):
    ROBOT = "rover"

    async def asyncSetUp(self):
        ok, why = sim_status(self.ROBOT)
        if not ok:
            self.skipTest(f"{self.ROBOT} sim not ready: {why}")
        self.tmp = tempfile.TemporaryDirectory()
        self.data = Path(self.tmp.name) / "data"
        self.studio = Studio(Config(http=False, http_port=0, ws_port=0, host="127.0.0.1", sim=True,
                                    robot_addr="none", robot=self.ROBOT, data_dir=self.data,
                                    sim_port=free_udp_port()))
        await self.studio.start()
        self.ui = Client(await connect(f"ws://127.0.0.1:{self.studio.ws_port}/ui", max_size=8 << 20))
        await self.ui.wait(lambda m: m.get("type") == "state" and m.get("state_name") == "idle", 20)
        await self.ui.wait(lambda m: m.get("type") == "param", 10)

    async def asyncTearDown(self):
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    async def run_skill(self, name, timeout=30.0, **extra):
        """These tests drive the sim robot, so skills run in the Simulate & Train context unless told otherwise."""
        extra.setdefault("context", "sim")
        n0 = len(self.ui.msgs)
        await self.ui.send(type="action", name=f"skill.{name}", **extra)

        def fin(m):
            return m.get("type") == "setup_action" and m.get("action") == f"skill.{name}" and \
                m["status"] in ("done", "failed", "refused")
        end = asyncio.get_running_loop().time() + timeout
        while asyncio.get_running_loop().time() < end:
            hit = [m for m in self.ui.msgs[n0:] if fin(m)]
            if hit:
                return hit[-1], [m for m in self.ui.msgs[n0:] if m.get("type") == "setup_action"]
            await asyncio.sleep(0.05)
        raise AssertionError(f"skill {name} did not finish")


class RoverSetupTest(_SimStudio):
    ROBOT = "rover"

    async def test_channel_test_and_needs(self):
        m, _ = await self.run_skill("channel_test")                        # needs: lifted -> confirm first
        self.assertEqual(m["status"], "refused")
        self.assertTrue(m["needs_confirm"])
        m, msgs = await self.run_skill("channel_test", confirm=True, step="chan")
        self.assertEqual(m["status"], "done", m)
        self.assertEqual(m["context"], "sim")
        self.assertEqual(msgs[0]["status"], "running")
        chans = [ln for ln in m["lines"] if ln.startswith("ch ")]
        self.assertEqual(len(chans), 8, m["lines"])
        self.assertEqual([it["name"] for it in m["result"]["items"]],
                         ["lff", "lfr", "lrf", "lrr", "rff", "rfr", "rrf", "rrr"])
        self.assertTrue(all(it["verdict"] == "ok" and it["dir"] == "fwd_back" for it in m["result"]["items"]))
        self.assertEqual((m["result"]["passed"], m["result"]["failed"], m["result"]["total"]), (8, 0, 8))
        self.assertIsNone(m["step"])                                      # a sim run never belongs to a Setup step
        # armed -> refused before anything is sent
        await self.ui.send(type="arm", on=True)
        await self.ui.wait(lambda x: x.get("type") == "state" and x.get("state_name") == "active", 10)
        m, _ = await self.run_skill("imu_check")
        self.assertEqual(m["status"], "refused")
        self.assertIn("Disarm", m["reason"])
        await self.ui.send(type="arm", on=False)

    async def test_setup_is_hardware_only(self):
        """Setup (default context) refuses on the sim link; the same skill runs on the sim from Simulate & Train
        (context sim), is stored, but never evaluates or ticks a Setup step."""
        m, _ = await self.run_skill("imu_check", step="imuchk", context="setup")
        self.assertEqual(m["status"], "refused")
        self.assertIn("physical robot", m["reason"])
        m, _ = await self.run_skill("imu_check")
        self.assertEqual((m["status"], m["context"]), ("done", "sim"), m)
        self.assertTrue(m["result"]["pass"])
        self.assertTrue(m["lines"][0].startswith("imu pitch_deg="))
        ws = self.studio.active
        self.assertTrue(Workspace(ws.manifest, REPO_ROOT, self.data).skill_results()["imu_check"]["pass"])
        setup = await self.ui.wait(lambda x: x.get("type") == "setup", 5)
        steps = {s["id"]: s for s in setup["steps"]}
        self.assertEqual((steps["imuchk"]["check_status"], steps["imuchk"]["done"]), ("unknown", False))
        self.assertEqual((steps["batt"]["check_status"], steps["batt"]["done"]), ("unknown", False))

    async def test_snapshots_restore_apply_result(self):
        send, ui = self.ui.send, self.ui

        async def ask(t, **msg):
            n0 = len(ui.msgs)
            await send(type="tune", **msg)
            for _ in range(250):
                hit = [m for m in ui.msgs[n0:] if m.get("type") == t and
                       (t != "tune_result" or m.get("action") == msg["action"])]
                if hit:
                    return hit[0]
                await asyncio.sleep(0.02)
            raise AssertionError(f"no {t} for {msg}")
        base = (await ask("tune_result", action="save", name="base"))["snapshot"]
        await send(type="param_set", name="max_speed_mm_s", value=500)
        await ui.wait(lambda m: m.get("type") == "param" and m["name"] == "max_speed_mm_s" and m["value"] == 500)
        d = await ask("tune_diff", action="diff", a="live", b=base["id"])
        self.assertEqual([(r["name"], r["a"], r["b"]) for r in d["rows"]], [("max_speed_mm_s", 500.0, 350.0)])
        exp = await ask("tune_result", action="export", id="live")
        self.assertTrue(exp["filename"].endswith(".json"))
        r = await ask("tune_result", action="restore", id=base["id"])
        self.assertTrue(r["ok"])
        await ui.wait(lambda m: m.get("type") == "param" and m["name"] == "max_speed_mm_s" and m["value"] == 350)
        imp = await ask("tune_result", action="import", data=exp["data"], name="fast import")
        d = await ask("tune_diff", action="diff", a=imp["snapshot"]["id"], b="defaults")
        self.assertEqual([r["name"] for r in d["rows"]], ["max_speed_mm_s"])
        d = await ask("tune_diff", action="diff", name="fast import", against="@default")   # the UI's form
        self.assertEqual([r["name"] for r in d["rows"]], ["max_speed_mm_s"])
        d = await ask("tune_diff", action="diff", name="@robot", against="base")
        self.assertEqual(d["changed"], 0)
        snaps = await ask("tune_snapshots", action="snapshots")
        self.assertEqual({"base", "fast import"}, {s["name"] for s in snaps["snapshots"]} & {"base", "fast import"})
        # apply a training result's params
        from perceptx_studio.workspace import write_json
        write_json(self.studio.active.data_dir / "train" / "job7.json",
                   {"job_id": "job7", "kind": "eval", "result": {"params": {"max_speed_mm_s": 420, "friction": 0.8}}})
        hist = self.studio.active.training_history()
        self.assertEqual(hist[0]["params"], {"max_speed_mm_s": 420, "friction": 0.8})
        r = await ask("tune_result", action="apply_result", job_id="job7")
        self.assertEqual((r["ok"], r["applied"], r["skipped"]), (True, 1, ["friction"]), r)
        self.assertIsNotNone(r["backup"])
        await ui.wait(lambda m: m.get("type") == "param" and m["name"] == "max_speed_mm_s" and m["value"] == 420)
        self.assertFalse((await ask("tune_result", action="restore", id="nope"))["ok"])

    async def test_descriptor_has_skills_and_charts(self):
        d = next(m for m in self.ui.msgs if m.get("type") == "workspace")
        self.assertEqual({s["name"]: s["id"] for s in d["skills"]},
                         {"imu_check": 64, "channel_test": 65, "suspension_check": 66})
        self.assertTrue(d["tune_charts"] and d["tune_charts"][0]["series"])
        sk = {s["name"]: s for s in d["skills"]}
        self.assertEqual(sk["channel_test"]["expect"], 8)
        self.assertEqual(sk["imu_check"]["ranges"]["noise_dps"], [0.0, 0.5])
        chan = next(s for s in d["setup"]["steps"] if s["id"] == "chan")
        self.assertEqual(chan["skill"]["needs"], ["disarmed", "lifted"])


class CrabSetupTest(_SimStudio):
    ROBOT = "crab"

    async def test_servo_scan(self):
        m, msgs = await self.run_skill("servo_scan", step="scan")
        self.assertEqual(m["status"], "done", m)
        servos = [ln for ln in m["lines"] if ln.startswith("servo ")]
        self.assertEqual(len(servos), 18)
        self.assertEqual((m["result"]["passed"], m["result"]["total"]), (18, 18))
        items = m["result"]["items"]
        self.assertEqual([it["id"] for it in items], list(range(1, 19)))
        for it in items:
            self.assertTrue(0 <= it["pos"] < 4096 and 9 < it["volt"] < 13.5 and 15 < it["temp"] < 60, it)
        self.assertGreater(len(msgs), 3)                              # streamed while running
        st = await self.ui.wait(lambda x: x.get("type") == "setup", 5)
        scan = next(s for s in st["steps"] if s["id"] == "scan")
        self.assertEqual((scan.get("check_status"), scan["done"]), ("unknown", False))  # sim never feeds Setup

    async def test_unknown_and_zero_pose_needs(self):
        await self.ui.send(type="action", name="skill.fly", context="sim")
        m = await self.ui.wait(lambda x: x.get("type") == "setup_action" and x["action"] == "skill.fly")
        self.assertEqual(m["status"], "refused")
        m, _ = await self.run_skill("zero_pose")
        self.assertTrue(m["needs_confirm"])
        m, _ = await self.run_skill("zero_pose", confirm=True, arg=1)
        self.assertEqual(m["status"], "done", m)


if __name__ == "__main__":
    unittest.main()
