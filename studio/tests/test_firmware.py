"""Firmware tool (STUDIO_API.md "Firmware"): output parsing, ports, the build / upload / test / clean jobs
through the WS API with a fake pio, cancel, the single-job rule, upload refused while armed, the shared flock,
history, and the termios serial monitor on a pty pair."""
import asyncio
import fcntl
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio.firmware import new_summary, parse_line, parse_ports
from perceptx_studio.server import Config, Studio

from .test_server import Client, free_udp_port
from .test_workspaces import TOY_YAML

FAKE = Path(__file__).with_name("fake_pio.py")
INI = """[env]
platform = espressif32
[env:toy_env]
board = esp32-s3-devkitc-1
[env:toy_c3]
board = esp32-c3-devkitm-1
[env:native]
platform = native
"""


class ParseTest(unittest.TestCase):
    def test_ram_flash_lines(self) -> None:
        s = new_summary()
        parse_line(s, "RAM:   [=         ]  14.6% (used 47812 bytes from 327680 bytes)")
        parse_line(s, "\x1b[0mFlash: [==        ]  21.3% (used 1395281 bytes from 6553600 bytes)\x1b[0m")
        self.assertEqual((s["ram_pct"], s["ram_bytes"], s["ram_total"]), (14.6, 47812, 327680))
        self.assertEqual((s["flash_pct"], s["flash_bytes"]), (21.3, 1395281))
        self.assertIsNone(s["error"])

    def test_pio_test_summary(self) -> None:
        s = new_summary()
        parse_line(s, "============ 31 test cases: 2 failed, 27 succeeded in 00:00:02.360 ============")
        self.assertEqual((s["tests_passed"], s["tests_failed"]), (27, 2))
        s = new_summary()
        parse_line(s, "=== 12 test cases: 12 succeeded in 00:00:01.200 ===")
        self.assertEqual((s["tests_passed"], s["tests_failed"]), (12, 0))

    def test_unity_summaries_are_summed(self) -> None:
        s = new_summary()
        parse_line(s, "25 Tests 0 Failures 0 Ignored")
        parse_line(s, "8 Tests 1 Failures 0 Ignored")
        self.assertEqual((s["tests_passed"], s["tests_failed"]), (32, 1))

    def test_first_error_line(self) -> None:
        s = new_summary()
        parse_line(s, "Compiling foo.o")
        parse_line(s, "src/main.cpp:12:5: error: 'foo' was not declared in this scope")
        parse_line(s, "*** [x.o] Error 1")
        self.assertIn("'foo' was not declared", s["error"])
        s = new_summary()
        parse_line(s, "===== [SUCCESS] Took 3.14 seconds =====")
        self.assertIsNone(s["error"])

    def test_ports(self) -> None:
        raw = json.dumps([
            {"port": "/dev/ttyS0", "description": "n/a", "hwid": "n/a"},
            {"port": "/dev/ttyS1", "description": "n/a", "hwid": "n/a"},
            {"port": "/dev/ttyUSB3", "description": "FT232R", "hwid": "USB VID:PID=0403:6001 SER=A1"},
            {"port": "/dev/ttyUSB0", "description": "CP2102", "hwid": "USB VID:PID=10C4:EA60 SER=1"},
            {"port": "/dev/ttyACM0", "description": "USB JTAG", "hwid": "USB VID:PID=303A:1001"},
            {"port": "/dev/ttyUSB1", "description": "USB Serial", "hwid": "USB VID:PID=1A86:7523"},
        ])
        ports, hidden = parse_ports(raw)
        self.assertEqual(hidden, 2)
        self.assertEqual([p["port"] for p in ports], ["/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyUSB1", "/dev/ttyUSB3"])
        self.assertEqual([p["likely_esp32"] for p in ports], [True, True, True, False])
        self.assertEqual(ports[1]["chip"], "CP210x")
        self.assertEqual(ports[2]["chip"], "CH340")
        self.assertEqual((ports[0]["vid"], ports[0]["pid"]), ("303a", "1001"))
        self.assertEqual(parse_ports("not json"), ([], 0))


class FirmwareApiTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        tmp = Path(self.tmp.name)
        pkg = tmp / "repo" / "robots" / "toy"
        (pkg / "firmware" / "src").mkdir(parents=True)
        (pkg / "robot.yaml").write_text(TOY_YAML)
        (pkg / "firmware" / "platformio.ini").write_text(INI)
        self.pio = tmp / "pio"
        self.pio.write_text(f"#!/bin/sh\nexec {sys.executable} {FAKE} \"$@\"\n")
        self.pio.chmod(0o755)
        self.argv_log = tmp / "argv.log"
        os.environ["FAKE_PIO_LOG"] = str(self.argv_log)
        os.environ["FAKE_PIO_MODE"] = "ok"
        self.lock = tmp / "pio.lock"
        web = tmp / "web"
        web.mkdir()
        (web / "index.html").write_text("<!doctype html><title>t</title>")
        self.cfg = Config(http_port=0, ws_port=0, host="127.0.0.1", http=False, robot_addr="none", robot="toy",
                          web_dir=web, data_dir=tmp / "data", repo_root=tmp / "repo", sim_port=free_udp_port(),
                          pio=str(self.pio), pio_lock=str(self.lock))
        self.studio = Studio(self.cfg)
        await self.studio.start()
        self.ui = Client(await connect(f"ws://127.0.0.1:{self.studio.ws_port}/ui"))
        await self.ui.wait(lambda m: m.get("type") == "firmware")

    async def asyncTearDown(self) -> None:
        os.environ.pop("FAKE_PIO_LOG", None)
        os.environ.pop("FAKE_PIO_MODE", None)
        await self.ui.close()
        await self.studio.stop()
        self.tmp.cleanup()

    async def job(self, status, timeout=10.0, action=None):
        return await self.ui.wait(lambda m: m.get("type") == "firmware_job" and m.get("status") == status
                                  and (action is None or m.get("action") == action), timeout)

    def argvs(self):
        if not self.argv_log.exists():
            return []
        return [json.loads(l) for l in self.argv_log.read_text().splitlines()]

    async def test_firmware_message_has_envs_and_history(self) -> None:
        m = self.ui.of("firmware")[-1]
        self.assertEqual(m["robot"], "toy")
        self.assertIn("toy_env", m["envs"])
        self.assertEqual(m["history"], [])
        self.assertIsNone(m["job"])
        self.assertEqual(m["pio_path"], str(self.pio))
        self.assertTrue(m["has_native_tests"])
        self.assertFalse(m["monitor"]["open"])

    async def test_build_success_streams_and_parses(self) -> None:
        await self.ui.send(type="firmware", action="build", env="toy_env")
        done = await self.job("done")
        self.assertEqual(done["action"], "build")
        self.assertEqual(done["env"], "toy_env")
        self.assertEqual(done["exit_code"], 0)
        s = done["summary"]
        self.assertEqual((s["ram_pct"], s["ram_bytes"], s["flash_pct"], s["flash_bytes"]), (14.6, 47812, 21.3, 1395281))
        self.assertTrue(done["started"] and done["finished"])
        self.assertTrue(any(m["status"] == "running" for m in self.ui.of("firmware_job")))
        lines = [m["line"] for m in self.ui.of("firmware_log") if m.get("job_id") == done["job_id"]]
        self.assertTrue(any("Linking" in l for l in lines))
        self.assertTrue(any(l.startswith("$ cd ") for l in lines))
        self.assertEqual(self.argvs()[-1]["argv"], ["run", "-e", "toy_env"])
        # history: persisted, broadcast, and in the next `firmware` message
        hist = json.loads((self.cfg.data_dir / "workspaces" / "toy" / "firmware" / "history.json").read_text())
        self.assertEqual(hist[0]["job_id"], done["job_id"])
        await self.ui.wait(lambda m: m.get("type") == "firmware_history" and m["history"][0]["status"] == "done")
        await self.ui.send(type="firmware", action="status")
        st = await self.ui.wait(lambda m: m.get("type") == "firmware" and m.get("history"))
        self.assertEqual(st["job"]["job_id"], done["job_id"])

    async def test_build_failure(self) -> None:
        os.environ["FAKE_PIO_MODE"] = "fail"
        await self.ui.send(type="firmware", action="build", env="toy_c3")
        f = await self.job("failed")
        self.assertEqual(f["exit_code"], 1)
        self.assertIn("was not declared", f["summary"]["error"])
        self.assertIsNone(f["summary"]["ram_pct"])
        err = [m for m in self.ui.of("firmware_log") if m.get("stream") == "stderr"]
        self.assertTrue(err)

    async def test_unknown_env_refused(self) -> None:
        await self.ui.send(type="firmware", action="build", env="nope")
        r = await self.job("refused")
        self.assertIn("unknown env", r["reason"])

    async def test_native_tests(self) -> None:
        await self.ui.send(type="firmware", action="test")
        d = await self.job("done")
        self.assertEqual((d["env"], d["summary"]["tests_passed"], d["summary"]["tests_failed"]), ("native", 12, 0))
        self.assertEqual(self.argvs()[-1]["argv"], ["test", "-e", "native"])
        os.environ["FAKE_PIO_MODE"] = "testfail"
        await self.ui.send(type="firmware", action="test")
        f = await self.job("failed")
        self.assertEqual((f["summary"]["tests_passed"], f["summary"]["tests_failed"]), (11, 1))

    async def test_clean(self) -> None:
        await self.ui.send(type="firmware", action="clean", env="toy_env")
        await self.job("done", action="clean")
        self.assertEqual(self.argvs()[-1]["argv"], ["run", "-e", "toy_env", "-t", "clean"])

    async def test_cancel_kills_the_process_group(self) -> None:
        os.environ["FAKE_PIO_MODE"] = "slow"
        await self.ui.send(type="firmware", action="build", env="toy_env")
        await self.ui.wait(lambda m: m.get("type") == "firmware_log" and "file2.cpp" in m.get("line", ""))
        pid = self.argvs()[-1]["pid"]
        await self.ui.send(type="firmware", action="cancel")
        c = await self.job("cancelled")
        self.assertIsNotNone(c["finished"])
        with self.assertRaises(ProcessLookupError):
            os.kill(pid, 0)
        self.assertFalse(self.studio.firmware.busy)

    async def test_one_job_at_a_time(self) -> None:
        os.environ["FAKE_PIO_MODE"] = "slow"
        await self.ui.send(type="firmware", action="build", env="toy_env")
        await self.job("running")
        await self.ui.send(type="firmware", action="test")
        r = await self.job("refused")
        self.assertIn("one firmware job at a time", r["reason"])
        await self.ui.send(type="firmware", action="cancel")
        await self.job("cancelled")

    async def test_upload_refused_while_armed(self) -> None:
        self.studio.armed = lambda: True
        await self.ui.send(type="firmware", action="upload", env="toy_env", port="/dev/ttyUSB0")
        r = await self.job("refused")
        self.assertIn("Disarm", r["reason"])
        self.assertEqual(self.argvs(), [])
        self.studio.armed = lambda: False
        await self.ui.send(type="firmware", action="upload", env="toy_env", port="/dev/ttyUSB0")
        d = await self.job("done", action="upload")
        self.assertEqual(d["port"], "/dev/ttyUSB0")
        self.assertEqual(self.argvs()[-1]["argv"], ["run", "-e", "toy_env", "-t", "upload", "--upload-port",
                                                    "/dev/ttyUSB0"])
        logs = [m["line"] for m in self.ui.of("firmware_log") if m.get("job_id") == d["job_id"]]
        self.assertIn("Writing at 0x00020000... (100 %)", logs)   # \r progress keeps the last frame

    async def test_waits_for_the_shared_lock(self) -> None:
        fd = os.open(self.lock, os.O_RDWR | os.O_CREAT)
        fcntl.flock(fd, fcntl.LOCK_EX)
        try:
            await self.ui.send(type="firmware", action="build", env="toy_env")
            w = await self.ui.wait(lambda m: m.get("type") == "firmware_job" and m.get("waiting_lock"))
            await asyncio.sleep(0.5)
            self.assertEqual(self.argvs(), [])           # pio did not start while the lock is held
            self.assertEqual(w["status"], "running")
        finally:
            fcntl.flock(fd, fcntl.LOCK_UN)
            os.close(fd)
        await self.job("done")

    async def test_ports(self) -> None:
        await self.ui.send(type="firmware", action="ports")
        m = await self.ui.wait(lambda m: m.get("type") == "firmware_ports")
        self.assertEqual(m["hidden"], 1)
        self.assertEqual([p["port"] for p in m["ports"]], ["/dev/ttyACM0", "/dev/ttyUSB0", "/dev/ttyUSB1"])
        self.assertTrue(m["ports"][0]["likely_esp32"] and not m["ports"][2]["likely_esp32"])

    async def test_serial_monitor_on_a_pty(self) -> None:
        master, slave = os.openpty()
        name = os.ttyname(slave)
        try:
            await self.ui.send(type="firmware", action="monitor", port=name, baud=115200)
            o = await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and m.get("open"))
            self.assertEqual((o["port"], o["baud"]), (name, 115200))
            os.write(master, b"boot: flamy fw 0.3\r\nIMU ok\nprompt> ")
            rx = []

            def got(m):
                if m.get("type") == "firmware_serial" and m["dir"] == "rx":
                    rx.extend(x for x in m["lines"] if x not in rx)
                return "prompt> " in rx
            await self.ui.wait(got)
            self.assertEqual(rx[:2], ["boot: flamy fw 0.3", "IMU ok"])
            await self.ui.send(type="firmware", action="send", line="status")
            await self.ui.wait(lambda m: m.get("type") == "firmware_serial" and m["dir"] == "tx")
            data = b""
            for _ in range(50):
                try:
                    data += os.read(master, 100)
                except BlockingIOError:
                    pass
                if b"\n" in data:
                    break
                await asyncio.sleep(0.02)
            self.assertEqual(data, b"status\n")
            # an upload closes the monitor first, then reopens it
            await self.ui.send(type="firmware", action="upload", env="toy_env", port=name)
            await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and not m["open"]
                               and m.get("error") == "closed for the upload")
            await self.job("done", action="upload")
            await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and m["open"]
                               and self.ui.msgs.index(m) > len(self.ui.msgs) - 40, timeout=5)
            await self.ui.send(type="firmware", action="stop")
            await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and not m["open"] and not m["error"])
            self.assertFalse(self.studio.firmware.monitor.open)
        finally:
            self.studio.firmware.monitor_stop()
            os.close(master)
            os.close(slave)

    async def test_monitor_bad_port(self) -> None:
        await self.ui.send(type="firmware", action="monitor", port="/dev/does-not-exist", baud=115200)
        m = await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and m.get("error"))
        self.assertIn("cannot open", m["error"])
        await self.ui.send(type="firmware", action="monitor", port="/dev/null", baud=115200)
        m = await self.ui.wait(lambda m: m.get("type") == "firmware_monitor" and "not a serial port" in (m.get("error") or ""))


if __name__ == "__main__":
    unittest.main()
