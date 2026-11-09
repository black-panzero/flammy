"""End-to-end: `python3 -m perceptx_studio --sim --robot rover|crab` with the real MuJoCo sims, driven over /ui:
arm → ACTIVE, drive 2 s, odometry moves, JOINTS relayed with manifest names. Also a live robot switch.
Skipped per robot while its sim (studio/perceptx_studio/sims/<id>.py + MJCF) is not ready."""
import asyncio
import json
import os
import signal
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from websockets.asyncio.client import connect

from perceptx_studio.sims import sim_status

from .test_e2e_sim import free_port, socket

STUDIO = Path(__file__).resolve().parents[1]


class _Server:
    def __init__(self, robot: str) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.ws_port = free_port()
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "perceptx_studio", "--sim", "--robot", robot, "--host", "127.0.0.1",
             "--robot-addr", "none", "--http-port", str(free_port()), "--ws-port", str(self.ws_port),
             "--sim-port", str(free_port(socket.SOCK_DGRAM)), "--data-dir", self.tmp.name],
            cwd=STUDIO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    def stop(self) -> str:
        self.proc.send_signal(signal.SIGINT)
        try:
            out, _ = self.proc.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            out, _ = self.proc.communicate()
        self.tmp.cleanup()
        if os.environ.get("E2E_VERBOSE"):
            print(out)
        return out


class _Ui:
    def __init__(self) -> None:
        self.msgs = []

    async def open(self, port: int) -> None:
        for _ in range(150):
            try:
                self.ws = await connect(f"ws://127.0.0.1:{port}/ui", max_size=8 << 20)
                break
            except OSError:
                await asyncio.sleep(0.1)
        else:
            raise AssertionError("server did not come up")
        self.task = asyncio.create_task(self._rx())

    async def _rx(self) -> None:
        async for raw in self.ws:
            self.msgs.append(json.loads(raw))

    async def send(self, **m) -> None:
        await self.ws.send(json.dumps(m))

    def last(self, t):
        return next((m for m in reversed(self.msgs) if m["type"] == t), None)

    async def wait(self, pred, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            for m in reversed(self.msgs):
                if pred(m):
                    return m
            await asyncio.sleep(0.05)
        raise AssertionError("timed out; last: %r" % [m.get("type") for m in self.msgs[-12:]])

    async def close(self) -> None:
        await self.ws.close()
        self.task.cancel()


class EndToEndMultiRobot(unittest.IsolatedAsyncioTestCase):
    async def _drive(self, robot: str, cmd: dict, axis: str) -> None:
        ok, why = sim_status(robot)
        if not ok:
            self.skipTest(f"{robot} sim not ready: {why}")
        srv = _Server(robot)
        ui = _Ui()
        try:
            await ui.open(srv.ws_port)
            hello = await ui.wait(lambda m: m["type"] == "hello")
            self.assertEqual(hello["active_robot"], robot)
            st = await ui.wait(lambda m: m["type"] == "state", 20)
            self.assertEqual(st["src"], 4)
            await ui.send(type="arm", on=True)
            await ui.wait(lambda m: m["type"] == "state" and m["state_name"] == "active", 10)
            await asyncio.sleep(0.5)
            start = ui.last("state")
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end:
                await ui.send(type="drive", **cmd)
                await asyncio.sleep(0.05)
            last = ui.last("state")
            self.assertEqual(last["state_name"], "active", last)
            moved = last[axis] - start[axis]
            self.assertGreater(moved, 40, f"{robot}: {axis} {start[axis]} -> {last[axis]}")
            j = ui.last("joints")
            self.assertIsNotNone(j, "no joints relayed")
            names = next(m for m in ui.msgs if m["type"] == "robot")["joints"]
            self.assertEqual(j["names"], names)
            self.assertEqual(len(j["angles_rad"]), len(names))
            n = len([m for m in ui.msgs if m["type"] == "joints"])
            self.assertGreater(n, 20)
            print(f"\n  e2e {robot}: ACTIVE, {axis} +{moved:.0f} mm in 2 s, {n} joints msgs "
                  f"({len(names)} joints), pitch {last['pitch_deg']:+.1f}°", file=sys.stderr)
        finally:
            await ui.close()
            out = srv.stop()
        self.assertEqual(srv.proc.returncode, 0, out[-2000:])

    async def test_rover_drives(self) -> None:
        await self._drive("rover", {"v": 0.25, "w": 0.0}, "x_mm")

    async def test_crab_strafes(self) -> None:
        await self._drive("crab", {"v": 0.0, "vy": 0.12, "w": 0.0}, "y_mm")

    async def test_switch_flamy_to_crab_live(self) -> None:
        for rid in ("flamy", "crab"):
            ok, why = sim_status(rid)
            if not ok:
                self.skipTest(f"{rid} sim not ready: {why}")
        srv = _Server("flamy")
        ui = _Ui()
        try:
            await ui.open(srv.ws_port)
            await ui.wait(lambda m: m["type"] == "state", 20)
            n = len(ui.msgs)
            await ui.send(type="robot", action="select", id="crab")
            await ui.wait(lambda m: m in ui.msgs[n:] and m["type"] == "link" and m["connected"] and m.get("robot") == "crab", 20)
            await ui.wait(lambda m: m in ui.msgs[n:] and m["type"] == "param" and m["name"] == "gait", 10)
            await ui.wait(lambda m: m in ui.msgs[n:] and m["type"] == "joints" and m["robot"] == "crab", 10)
        finally:
            await ui.close()
            out = srv.stop()
        self.assertEqual(srv.proc.returncode, 0, out[-2000:])


if __name__ == "__main__":
    unittest.main()
