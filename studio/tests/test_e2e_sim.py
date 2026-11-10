"""End-to-end: `python3 -m perceptx_studio --sim --robot flamy` with the real MuJoCo FlamySim
(robots/flamy/sim/flamy_sim.py), driven over /ui. Skipped when the sim or mujoco is not present."""
import asyncio
import importlib.util
import json
import os
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

from websockets.asyncio.client import connect

STUDIO = Path(__file__).resolve().parents[1]
HAVE_SIM = (STUDIO.parent / "robots" / "flamy" / "sim" / "flamy_sim.py").is_file() and importlib.util.find_spec("mujoco")


def free_port(kind=socket.SOCK_STREAM) -> int:
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


@unittest.skipUnless(HAVE_SIM, "flamy_sim.py / mujoco not available")
class EndToEndSim(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        self.tmp = tempfile.TemporaryDirectory()
        self.ws_port = free_port()
        self.proc = subprocess.Popen(
            [sys.executable, "-m", "perceptx_studio", "--sim", "--robot", "flamy", "--host", "127.0.0.1",
             "--http-port", str(free_port()), "--ws-port", str(self.ws_port),
             "--sim-port", str(free_port(socket.SOCK_DGRAM)), "--data-dir", self.tmp.name],
            cwd=STUDIO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    async def asyncTearDown(self) -> None:
        self.proc.send_signal(signal.SIGINT)
        try:
            out, _ = self.proc.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            out, _ = self.proc.communicate()
        if os.environ.get("E2E_VERBOSE"):
            print(out)
        self.tmp.cleanup()
        self.assertEqual(self.proc.returncode, 0, out[-2000:])

    async def test_arm_balance_drive(self) -> None:
        ws = None
        for _ in range(100):
            try:
                ws = await connect(f"ws://127.0.0.1:{self.ws_port}/ui")
                break
            except OSError:
                await asyncio.sleep(0.1)
        self.assertIsNotNone(ws, "server did not come up")
        states = []

        async def rx():
            async for raw in ws:
                m = json.loads(raw)
                if m["type"] == "state":
                    states.append(m)

        task = asyncio.create_task(rx())
        try:
            for _ in range(100):
                if states:
                    break
                await asyncio.sleep(0.1)
            self.assertTrue(states, "no STATE from sim")
            await ws.send(json.dumps({"type": "arm", "on": True}))
            await ws.send(json.dumps({"type": "mode", "mode": "balance"}))
            for _ in range(60):
                if states[-1]["state_name"] == "balancing":
                    break
                await asyncio.sleep(0.1)
            self.assertEqual(states[-1]["state_name"], "balancing", states[-1])
            await asyncio.sleep(1.0)
            x0 = states[-1]["x_mm"]
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end:
                await ws.send(json.dumps({"type": "drive", "v": 0.2, "w": 0.0}))
                await asyncio.sleep(0.05)
            last = states[-1]
            self.assertEqual(last["state_name"], "balancing", last)
            self.assertGreater(last["x_mm"], x0 + 100, f"x0={x0} last={last}")
            self.assertLess(abs(last["pitch_deg"]), 20)
        finally:
            await ws.close()
            task.cancel()

    async def _ui(self):
        for _ in range(100):
            try:
                return await connect(f"ws://127.0.0.1:{self.ws_port}/ui")
            except OSError:
                await asyncio.sleep(0.1)
        self.fail("server did not come up")

    async def test_fall_rest_arm_get_up_drive(self) -> None:
        """The user's bug: after a fall, disarm + arm must get Flamy back up (kickstand, PROTOCOL.md)."""
        ws = await self._ui()
        msgs = []

        async def rx():
            async for raw in ws:
                msgs.append(json.loads(raw))

        def last(t):
            for m in reversed(msgs):
                if m["type"] == t:
                    return m
            return None

        async def until(pred, timeout, what):
            end = time.monotonic() + timeout
            while time.monotonic() < end:
                st = last("state")
                if st and pred(st):
                    return st
                await asyncio.sleep(0.05)
            self.fail(f"timed out waiting for {what}; last state {last('state')}")

        task = asyncio.create_task(rx())
        try:
            await until(lambda s: True, 10, "telemetry")
            await ws.send(json.dumps({"type": "arm", "on": True}))
            await ws.send(json.dumps({"type": "mode", "mode": "balance"}))
            await until(lambda s: s["state_name"] == "balancing", 6, "balancing")
            await asyncio.sleep(1.0)
            # push it over backwards: the stand catches it -> resting, motors off
            await ws.send(json.dumps({"type": "sim", "action": "push", "force_n": -6.0, "duration_s": 0.3}))
            st = await until(lambda s: s["state_name"] == "resting", 8, "resting on the stand")
            self.assertLess(st["pitch_deg"], -30)
            act = last("actuators")
            self.assertIsNotNone(act, "no actuators relayed")
            self.assertGreater(act["stand_deg"], 30)
            self.assertIsNotNone(last("imu"))
            # disarm, arm -> it gets up by itself
            await ws.send(json.dumps({"type": "arm", "on": False}))
            await asyncio.sleep(0.5)
            await ws.send(json.dumps({"type": "arm", "on": True}))
            await until(lambda s: s["state_name"] == "getting_up", 3, "getting_up")
            st = await until(lambda s: s["state_name"] == "balancing", 15, "balancing after get-up")
            phases = {m["phase_name"] for m in msgs if m["type"] == "actuators"}
            self.assertTrue({"catch", "stand_push", "balance"} <= phases, phases)
            await asyncio.sleep(1.0)
            self.assertLess(abs(last("actuators")["stand_deg"]), 10)   # stand stowed again
            joints = last("joints")
            self.assertIsNotNone(joints)
            self.assertEqual(joints["names"], ["stand_joint"])
            # manual control again
            x0 = last("state")["x_mm"]
            t_end = time.monotonic() + 2.0
            while time.monotonic() < t_end:
                await ws.send(json.dumps({"type": "drive", "v": 0.2, "w": 0.0}))
                await asyncio.sleep(0.05)
            st = last("state")
            self.assertEqual(st["state_name"], "balancing", st)
            self.assertGreater(st["x_mm"], x0 + 100)
            # disarm while balancing -> rest down onto the stand
            await asyncio.sleep(0.8)
            await ws.send(json.dumps({"type": "arm", "on": False}))
            await until(lambda s: s["state_name"] == "lowering", 3, "lowering")
            st = await until(lambda s: s["state_name"] == "resting", 15, "resting after rest_down")
            self.assertLess(st["pitch_deg"], -30)
            logs = [m["text"] for m in msgs if m["type"] == "log" and m.get("source") == "robot"]
            self.assertTrue(any("got up" in t for t in logs), logs[-10:])
        finally:
            await ws.close()
            task.cancel()


if __name__ == "__main__":
    unittest.main()
