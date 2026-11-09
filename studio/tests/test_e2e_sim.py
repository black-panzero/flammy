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


if __name__ == "__main__":
    unittest.main()
