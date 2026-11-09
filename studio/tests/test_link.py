"""RobotLink against a fake UDP robot: hello/heartbeat, DRIVE TTL behaviour, ESTOP ×3, discovery, RTT."""
import asyncio
import time
import unittest

from perceptx_studio import protocol as P
from perceptx_studio.link import RobotLink


class FakeRobot(asyncio.DatagramProtocol):
    def __init__(self) -> None:
        self.rx = []  # (t, Frame)
        self.transport = None

    def connection_made(self, transport) -> None:
        self.transport = transport

    def datagram_received(self, data, addr) -> None:
        fr = P.decode(data)
        self.rx.append((time.monotonic(), fr))
        reply = []
        if fr.type == P.HELLO:
            reply.append((P.INFO, P.info(0, 0, 0x03, "0.1.0", "Flamy-TEST")))
            reply.append((P.PARAM, P.param(1, 0.32)))
        elif fr.type == P.PARAM_GET:
            reply.append((P.PARAM, P.param(fr.payload[0], 50.0)))
        elif fr.type == P.HEARTBEAT:
            reply.append((P.STATE, P.State(state=3, owner=2).pack()))
        for t, p in reply:
            self.transport.sendto(P.encode(t, p, 0, P.SRC_ROBOT), addr)

    def of(self, t):
        return [(ts, f) for ts, f in self.rx if f.type == t]


class RobotLinkTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self) -> None:
        loop = asyncio.get_running_loop()
        self.tr, self.robot = await loop.create_datagram_endpoint(FakeRobot, local_addr=("127.0.0.1", 0))
        self.port = self.tr.get_extra_info("sockname")[1]
        self.frames = []
        self.link = RobotLink(lambda fr, a: self.frames.append(fr), robot_port=self.port,
                              broadcast_addr="127.0.0.1")

    async def asyncTearDown(self) -> None:
        await self.link.close()
        self.tr.close()

    async def test_connect_hello_heartbeat_params(self) -> None:
        await self.link.connect("real", f"127.0.0.1:{self.port}")
        await asyncio.sleep(1.3)
        self.assertTrue(self.robot.of(P.HELLO))
        hb = len(self.robot.of(P.HEARTBEAT))
        self.assertGreaterEqual(hb, 5)
        self.assertLessEqual(hb, 8)
        self.assertTrue(self.link.connected)
        self.assertEqual(self.link.info["name"], "Flamy-TEST")
        self.assertAlmostEqual(self.link.params[1], 0.32, places=5)
        self.assertIsNotNone(self.link.rtt_ms)
        self.assertTrue(any(f.type == P.STATE for f in self.frames))
        self.assertTrue(all(f.src == P.SRC_STUDIO for _, f in self.robot.rx))

    async def test_drive_resend_stops_when_ui_silent(self) -> None:
        await self.link.connect("real", f"127.0.0.1:{self.port}")
        await asyncio.sleep(0.1)
        for _ in range(10):  # UI holds the stick for 0.5 s at 20 Hz
            self.link.drive(200, -100)
            await asyncio.sleep(0.05)
        last_ui = time.monotonic()
        await asyncio.sleep(0.8)
        drives = self.robot.of(P.DRIVE)
        self.assertGreaterEqual(len(drives), 10)
        for _, f in drives:
            d = P.to_dict(f)
            self.assertEqual((d["v_mm_s"], d["w_mrad_s"], d["ttl_ms"]), (200, -100, 300))
        self.assertLess(drives[-1][0] - last_ui, 0.35, "drive kept being re-sent after UI went silent")

    async def test_drive_resent_on_slow_ui(self) -> None:
        await self.link.connect("real", f"127.0.0.1:{self.port}")
        self.link.drive(100, 0)
        await asyncio.sleep(0.28)  # one UI packet only → resends at ~100 ms until 300 ms
        n = len(self.robot.of(P.DRIVE))
        self.assertGreaterEqual(n, 2)
        self.assertLessEqual(n, 4)

    async def test_estop_three_times(self) -> None:
        await self.link.connect("real", f"127.0.0.1:{self.port}")
        self.link.drive(300, 0)
        self.link.estop()
        await asyncio.sleep(0.4)
        self.assertEqual(len(self.robot.of(P.ESTOP)), 3)
        drives = self.robot.of(P.DRIVE)
        est = self.robot.of(P.ESTOP)[0][0]
        self.assertFalse([t for t, _ in drives if t > est + 0.01], "drive re-sent after ESTOP")

    async def test_discovery(self) -> None:
        await self.link.connect("real", "auto")
        for _ in range(30):
            if self.link.connected:
                break
            await asyncio.sleep(0.05)
        self.assertTrue(self.link.connected)
        self.assertEqual(self.link.addr, ("127.0.0.1", self.port))


if __name__ == "__main__":
    unittest.main()
