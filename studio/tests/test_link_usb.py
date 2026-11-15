"""USB serial link pieces (perceptx_studio/link.py): COBS framing, addresses, the robot's Wi-Fi status line."""
import os
import random
import unittest

from perceptx_studio import protocol as P
from perceptx_studio.link import cobs_decode, parse_wifi_status, serial_port_of


class CobsTest(unittest.TestCase):
    def test_round_trip(self):
        rnd = random.Random(1)
        for n in [0, 1, 2, 253, 254, 255, 256, 509, 510] + list(range(3, 300, 17)):
            for _ in range(4):
                d = bytes(rnd.choice([0, 0, 1, 255, rnd.randrange(256)]) for _ in range(n))
                enc = P.cobs_encode(d)
                self.assertEqual(enc[-1], 0)
                self.assertNotIn(0, enc[:-1])
                self.assertEqual(cobs_decode(enc[:-1]), d)

    def test_text_is_rejected_or_harmless(self):
        with self.assertRaises(ValueError):
            cobs_decode(b"\x09abc")           # claims 8 bytes, has 3
        frame = P.encode(P.HELLO, P.hello(P.SRC_STUDIO, "x"), 1, P.SRC_STUDIO)
        self.assertEqual(P.decode(cobs_decode(P.cobs_encode(frame)[:-1])).type, P.HELLO)


class AddrTest(unittest.TestCase):
    def test_serial_port_of(self):
        self.assertEqual(serial_port_of("usb:/dev/ttyUSB0"), "/dev/ttyUSB0")
        self.assertEqual(serial_port_of("/dev/ttyACM1"), "/dev/ttyACM1")
        self.assertIsNone(serial_port_of("192.168.4.1"))
        self.assertIsNone(serial_port_of("192.168.4.1:4210"))
        self.assertIsNone(serial_port_of(None))


class WifiStatusTest(unittest.TestCase):
    def test_lines(self):
        self.assertEqual(parse_wifi_status("Wi-Fi status: STA 192.168.1.23 'Home Net'"),
                         {"mode": "sta", "ip": "192.168.1.23", "ssid": "Home Net"})
        self.assertEqual(parse_wifi_status("Wi-Fi status: AP 192.168.4.1 'Flamy-5C20'"),
                         {"mode": "ap", "ip": "192.168.4.1", "ssid": "Flamy-5C20"})
        self.assertEqual(parse_wifi_status("Wi-Fi status: JOINING 'x'"), {"mode": "joining", "ip": None, "ssid": "x"})
        self.assertIsNone(parse_wifi_status("Wi-Fi joining 'x'"))
        self.assertIsNone(parse_wifi_status("hello from 'Studio'"))


if __name__ == "__main__":
    unittest.main()
