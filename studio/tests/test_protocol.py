import json
import unittest
from pathlib import Path

from perceptx_studio import protocol as P

VECTORS = Path(__file__).resolve().parents[2] / "protocol" / "test_vectors.json"


class ProtocolVectors(unittest.TestCase):
    def setUp(self) -> None:
        self.v = json.loads(VECTORS.read_text())

    def test_crc_check(self) -> None:
        self.assertEqual(P.crc16(b"123456789"), 0x29B1)
        self.assertEqual(self.v["crc_check_123456789"], "0x29B1")

    def test_vectors_roundtrip(self) -> None:
        for c in self.v["vectors"]:
            with self.subTest(c["name"]):
                payload = bytes.fromhex(c["payload_hex"])
                frame = P.encode(c["type"], payload, c["seq"], c["src"])
                self.assertEqual(frame.hex(), c["frame_hex"])
                fr = P.decode(frame)
                self.assertEqual((fr.type, fr.seq, fr.src, fr.payload), (c["type"], c["seq"], c["src"], payload))
                self.assertEqual(json.loads(json.dumps(P.to_dict(fr))), c["decoded"])

    def test_cobs(self) -> None:
        ex = self.v["cobs_example"]
        self.assertEqual(P.cobs_encode(bytes.fromhex(ex["in_hex"])).hex(), ex["out_hex"])

    def test_corruption_rejected(self) -> None:
        frame = bytearray(bytes.fromhex(self.v["vectors"][0]["frame_hex"]))
        frame[6] ^= 0xFF
        with self.assertRaises(ValueError):
            P.decode(bytes(frame))

    def test_state_pack_unpack(self) -> None:
        st = P.State(t_ms=5, pitch_deg=1.23, x_mm=-100, heading_deg=190.0, state=3)
        back = P.State.unpack(st.pack())
        self.assertAlmostEqual(back.pitch_deg, 1.23)
        self.assertAlmostEqual(back.heading_deg, -170.0)
        self.assertEqual(back.x_mm, -100)


if __name__ == "__main__":
    unittest.main()
