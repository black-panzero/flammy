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


class ParamTableMirrors(unittest.TestCase):
    """The parameter table exists in four places; protocol.py is the reference. These parse the others as text,
    so drift is caught here even where their own toolchain (Swift, the ESP32 compiler) is not installed."""

    ROOT = Path(__file__).resolve().parents[2]

    def test_ios_param_table(self) -> None:
        import re
        src = (self.ROOT / "mobile/ios/Flamy/Link/ParamTable.swift").read_text()
        rows = re.findall(r'\.init\(id: (\d+), name: "(\w+)", defaultValue: ([-\d.]+), min: ([-\d.]+), max: ([-\d.]+), '
                          r'unit: "[^"]*", group: \.(\w+)\)', src)
        self.assertEqual(len(rows), len(P.PARAMS))
        groups = set(re.findall(r'case (\w+) = "', src))
        for pid, name, default, lo, hi, group in rows:
            ref = P.PARAMS[int(pid)]
            self.assertEqual(name, ref[0])
            self.assertAlmostEqual(float(default), ref[1], places=3, msg=name)
            self.assertEqual((float(lo), float(hi)), (float(ref[2]), float(ref[3])), name)
            self.assertIn(group, groups, f"{name}: group .{group} is not a ParamSpec.Group case")

    def test_firmware_param_table(self) -> None:
        import re
        src = (self.ROOT / "robots/flamy/firmware/lib/params/src/param_table.cpp").read_text()
        table = src[src.index("const Def TABLE[COUNT]"):src.index("};", src.index("const Def TABLE[COUNT]"))]
        rows = re.findall(r'\{(\d+), "(\w+)", ([-\d.]+)f, ([-\d.]+)f, ([-\d.]+)f\}', table)
        self.assertEqual(len(rows), len(P.PARAMS))
        for pid, name, default, lo, hi in rows:
            ref = P.PARAMS[int(pid)]
            self.assertEqual(name, ref[0])
            self.assertAlmostEqual(float(default), ref[1], places=3, msg=name)
            self.assertEqual((float(lo), float(hi)), (float(ref[2]), float(ref[3])), name)

    def test_web_param_mirror_has_every_param(self) -> None:
        import re
        src = (self.ROOT / "studio/web/js/data/flamy.js").read_text()
        rows = {int(i): n for i, n in re.findall(r"^\s*\[(\d+), '(\w+)',", src, flags=re.M)}
        self.assertEqual(rows, {pid: v[0] for pid, v in P.PARAMS.items()})
