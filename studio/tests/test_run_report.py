"""run_report: the diagnosis of a recorded run (runaway / direction / falls) and its files."""
import json
import math
import tempfile
import unittest
from pathlib import Path

from perceptx_studio import run_report


def _write(path, states, logs=()):
    with open(path, "w") as fh:
        fh.write(json.dumps({"t": 0, "kind": "meta", "robot": "flamy_shell",
                             "params": {"pitch_trim_deg": -3.5, "max_speed_mm_s": 900}}) + "\n")
        for i, (st, pitch, v) in enumerate(states):
            fh.write(json.dumps({"t": 1 + i * 0.02, "kind": "state", "state_name": st, "pitch_deg": pitch,
                                 "pitch_rate_dps": 0, "v_left": v, "v_right": v, "cmd_v": 0, "cmd_w": 0,
                                 "vbat_mv": 7400, "loop_us": 5000, "fault_names": []}) + "\n")
        for t, text in logs:
            fh.write(json.dumps({"t": 1 + t, "kind": "log", "level": 1, "text": text}) + "\n")


class RunReportTest(unittest.TestCase):
    def test_runaway_when_the_body_does_not_move(self):
        # held still at +0.4 deg from upright: the speed integrates to the limit
        states = [("balancing", -3.1, min(900, 20 * i)) for i in range(200)]
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "run.jsonl"
            _write(f, states, [(3.5, "fallen: motors off")])
            out = run_report.write_report(f)
            self.assertTrue(any(x.startswith("RUNAWAY") for x in out["findings"]), out["findings"])
            self.assertTrue(any("fallen" in x for x in out["findings"]))
            self.assertTrue(Path(out["csv"]).is_file() and Path(out["report"]).is_file())
            self.assertIn("RUNAWAY", out["summary_line"])

    def test_healthy_balance_has_no_runaway(self):
        states = [("armed_wait", -3.5, 0)] * 10 + [
            ("balancing", -3.5 + 1.5 * math.sin(i / 6), 300 * math.sin(i / 6)) for i in range(300)]
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "run.jsonl"
            _write(f, states)
            out = run_report.write_report(f)
            self.assertFalse(any(x.startswith(("RUNAWAY", "DIRECTION")) for x in out["findings"]), out["findings"])

    def test_wrong_direction_is_flagged(self):
        states = [("balancing", -3.5 + 3 * math.sin(i / 6), -300 * math.sin(i / 6)) for i in range(300)]
        with tempfile.TemporaryDirectory() as d:
            f = Path(d) / "run.jsonl"
            _write(f, states)
            out = run_report.write_report(f)
            self.assertTrue(any(x.startswith("DIRECTION") for x in out["findings"]), out["findings"])


if __name__ == "__main__":
    unittest.main()
