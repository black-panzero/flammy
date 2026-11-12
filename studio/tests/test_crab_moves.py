"""Crab moves (robot.yaml `moves:`, SKILL 32-51; PROTOCOL.md "Crab moves"): the manifest catalogue matches the sim's
move engine (robots/crab/sim/crab_moves.py), every pose move stays reachable and ends on the stance, and the
Studio `move` command plays a move on the sim robot over the same link as DRIVE (refused while sitting, stopped by a
DRIVE that moves). The C++ port is checked against the same engine in robots/crab/firmware/test/test_moves."""
import asyncio
import importlib.util
import sys
import unittest

import yaml

from perceptx_studio.server import REPO_ROOT
from perceptx_studio.workspace import move_specs

from .test_setup_tune import _SimStudio

CRAB = REPO_ROOT / "robots" / "crab"


def _load(name, path):
    sys.path.insert(0, str(path.parent))
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


class CatalogueTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.mv = _load("crab_moves", CRAB / "sim" / "crab_moves.py")
        cls.manifest = yaml.safe_load((CRAB / "robot.yaml").read_text())

    def test_manifest_matches_engine(self):
        rows = move_specs(self.manifest)
        self.assertEqual(len(rows), 20)
        for name, r in rows.items():
            self.assertIn(r["id"], self.mv.MOVES, name)
            eng_name, _, dur = self.mv.MOVES[r["id"]]
            self.assertEqual(eng_name, name)
            self.assertAlmostEqual(r["duration_s"], dur)
            self.assertTrue(r["title"] and isinstance(r["title"], str) and r["description"], r)
            self.assertNotEqual(r["face"], "neutral", f"{name}: give it a face emote")
        self.assertEqual(sorted(r["id"] for r in rows.values()), list(range(32, 52)))

    def test_pose_moves_reachable_and_end_on_stance(self):
        import numpy as np
        cs = _load("crab_sim", CRAB / "sim" / "crab_sim.py")
        kin = cs.CrabKinematics.from_file()
        base = kin.neutral(0.22, 0.11).tolist()
        for mid, (name, kind, T) in self.mv.MOVES.items():
            if kind != "pose":
                continue
            for t in np.arange(0.0, T + 1e-9, 0.02):
                b, L = self.mv.pose(mid, t)
                q, ok = kin.ik_all(np.array(self.mv.compose(base, b, L)))
                self.assertTrue(ok, f"{name} unreachable at t={t:.2f}")
            b, L = self.mv.pose(mid, T)
            self.assertEqual(b, [0.0] * 6, name)
            self.assertEqual(L, [[0.0] * 3] * 6, name)


class CrabMovesStudioTest(_SimStudio):
    ROBOT = "crab"

    async def _move(self, timeout=15.0, **pred):
        def ok(m):
            return m.get("type") == "move" and all(m.get(k) == v for k, v in pred.items())
        return await self.ui.wait(ok, timeout)

    async def test_descriptor_and_play(self):
        ws = await self.ui.wait(lambda m: m.get("type") == "workspace", 10)
        self.assertEqual(len(ws["moves"]), 20)
        self.assertIn("moves", ws["live"]["controls"])
        # sitting: the robot refuses (LOG "move hello refused: stand up first")
        await self.ui.send(type="move", name="hello")
        m = await self._move(name="hello", status="refused")
        self.assertIn("stand up", m["reason"])
        await self.ui.send(type="arm", on=True)
        await self.ui.wait(lambda m: m.get("type") == "state" and m.get("state_name") == "active", 20)
        await self.ui.send(type="move", name="nod_yes")
        await self._move(name="nod_yes", status="running")
        # the move wears its face on the shared face (the phone screen), then the face from before comes back
        want = next(r["face"] for r in ws["moves"] if r["name"] == "nod_yes")
        f = await self.ui.wait(lambda m: m.get("type") == "face" and m.get("from") == "move nod_yes", 5)
        self.assertEqual(f["expr"], want)
        await self._move(name="nod_yes", status="done", timeout=20)
        f = await self.ui.wait(lambda m: m.get("type") == "face" and m is self.ui.of("face")[-1]
                               and m.get("from") == "studio", 5)
        self.assertEqual(f["expr"], "neutral")
        # a DRIVE that moves stops a running move
        await self.ui.send(type="move", name="sway")
        await self._move(name="sway", status="running")
        for _ in range(6):
            await self.ui.send(type="drive", v=0.05, w=0.0)
            await asyncio.sleep(0.05)
        m = await self._move(name="sway", status="stopped")
        self.assertEqual(m["reason"], "drive command")
        await self.ui.send(type="move", name="fly")
        log = await self.ui.wait(lambda m: m.get("type") == "log" and "no move 'fly'" in m.get("text", ""), 5)
        self.assertIn("hello", log["text"])


if __name__ == "__main__":
    unittest.main()
