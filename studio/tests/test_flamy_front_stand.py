"""Front kickstand: protocol (STAND `which`, 24-byte ACTUATORS), the Python twins of the supervisor / skill runtime
(robots/flamy/sim) and FlamySim on a fake model with a mirrored front leg (flamy_front_fake.py), until the CAD has
the real one. The C++ twin is checked against the same transitions in firmware/test/test_skills (test_front_*)."""
import importlib.util
import json
import math
import sys
import unittest
from pathlib import Path

from perceptx_studio import protocol as P

REPO = Path(__file__).resolve().parents[2]
SR_PATH = REPO / "robots" / "flamy" / "sim" / "skill_runtime.py"
SIM_PATH = REPO / "robots" / "flamy" / "sim" / "flamy_sim.py"
VECTORS = REPO / "protocol" / "test_vectors.json"
DT = 0.005


def _load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


class FrontProtocol(unittest.TestCase):
    def test_stand_which_is_optional(self) -> None:
        self.assertEqual(P.stand(1, 4500), P.stand(1, 4500, which=0))           # rear: legacy 3 bytes
        self.assertEqual(len(P.stand(1, 4500)), 3)
        self.assertEqual(P.stand(1, 5000, which=1)[-1], 1)
        d = P.to_dict(P.decode(P.encode(P.STAND, P.stand(0, 0, which=2))))
        self.assertEqual((d["which"], d["which_name"]), (2, "both"))
        d = P.to_dict(P.decode(P.encode(P.STAND, P.stand(2, 0))))
        self.assertEqual((d["which"], d["which_name"]), (0, "rear"))

    def test_actuators_accepts_both_lengths(self) -> None:
        old = P.Actuators(t_ms=5, stand_deg=12.5).pack()
        self.assertEqual(len(old), 20)
        a = P.Actuators.unpack(old)
        self.assertIsNone(a.front_stand_deg)
        new = P.Actuators(t_ms=5, stand_deg=12.5, front_stand_deg=60.25, front_stand_cmd_deg=61.0).pack()
        self.assertEqual(len(new), 24)
        self.assertEqual(new[:20], old)                                        # appended, nothing moved
        b = P.Actuators.unpack(new)
        self.assertAlmostEqual(b.front_stand_deg, 60.25)
        self.assertAlmostEqual(b.front_stand_cmd_deg, 61.0)
        with self.assertRaises(ValueError):
            P.Actuators.unpack(new[:22])

    def test_vectors_cover_the_front_stand(self) -> None:
        names = {c["name"]: c for c in json.loads(VECTORS.read_text())["vectors"]}
        self.assertEqual(len(bytes.fromhex(names["actuators"]["payload_hex"])), 20)
        self.assertIsNone(names["actuators"]["decoded"]["front_stand_deg"])
        self.assertEqual(len(bytes.fromhex(names["actuators_front"]["payload_hex"])), 24)
        self.assertEqual(names["stand_front_deploy"]["decoded"]["which_name"], "front")
        self.assertEqual(len(bytes.fromhex(names["stand_deploy"]["payload_hex"])), 3)

    def test_front_params(self) -> None:
        self.assertEqual(P.PARAMS[32][0], "front_stand_enable")
        self.assertEqual(P.PARAMS[33], ("front_rest_deg", 50, 30, 60))
        self.assertEqual(P.PARAMS[34][0], "front_stand_trim_deg")


class FrontPlant:
    """Quasi-static plant (firmware test_skills FrontPlant): wheels off -> the nose sits on the front foot, never
    lower than `ground` (nose + guard) nor higher than `block`; balance -> decays to the trim; accel lifts."""

    def __init__(self, sr, pitch=47.0, stand=0.0, ground=100.0, block=0.0):
        self.g = sr.StandGeometry(pivot_x=-0.033, pivot_z=0.02, leg=0.160611, phi0=0.0872777, foot_r=0.006).mirrored()
        self.sr, self.pitch, self.stand, self.rate, self.ground, self.block = sr, pitch, stand, 0.0, ground, block

    def step(self, a, cmd):
        sr = self.sr
        self.stand = sr.approach(self.stand, cmd, 400 * DT)
        if a.wheels == sr.W_BALANCE:
            tgt = a.trim
        elif a.wheels == sr.W_ACCEL:
            tgt = self.pitch - 60.0 * DT / 0.05
        elif a.wheels == sr.W_HOLD:
            tgt = self.pitch + 3.0
        else:
            tgt = min(self.ground, max(self.block, self.g.pitch_on_stand_deg(self.stand)))
        n = self.pitch + (tgt - self.pitch) * 0.05
        self.rate, self.pitch = (n - self.pitch) / DT, n


@unittest.skipUnless(SR_PATH.is_file(), "flamy skill runtime not present")
class FrontSkills(unittest.TestCase):
    def setUp(self) -> None:
        self.sr = _load("flamy_sr_front_test", SR_PATH)
        self.rt = self.sr.SkillRuntime(self.sr.StandGeometry(pivot_x=-0.033, pivot_z=0.02, leg=0.160611,
                                                               phi0=0.0872777, foot_r=0.006))

    def run_front(self, sid, pl, seconds=9.0):
        sr = self.sr
        o = sr.Obs(has_front=True, pitch=pl.pitch, front=pl.stand, front_cmd=pl.stand, front_rest_deg=50)
        self.rt.start(sid, o)
        cmd, rear, phases, max_rear = pl.stand, 0.0, [], 0.0
        for _ in range(int(seconds / DT)):
            o = sr.Obs(has_front=True, pitch=pl.pitch, pitch_rate=pl.rate, front=pl.stand, front_cmd=cmd,
                       stand=rear, stand_cmd=rear, front_rest_deg=50)
            a = self.rt.step(o)
            if not phases or phases[-1] != a.phase:
                phases.append(a.phase)
            if a.front is not None:
                cmd = sr.approach(cmd, a.front, (a.front_rate or 120) * DT)
            if a.stand is not None:
                rear = sr.approach(rear, a.stand, (a.stand_rate or 120) * DT)
            max_rear = max(max_rear, rear)
            pl.step(a, cmd)
            if a.status != sr.RUNNING:
                return a.status, phases, max_rear
        return None, phases, max_rear

    def test_geometry_is_a_mirror(self) -> None:
        sr = self.sr
        g, f = self.rt.geom, self.rt.fgeom
        self.assertEqual(f.side, 1.0)
        for p in (5.0, 20.0, 40.0, 60.0):
            self.assertAlmostEqual(f.q_touch_deg(p), g.q_touch_deg(-p), places=6)
            self.assertAlmostEqual(f.foot_height(math.radians(f.q_touch_deg(p)), math.radians(p)), 0.0, places=9)
            self.assertAlmostEqual(f.pitch_on_stand_deg(f.q_touch_deg(p)), p, places=4)
        self.assertAlmostEqual(f.q_touch_deg(45), 50.6948, places=2)            # = firmware test_front_geometry
        self.assertEqual(sr.front_rest_pitch_deg(50), 40.0)
        self.assertEqual(sr.front_rest_pitch_deg(10), 60.0)                     # clamped: 30 deg from the ground
        for n in ("FRONT_STAND_MAX_DEG", "FRONT_HANDOVER_DEG", "FRONT_STALL_SWING"):
            self.assertIn(n, sr.TUNABLE)

    def test_tunable_matches_firmware_tuning(self) -> None:
        h = (REPO / "robots/flamy/firmware/lib/skills/src/skills.h").read_text()
        body = h[h.index("struct Tuning {"):h.index("bool set(const char* name")]
        import re
        names = tuple(re.findall(r"float (\w+) = skills::\1;", body))
        self.assertEqual(names, self.sr.TUNABLE)
        cpp = (REPO / "robots/flamy/firmware/lib/skills/src/skills.cpp").read_text()
        for n in self.sr.TUNABLE:
            self.assertIn(f'{{"{n}", &Tuning::{n}}}', cpp)

    def test_forward_catch(self) -> None:
        sr = self.sr
        self.rt.start(sr.SK_CATCH, sr.Obs(has_front=True, pitch=42.0))
        a = self.rt.step(sr.Obs(has_front=True, pitch=42.0))
        self.assertAlmostEqual(a.front, self.rt.fgeom.q_touch_deg(45), places=3)
        self.assertEqual((a.stand, a.wheels, a.front_rate), (0.0, sr.W_HOLD, sr.STAND_FAST_DPS))
        st, _, max_rear = self.run_front(sr.SK_CATCH, FrontPlant(sr, pitch=20.0), 5.0)
        self.assertEqual(st, sr.DONE)
        self.assertEqual(max_rear, 0.0)
        # no front stand: unchanged (rear in, wheels free, the skill fails off the stand)
        self.rt.start(sr.SK_CATCH, sr.Obs(pitch=42.0))
        a = self.rt.step(sr.Obs(pitch=42.0))
        self.assertIsNone(a.front)
        self.assertEqual((a.stand, a.wheels), (0.0, sr.W_OFF))
        # backward fall with a front stand: rear catches, front folded
        self.rt.start(sr.SK_CATCH, sr.Obs(has_front=True, pitch=-42.0))
        a = self.rt.step(sr.Obs(has_front=True, pitch=-42.0))
        self.assertEqual(a.front, 0.0)
        self.assertGreater(a.stand, 10.0)

    def test_face_down_get_up_uses_the_front_stand(self) -> None:
        sr = self.sr
        for start in (47.0, 100.0, 40.0):           # nose bumper, nose + guard, resting on the front stand
            q0 = FrontPlant(sr).g.q_touch_deg(40) if start == 40.0 else 0.0
            pl = FrontPlant(sr, pitch=start, stand=q0)
            st, ph, max_rear = self.run_front(sr.SK_GET_UP, pl)
            self.assertEqual(st, sr.DONE, (start, ph))
            self.assertIn(sr.PH_STAND_PUSH, ph)
            self.assertNotIn(sr.PH_SWING_UP, ph)
            self.assertEqual(max_rear, 0.0)
            self.assertLess(pl.stand, sr.GETUP_STOWED_DEG)
        st, ph, _ = self.run_front(sr.SK_GET_UP, FrontPlant(sr, pitch=47.0, block=25.0))   # stalled, wheels down
        self.assertEqual(st, sr.DONE)
        self.assertIn(sr.PH_SWING_UP, ph)
        st, _, _ = self.run_front(sr.SK_GET_UP, FrontPlant(sr, pitch=100.0, block=80.0))   # stalled, wheels up
        self.assertEqual(st, sr.FAILED)
        # without the front stand: the wheel throw, as before
        self.rt.start(sr.SK_GET_UP, sr.Obs(pitch=47.0))
        a = self.rt.step(sr.Obs(pitch=47.0))
        for _ in range(400):
            if a.phase != sr.PH_DETECT:
                break
            a = self.rt.step(sr.Obs(pitch=47.0))
        self.assertEqual(a.phase, sr.PH_SWING_UP)
        self.assertIsNone(a.front)

    def test_tuned_get_up_package_keeps_the_front_path(self) -> None:
        sr = self.sr
        sk = sr.PackageSkill(self.rt.geom, {"id": 2, "name": "get_up", "kind": "gains"},
                             {"kind": "gains", "gains": {"GETUP_HANDOVER_DEG": 4.8, "FRONT_HANDOVER_DEG": 6.0}},
                             self.rt.fgeom)
        self.assertIs(sk.inner.fgeom, self.rt.fgeom)
        self.assertEqual(sk.inner.k("FRONT_HANDOVER_DEG"), 6.0)
        o = sr.Obs(has_front=True, pitch=47.0)
        sk.start(o)
        a = sk.step(o)
        self.assertIsNotNone(a.front)                 # face down with a front stand: the leg props the nose

    def test_stand_manager_front(self) -> None:
        sr = self.sr
        g, f = self.rt.geom, self.rt.fgeom
        m = sr.StandManager(g, f)
        qf, qr = f.q_touch_deg(sr.front_rest_pitch_deg(50)), g.q_touch_deg(sr.rest_pitch_deg(45))
        o = sr.Obs(has_front=True)
        self.assertEqual(m.front_target(3, 2, 0.0, o, 40.0), 0.0)                      # balancing
        self.assertAlmostEqual(m.front_target(3, 1, 0.0, o, 0.0), qf)                  # manual deploy
        self.assertAlmostEqual(m.front_target(5, 2, 0.0, o, 0.0), qf)                  # ESTOP upright: both out
        self.assertAlmostEqual(m.target(5, 2, 0.0, o, 0.0), qr)
        o = sr.Obs(has_front=True, pitch=60.0)                                         # ESTOP face down
        self.assertAlmostEqual(m.front_target(5, 2, 0.0, o, 0.0), qf)
        self.assertEqual(m.target(5, 2, 0.0, o, 0.0), 0.0)
        o = sr.Obs(has_front=True, pitch=-60.0)                                        # ESTOP on its back
        self.assertEqual(m.front_target(5, 2, 0.0, o, 0.0), 0.0)
        self.assertAlmostEqual(m.target(5, 2, 0.0, o, 0.0), qr)
        o = sr.Obs(has_front=True, pitch=47.0)                                         # face down, idle / fallen
        self.assertAlmostEqual(m.front_target(1, 2, 0.0, o, 0.0), qf)
        self.assertAlmostEqual(m.front_target(4, 2, 0.0, o, 0.0), qf)
        self.assertEqual(m.target(4, 2, 0.0, o, 30.0), 0.0)
        o = sr.Obs(has_front=True, pitch=46.0)                                         # resting low on the front
        q = 0.0
        for _ in range(200):
            q = m.front_target(10, 2, 0.0, o, q)
        self.assertGreater(q, qf + 3)
        self.assertEqual(m.target(10, 2, 0.0, o, 50.0), 0.0)
        o = sr.Obs(pitch=60.0)                                                         # no front stand
        self.assertEqual(m.front_target(5, 1, 0.0, o, 30.0), 0.0)
        self.assertAlmostEqual(m.target(5, 2, 0.0, o, 0.0), qr)                        # rear as before


@unittest.skipUnless(SIM_PATH.is_file(), "flamy sim not present")
class FrontSupervisor(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        if not importlib.util.find_spec("mujoco"):
            raise unittest.SkipTest("mujoco not available")
        cls.m = _load("flamy_sim_front_sup_test", SIM_PATH)

    def make(self, front=True):
        m = self.m
        cfg = {name: float(d) for _, (name, d, _, _) in m.P.PARAMS.items()}
        return m.Supervisor(lambda: cfg, front_fn=lambda: front)

    def test_stand_which(self) -> None:
        m = self.m
        sup = self.make()
        ok = lambda p: sup.on_frame(10, 2, m.P.STAND, p)[1]
        self.assertEqual(ok(m.P.stand(1, 5500, which=1)), m.ACK_OK)
        self.assertEqual((sup.front_override, sup.front_rest_override, sup.stand_override), (1, 55.0, 2))
        self.assertEqual(ok(m.P.stand(0, 0, which=2)), m.ACK_OK)
        self.assertEqual((sup.front_override, sup.stand_override), (0, 0))
        self.assertEqual(ok(m.P.stand(2, 0)), m.ACK_OK)                                # legacy = rear
        self.assertEqual((sup.front_override, sup.stand_override), (0, 2))
        self.assertEqual(ok(bytes([1, 0, 0, 3])), m.ACK_BAD_PAYLOAD)
        self.assertEqual(ok(bytes([1, 0, 0, 1, 0])), m.ACK_BAD_PAYLOAD)
        rear_only = self.make(front=False)
        self.assertEqual(rear_only.on_frame(10, 2, m.P.STAND, m.P.stand(1, 0, which=1))[1], m.ACK_REFUSED)
        self.assertEqual(rear_only.on_frame(10, 2, m.P.STAND, m.P.stand(1, 0, which=2))[1], m.ACK_OK)
        self.assertEqual((rear_only.stand_override, rear_only.front_override), (1, 2))

    def test_forward_fall_catch_rest_get_up(self) -> None:
        m = self.m
        sup = self.make()
        sup.on_frame(10, 2, m.P.ARM, m.P.arm(True))
        for t in range(20, 700, 5):
            sup.on_frame(t, 2, m.P.HEARTBEAT, m.P.heartbeat(t))
            sup.tick(t, 0.005, 0.0, 12000)
        self.assertEqual(sup.state, m.S_BALANCING)
        sup.tick(705, 0.005, 50.0, 12000)                       # forward fall: the skill picks the front stand
        self.assertEqual((sup.state, sup.skill_req), (m.S_LOWERING, m.SK_CATCH))
        sup.skill_finished(m.SK_CATCH, True)
        self.assertEqual(sup.state, m.S_RESTING)
        self.assertEqual(sup.on_frame(710, 2, m.P.STAND, m.P.stand(0, 0, which=1))[1], m.ACK_REFUSED)
        sup.tick(715, 0.005, 40.0, 12000)
        sup.on_frame(720, 2, m.P.ARM, m.P.arm(True))
        self.assertEqual((sup.state, sup.skill_req), (m.S_GETTING_UP, m.SK_GET_UP))
        sup.skill_finished(m.SK_GET_UP, True)
        self.assertEqual(sup.state, m.S_BALANCING)
        sup.tick(730, 0.005, 95.0, 12000)                       # violent: not caught -> FALLEN -> ARM gets up
        sup.skill_finished(m.SK_CATCH, False)
        self.assertEqual(sup.state, m.S_FALLEN)
        sup.on_frame(735, 2, m.P.ARM, m.P.arm(True))
        self.assertEqual(sup.state, m.S_GETTING_UP)


@unittest.skipUnless(SIM_PATH.is_file() and importlib.util.find_spec("mujoco"), "flamy sim / mujoco not available")
class FrontSim(unittest.TestCase):
    """FlamySim with the fake mirrored front leg: detection, STAND which, telemetry and a full forward cycle."""

    @classmethod
    def setUpClass(cls) -> None:
        cls.m = _load("flamy_sim_front_test", SIM_PATH)
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        from flamy_front_fake import FrontScene
        cls.FrontScene = FrontScene

    def lean(self, s, deg):
        import mujoco
        th = math.radians(deg)
        s.d.qpos[3:7] = [math.cos(th / 2), 0, math.sin(th / 2), 0]
        s.d.qvel[:] = 0
        mujoco.mj_forward(s.m, s.d)
        s.filt.pitch = deg

    def run_for(self, s, seconds):
        P = self.m.P
        for _ in range(int(seconds / 0.01)):
            s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO)
            s.step(0.01)

    def test_stock_model_is_unchanged(self) -> None:
        P = self.m.P
        s = self.m.FlamySim(seed=1)
        if s.has_front_stand:
            self.skipTest("the CAD model has a front stand now: covered by FrontSim on the real model")
        self.assertFalse(s.front_available())
        self.assertEqual(len(s.actuators().pack()), 20)
        self.assertEqual(len(s.joints()), 1 if s.has_stand else 0)
        out = s.handle(P.STAND, P.stand(1, 0, which=1), P.SRC_STUDIO)
        self.assertIn((P.ACK, P.ack(P.STAND, 0, 1)), out)

    def test_front_stand_cycle(self) -> None:
        m, P = self.m, self.m.P
        with self.FrontScene() as scene:
            s = m.FlamySim(scene, seed=0)
            self.assertTrue(s.has_front_stand and s.front_available())
            self.assertEqual(s.fgeom.side, 1.0)
            self.assertAlmostEqual(s.fgeom.pivot_x, -s.geom.pivot_x, places=6)
            self.assertEqual(len(s.actuators().pack()), 24)
            self.assertEqual(len(s.joints()), 2)
            # STAND which=front from IDLE: the front leg deploys to the front rest angle, rear stays in
            out = s.handle(P.STAND, P.stand(1, 0, which=1), P.SRC_STUDIO)
            self.assertIn((P.ACK, P.ack(P.STAND, 0, 0)), out)
            s.step(0.6)
            self.assertAlmostEqual(s.front_cmd, s.fgeom.q_touch_deg(m.SR.front_rest_pitch_deg(50)), places=3)
            self.assertLess(abs(s.stand_cmd), 1e-6)
            s.handle(P.STAND, P.stand(2, 0, which=2), P.SRC_STUDIO)
            # balancing -> forward fall -> front catch -> RESTING leaning forward -> ARM -> up -> drive
            s.start_balancing()
            self.run_for(s, 0.5)
            self.assertEqual(s.fsm, m.S_BALANCING)
            self.assertLess(s.front_cmd, 1.0)                    # stowed while balancing
            self.lean(s, 42.0)
            self.run_for(s, 3.0)
            self.assertEqual(s.fsm, m.S_RESTING)
            self.assertGreater(s.true_pitch_deg(), 25.0)         # on the front stand, phone off the floor
            self.assertLess(abs(s.stand_deg()), 2.0)
            a = P.to_dict(P.decode(P.encode(P.ACTUATORS, s.actuators().pack())))
            self.assertGreater(a["front_stand_deg"], 30.0)
            s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
            self.run_for(s, 4.0)
            self.assertEqual(s.fsm, m.S_BALANCING)
            self.assertLess(abs(s.true_pitch_deg()), 8.0)
            self.assertLess(s.front_stand_deg(), 8.0)
            x0 = s.ground_truth()["x"]
            for _ in range(150):
                s.handle(P.DRIVE, P.drive(200, 0, 300), P.SRC_STUDIO)
                s.step(0.01)
            self.assertEqual(s.fsm, m.S_BALANCING)
            self.assertGreater(abs(s.ground_truth()["x"] - x0), 0.1)
            # front rest -> get up (front push, no wheel throw)
            s.place_resting(front=True)
            self.run_for(s, 1.0)
            self.assertEqual(s.fsm, m.S_RESTING)
            s.handle(P.ARM, P.arm(True), P.SRC_STUDIO)
            phases = set()
            for _ in range(400):
                s.handle(P.HEARTBEAT, P.heartbeat(0), P.SRC_STUDIO)
                s.step(0.01)
                phases.add(s.phase)
            self.assertEqual(s.fsm, m.S_BALANCING)
            self.assertIn(m.SR.PH_STAND_PUSH, phases)
            # front_stand_enable = 0: rear-only behaviour, the leg stays stowed
            s.set_param("front_stand_enable", 0)
            self.assertFalse(s.front_available())
            out = s.handle(P.STAND, P.stand(1, 0, which=1), P.SRC_STUDIO)
            self.assertIn((P.ACK, P.ack(P.STAND, 0, 1)), out)


if __name__ == "__main__":
    unittest.main()
