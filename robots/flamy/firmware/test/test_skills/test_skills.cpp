// Kickstand supervisor transitions (protocol/PROTOCOL.md "Kickstand, get-up and skills"),
// the skill runtime (built-in get_up / rest_down / catch / turn, learned policies) and the
// stand manager. Expected numbers marked "python" come from robots/flamy/sim/skill_runtime.py.
#include <unity.h>

#include <math.h>
#include <string.h>

#include "fixture_policies.h"
#include "fwp1.h"
#include "safety.h"
#include "skills.h"
#include "skills_generated.h"  // the installed robots/flamy/skills packages

using namespace fwp1;

void setUp(void) {}
void tearDown(void) {}

static const float DT = 0.005f;

// ------------------------------------------------------------ supervisor rig (stand_auto on)
struct Rig {
  safety::Supervisor s;
  uint32_t now = 1000;
  float pitch = 0.0f;
  Rig(bool stand = true) {
    s.begin(now);
    safety::Config c;
    c.stand_auto = stand;
    c.getup_enable = stand;
    c.getup_max_tries = 3;
    s.set_config(c);
  }
  safety::RxResult send(uint8_t src, uint8_t type, const uint8_t* p = nullptr, size_t n = 0) {
    return s.on_frame(now, src, type, p, n);
  }
  safety::RxResult u8(uint8_t src, uint8_t type, uint8_t v) { return send(src, type, &v, 1); }
  safety::RxResult stand(uint8_t src, uint8_t mode, int cdeg) {
    uint8_t p[STAND_LEN];
    build_stand(p, mode, cdeg);
    return send(src, T_STAND, p, STAND_LEN);
  }
  safety::RxResult skill(uint8_t src, uint8_t id, uint8_t action, int arg = 0) {
    uint8_t p[SKILL_LEN];
    build_skill(p, id, action, arg);
    return send(src, T_SKILL, p, SKILL_LEN);
  }
  void tick(int n = 1) {
    for (int i = 0; i < n; ++i) {
      now += 5;
      if (i % 20 == 0) {
        uint8_t hb[4];
        build_heartbeat(hb, now);
        send(SRC_STUDIO, T_HEARTBEAT, hb, 4);
      }
      safety::TickIn in;
      in.now_ms = now;
      in.dt = DT;
      in.pitch_deg = pitch;
      in.vbat_mv = 12000;
      s.tick(in);
    }
  }
  void balance() {
    pitch = 0;
    u8(SRC_STUDIO, T_ARM, 1);
    tick(110);
    TEST_ASSERT_EQUAL_INT(ST_BALANCING, s.state());
    s.take_reset_request();
  }
  void rest() {  // balance, fall back, catch -> RESTING
    balance();
    pitch = -50;
    tick();
    s.skill_finished(SK_CATCH, true);
    TEST_ASSERT_EQUAL_INT(ST_RESTING, s.state());
  }
};

static void test_fall_catch_resting(void) {
  Rig r;
  r.balance();
  r.pitch = -45.0f;
  r.tick();
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_CATCH, r.s.skill_request());
  TEST_ASSERT_TRUE(r.s.motors_enabled());  // the catch skill decides hold / off
  TEST_ASSERT_FALSE(r.s.armed());
  TEST_ASSERT_TRUE(r.s.faults() & F_TILT);
  r.s.skill_finished(SK_GET_UP, true);  // not the requested skill: ignored
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  r.s.skill_finished(SK_CATCH, true);
  TEST_ASSERT_EQUAL_INT(ST_RESTING, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_EQUAL_INT(SK_NONE, r.s.skill_request());
  // without the stand: old behaviour, FALLEN
  Rig n(false);
  n.balance();
  n.pitch = 45;
  n.tick();
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, n.s.state());
  // catch failed (landed face down) -> FALLEN
  Rig f;
  f.balance();
  f.pitch = 60;
  f.tick();
  f.s.skill_finished(SK_CATCH, false);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, f.s.state());
  TEST_ASSERT_FALSE(f.s.armed());
}

static void test_disarm_lowering_resting(void) {
  Rig r;
  r.balance();
  r.u8(SRC_STUDIO, T_ARM, 0);
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_REST_DOWN, r.s.skill_request());
  TEST_ASSERT_FALSE(r.s.armed());
  r.pitch = -45;  // leaning back on purpose: no fall detection in LOWERING
  r.tick(50);
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  r.s.skill_finished(SK_REST_DOWN, true);
  TEST_ASSERT_EQUAL_INT(ST_RESTING, r.s.state());
  // rest_down lost the body -> catch takes over, then FALLEN if that fails too
  Rig f;
  f.balance();
  f.u8(SRC_STUDIO, T_ARM, 0);
  uint32_t e = f.s.skill_epoch();
  f.s.skill_finished(SK_REST_DOWN, false);
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, f.s.state());
  TEST_ASSERT_EQUAL_INT(SK_CATCH, f.s.skill_request());
  TEST_ASSERT_TRUE(f.s.skill_epoch() != e);
  f.s.skill_finished(SK_CATCH, false);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, f.s.state());
  // without a stand: disarm = IDLE as before
  Rig n(false);
  n.balance();
  n.u8(SRC_STUDIO, T_ARM, 0);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, n.s.state());
}

static void test_arm_from_resting_gets_up(void) {
  Rig r;
  r.rest();
  r.pitch = -45;
  r.tick(100);
  TEST_ASSERT_EQUAL_INT(ST_RESTING, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 0);  // the user's sequence: disarm ...
  TEST_ASSERT_EQUAL_INT(ST_RESTING, r.s.state());
  auto res = r.u8(SRC_STUDIO, T_ARM, 1);  // ... arm -> get up
  TEST_ASSERT_EQUAL_INT(ACK_OK, res.status);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_GET_UP, r.s.skill_request());
  TEST_ASSERT_TRUE(r.s.motors_enabled());
  TEST_ASSERT_FALSE(r.s.faults() & F_TILT);
  r.pitch = -20;
  r.tick(100);  // big angles while getting up do not trip the fall detector
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  r.pitch = 0;
  r.s.skill_finished(SK_GET_UP, true);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  TEST_ASSERT_TRUE(r.s.armed());
  TEST_ASSERT_FALSE(r.s.take_reset_request());  // controller keeps running through the handover
  // drive works again
  uint8_t d[DRIVE_LEN];
  build_drive(d, 300, 0, 1000);
  r.send(SRC_STUDIO, T_DRIVE, d, DRIVE_LEN);
  r.tick(100);
  TEST_ASSERT_TRUE(r.s.cmd_v() > 100);
}

static void test_arm_from_fallen_and_idle_lying(void) {
  Rig r;
  r.balance();
  r.pitch = 70;
  r.tick();
  r.s.skill_finished(SK_CATCH, false);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  // IDLE lying (e.g. after a reboot on the stand)
  Rig i;
  i.pitch = -45;
  i.tick(10);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, i.s.state());
  i.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, i.s.state());
  // held at a small tilt: ARMED_WAIT as before
  Rig h;
  h.pitch = 20;
  h.tick(10);
  h.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, h.s.state());
  // getup disabled: FALLEN keeps the old armed + hold-upright recovery
  Rig g;
  safety::Config c = g.s.config();
  c.getup_enable = false;
  g.s.set_config(c);
  g.balance();
  g.pitch = 70;
  g.tick();
  g.s.skill_finished(SK_CATCH, false);
  g.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, g.s.state());
  g.pitch = 0;
  g.tick(210);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, g.s.state());
}

static void test_getup_retries_then_fallen(void) {
  Rig r;
  r.rest();
  r.u8(SRC_STUDIO, T_ARM, 1);
  uint32_t e = r.s.skill_epoch();
  r.s.skill_finished(SK_GET_UP, false);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(1, r.s.getup_tries());
  TEST_ASSERT_EQUAL_INT(e + 1, r.s.skill_epoch());  // runtime restarts the skill
  TEST_ASSERT_EQUAL_INT(safety::EVENT_WARN, r.s.last_event_level());
  r.s.skill_finished(SK_GET_UP, false);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  r.s.skill_finished(SK_GET_UP, false);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  TEST_ASSERT_FALSE(r.s.armed());
  TEST_ASSERT_TRUE(r.s.faults() & F_TILT);
  TEST_ASSERT_EQUAL_INT(safety::EVENT_WARN, r.s.last_event_level());
  r.u8(SRC_STUDIO, T_ARM, 1);  // a new ARM tries again from scratch
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(0, r.s.getup_tries());
}

static void test_disarm_and_rearm_mid_skill(void) {
  Rig r;
  r.rest();
  r.u8(SRC_STUDIO, T_ARM, 1);
  r.u8(SRC_STUDIO, T_ARM, 0);  // abort get-up: stand catches the body
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_CATCH, r.s.skill_request());
  r.u8(SRC_STUDIO, T_ARM, 1);  // changed my mind: get up once resting
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  r.s.skill_finished(SK_CATCH, true);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  // modes are refused while a skill moves the robot
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_MODE, MODE_WHEELS_TEST).status);
}

static void test_estop_keeps_stand_deployed(void) {
  Rig r;
  r.balance();
  r.send(SRC_PHONE, T_ESTOP);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.stand(SRC_STUDIO, STAND_STOW, 0).status);
  skills::StandGeometry g;
  skills::StandManager m(&g);
  skills::Obs o;
  const float q_rest = g.q_touch_deg(skills::rest_pitch_deg(45));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, q_rest, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 110.0f, m.target(ST_ESTOP, STAND_STOW, 0, o, 110));  // never pulled in
  // latched until ARM; lying after the ESTOP -> get up
  r.pitch = -45;
  r.tick(50);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
}

static void test_stand_frames(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand(SRC_STUDIO, STAND_DEPLOY, 3000).status);  // implicit owner
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.s.owner());
  TEST_ASSERT_EQUAL_INT(STAND_DEPLOY, r.s.stand_override());
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 30.0f, r.s.stand_rest_override_deg());
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.stand(SRC_GAMEPAD, STAND_STOW, 0).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.stand(SRC_STUDIO, STAND_DEPLOY, 50).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.stand(SRC_STUDIO, 3, 0).status);
  uint8_t shortp[2] = {1, 0};
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_STAND, shortp, 2).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand(SRC_STUDIO, STAND_AUTO, 0).status);
  r.rest();
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.stand(SRC_STUDIO, STAND_STOW, 0).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand(SRC_STUDIO, STAND_DEPLOY, 6000).status);  // new rest angle
}

static void test_skill_frames(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, r.skill(SRC_STUDIO, 40, 1).status);
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, r.skill(SRC_STUDIO, SK_CATCH, 1).status);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.skill(SRC_STUDIO, SK_TURN_LEFT, 1).status);  // not balancing
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.skill(SRC_STUDIO, SK_GET_UP, 1).status);     // upright, idle
  r.balance();
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.skill(SRC_STUDIO, SK_TURN_LEFT, 1, 4500).status);
  TEST_ASSERT_EQUAL_INT(SK_TURN_LEFT, r.s.skill_request());
  TEST_ASSERT_EQUAL_INT(4500, r.s.skill_arg());
  uint8_t d[DRIVE_LEN];
  build_drive(d, 200, 0, 300);
  r.send(SRC_STUDIO, T_DRIVE, d, DRIVE_LEN);  // operator takes over
  TEST_ASSERT_EQUAL_INT(SK_NONE, r.s.skill_request());
  r.skill(SRC_STUDIO, SK_SPIN, 1);
  r.s.skill_finished(SK_SPIN, true);
  TEST_ASSERT_EQUAL_INT(SK_NONE, r.s.skill_request());
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  r.skill(SRC_STUDIO, SK_DRIVE_STRAIGHT, 1, 300);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.skill(SRC_STUDIO, SK_DRIVE_STRAIGHT, 0).status);
  TEST_ASSERT_EQUAL_INT(SK_NONE, r.s.skill_request());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.skill(SRC_STUDIO, SK_REST_DOWN, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.skill(SRC_STUDIO, SK_REST_DOWN, 0).status);
  r.s.skill_finished(SK_REST_DOWN, true);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.skill(SRC_STUDIO, SK_GET_UP, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.skill(SRC_STUDIO, SK_GET_UP, 0).status);  // = disarm
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.skill(SRC_GAMEPAD, SK_GET_UP, 1).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_SKILL, d, 3).status);
}

// ------------------------------------------------------------ runtime
static void test_geometry_matches_python(void) {
  skills::StandGeometry g;  // = flamy.xml stand (python StandGeometry fitted from the MJCF)
  TEST_ASSERT_FLOAT_WITHIN(0.05, 50.6948, g.q_touch_deg(-45));
  TEST_ASSERT_FLOAT_WITHIN(0.05, 96.7264, g.q_touch_deg(-8));
  TEST_ASSERT_FLOAT_WITHIN(0.05, 106.5514, g.q_touch_deg(0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, g.q_touch_deg(-89));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -45.0, skills::rest_pitch_deg(45));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -30.0, skills::rest_pitch_deg(75));  // clamped to 60
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, g.foot_height(g.q_touch_deg(-45) * 0.0174532925f, -45 * 0.0174532925f));
}

// Quasi-static plant: wheels off -> the body sits on the stand (pitch from the stand angle,
// bisection on foot_height); balance -> pitch decays to 0; hold -> body tips back slowly.
struct Plant {
  skills::StandGeometry g;
  float pitch = -45, stand = 0, rate = 0;
  float on_stand_pitch(float q_deg) const {
    float lo = -90 * 0.0174532925f, hi = 10 * 0.0174532925f, q = q_deg * 0.0174532925f;
    if (g.foot_height(q, lo) > 0) return -90;
    for (int i = 0; i < 40; ++i) {
      float mid = 0.5f * (lo + hi);
      if (g.foot_height(q, mid) > 0) hi = mid; else lo = mid;
    }
    return 0.5f * (lo + hi) * 57.2957795f;
  }
  void step(const skills::Action& a, float stand_cmd, float dt) {
    stand = skills::approach(stand, stand_cmd, 400 * dt);
    float target;
    if (a.wheels == skills::W_BALANCE) target = a.trim;
    else if (a.wheels == skills::W_HOLD) target = pitch - 3.0f;
    else target = on_stand_pitch(stand);
    const float np = pitch + (target - pitch) * 0.05f;
    rate = (np - pitch) / dt;
    pitch = np;
  }
};

static int run_skill(skills::Runtime& rt, uint8_t id, Plant& pl, float rest, float seconds, uint8_t* phases) {
  skills::Obs o;
  o.rest_deg = rest;
  float stand_cmd = pl.stand;
  o.pitch = pl.pitch;
  o.stand = pl.stand;
  o.stand_cmd = stand_cmd;
  rt.start(id, o);
  int nph = 0;
  for (int i = 0; i < (int)(seconds / DT); ++i) {
    o.pitch = pl.pitch;
    o.pitch_rate = pl.rate;
    o.stand = pl.stand;
    o.stand_cmd = stand_cmd;
    skills::Action a = rt.step(o);
    if (phases && (nph == 0 || phases[nph - 1] != a.phase) && nph < 16) phases[nph++] = a.phase;
    if (a.has_stand) stand_cmd = skills::approach(stand_cmd, a.stand, (a.stand_rate > 0 ? a.stand_rate : 120) * DT);
    pl.step(a, stand_cmd, DT);
    if (a.status != skills::RUNNING) return a.status;
  }
  return -1;
}

static void test_builtin_get_up_and_rest_down(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry());
  TEST_ASSERT_TRUE(rt.known(SK_GET_UP) && rt.known(SK_BALANCE) && rt.known(SK_CATCH));
  TEST_ASSERT_FALSE(rt.known(40));
  Plant pl;
  pl.stand = pl.g.q_touch_deg(-45);
  pl.pitch = pl.on_stand_pitch(pl.stand);
  uint8_t ph[16] = {0};
  TEST_ASSERT_EQUAL_INT(skills::DONE, run_skill(rt, SK_GET_UP, pl, 45, 10, ph));
  TEST_ASSERT_EQUAL_INT(PH_DETECT, ph[0]);
  TEST_ASSERT_EQUAL_INT(PH_STAND_PUSH, ph[1]);
  TEST_ASSERT_EQUAL_INT(PH_BALANCE, ph[2]);
  TEST_ASSERT_TRUE(pl.stand < skills::GETUP_STOWED_DEG);
  TEST_ASSERT_FLOAT_WITHIN(skills::GETUP_OK_DEG, 0.0f, pl.pitch);
  // rest down to 30° from the ground
  memset(ph, 0, sizeof ph);
  TEST_ASSERT_EQUAL_INT(skills::DONE, run_skill(rt, SK_REST_DOWN, pl, 30, 10, ph));
  TEST_ASSERT_EQUAL_INT(PH_LOWER, ph[0]);
  TEST_ASSERT_EQUAL_INT(PH_SETTLE, ph[1]);
  TEST_ASSERT_FLOAT_WITHIN(skills::REST_OK_DEG, -60.0f, pl.pitch);
  // face down: swing_up is tried, then the skill reports failure
  Plant fd;
  fd.pitch = 80;
  skills::Obs o;
  o.pitch = 80;
  rt.start(SK_GET_UP, o);
  int st = skills::RUNNING;
  bool saw_swing = false;
  for (int i = 0; i < 2000 && st == skills::RUNNING; ++i) {
    o.pitch_rate = 0;
    skills::Action a = rt.step(o);
    saw_swing |= a.phase == PH_SWING_UP;
    st = a.status;
  }
  TEST_ASSERT_TRUE(saw_swing);
  TEST_ASSERT_EQUAL_INT(skills::FAILED, st);  // 80 deg = nose + guard: unrecoverable, fails at once
  // on the nose bumper (47 deg): forward wheel throw, then the balance loop takes over below 15 deg
  o = skills::Obs();
  o.pitch = 47;
  rt.start(SK_GET_UP, o);
  bool threw = false, handed = false;
  for (int i = 0; i < 400; ++i) {
    if (threw) o.pitch -= 0.3f;  // the throw pitches the body back
    skills::Action a = rt.step(o);
    if (a.phase == PH_SWING_UP) {
      if (threw) {  // the detect -> swing_up tick still carries detect's (wheels off) action
        TEST_ASSERT_EQUAL_INT(skills::W_ACCEL, a.wheels);
        TEST_ASSERT_FLOAT_WITHIN(1e-4, skills::SWING_ACCEL, a.accel);
        TEST_ASSERT_FLOAT_WITHIN(1e-4, skills::SWING_SPEED_LIMIT, a.speed_limit);
      }
      threw = true;
    }
    if (a.phase == PH_BALANCE) {
      handed = true;
      TEST_ASSERT_TRUE(o.pitch < skills::SWING_CATCH_DEG);
      TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
      TEST_ASSERT_FLOAT_WITHIN(1e-4, skills::SWING_BALANCE_SPEED_LIMIT, a.speed_limit);
      break;
    }
  }
  TEST_ASSERT_TRUE(threw && handed);
}

static void test_catch_and_turn(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry());
  skills::Obs o;
  o.pitch = -42;
  rt.start(SK_CATCH, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::W_HOLD, a.wheels);
  TEST_ASSERT_TRUE(a.has_stand && a.stand > 40 && a.stand_rate >= skills::STAND_FAST_DPS);
  o.pitch = -45;
  int st = skills::RUNNING;
  for (int i = 0; i < 400 && st == skills::RUNNING; ++i) st = rt.step(o).status;
  TEST_ASSERT_EQUAL_INT(skills::DONE, st);
  // rest angle 60 (stand further out than alpha 45): fast only up to the alpha-45 angle, then 40 deg/s
  skills::StandGeometry g;
  o.rest_deg = 60;
  o.stand_cmd = 0;
  rt.start(SK_CATCH, o);
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, g.q_touch_deg(-45), a.stand);
  TEST_ASSERT_TRUE(a.stand_rate >= skills::STAND_FAST_DPS);
  o.stand_cmd = g.q_touch_deg(-45);
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, g.q_touch_deg(-30), a.stand);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, skills::CATCH_SLOW_DPS, a.stand_rate);
  o.rest_deg = 45;
  o.pitch = 85;  // landed face down
  rt.start(SK_CATCH, o);
  st = skills::RUNNING;
  for (int i = 0; i < 400 && st == skills::RUNNING; ++i) st = rt.step(o).status;
  TEST_ASSERT_EQUAL_INT(skills::FAILED, st);
  // turn right 90°: the robot yaws at the commanded rate
  o = skills::Obs();
  o.arg = 9000;
  rt.start(SK_TURN_RIGHT, o);
  float yaw = 0;
  for (int i = 0; i < 2000; ++i) {
    a = rt.step(o);
    if (a.status == skills::DONE) break;
    TEST_ASSERT_TRUE(a.cmd_w <= 0);
    o.yaw_rate = a.cmd_w / 1000.0f * 57.2957795f;
    yaw += o.yaw_rate * DT;
  }
  TEST_ASSERT_EQUAL_INT(skills::DONE, a.status);
  TEST_ASSERT_FLOAT_WITHIN(3.0, -90.0, yaw);
}

static void test_policies_match_python(void) {
  // mlp: python PolicyNet(obs pitch -20°, rate 15°/s, stand 60°) -> [-1.867161733720795, 1.2461345955193612, 0.0322367]
  skills::Obs o;
  o.pitch = -20;
  o.pitch_rate = 15;
  o.stand = 60;
  float x[3], y[3];
  skills::obs_vector(fixture_mlp_policy, o, 0, x);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.34906585, x[0]);
  TEST_ASSERT_TRUE(skills::mlp_eval(fixture_mlp_policy, x, y));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -1.867161733720795, y[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 1.2461345955193612, y[1]);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.03223673012773956, y[2]);
  // sequence: python Sequence -> t 0.5 [0.5, 0.1], 1.5 [1.5, 0.0], 3.0 [2.0, -0.2]
  float s[2];
  skills::sequence_eval(fixture_seq_policy, 0.5f, s);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.5, s[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.1, s[1]);
  skills::sequence_eval(fixture_seq_policy, 1.5f, s);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.5, s[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, s[1]);
  skills::sequence_eval(fixture_seq_policy, 3.0f, s);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.2, s[1]);
  // package skills replace built-ins / add ids, gains apply to balance
  const skills::Policy* pols[] = {&fixture_mlp_policy, &fixture_seq_policy, &fixture_gains_policy};
  skills::Runtime rt;
  rt.begin(skills::StandGeometry(), pols, 3);
  TEST_ASSERT_TRUE(rt.known(33) && rt.known(34));
  const float* g = rt.balance_gains();
  TEST_ASSERT_TRUE(g != nullptr);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.2, g[0]);
  TEST_ASSERT_TRUE(isnan(g[1]));
  TEST_ASSERT_TRUE(rt.start(33, o));
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -1.867161733720795, a.trim);
  TEST_ASSERT_TRUE(a.has_stand);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 1.2461345955193612 * 57.2957795, a.stand);
  TEST_ASSERT_TRUE(rt.start(34, o));
  a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::W_SPEED, a.wheels);
  int st = skills::RUNNING;
  for (int i = 0; i < 3000 && st == skills::RUNNING; ++i) st = rt.step(o).status;
  TEST_ASSERT_EQUAL_INT(skills::DONE, st);  // custom skill: done at its timeout
}

static void test_stand_manager(void) {
  skills::StandGeometry g;
  skills::StandManager m(&g);
  skills::Obs o;
  o.rest_deg = 45;
  const float q45 = g.q_touch_deg(-45);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_BALANCING, STAND_AUTO, 0, o, 50));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, q45, m.target(ST_BALANCING, STAND_DEPLOY, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, g.q_touch_deg(-30), m.target(ST_BALANCING, STAND_DEPLOY, 60, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_IDLE, STAND_STOW, 0, o, 50));
  o.pitch = 0;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 33.0, m.target(ST_IDLE, STAND_AUTO, 0, o, 33));  // idle upright: leave it
  o.pitch = -60;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, q45, m.target(ST_IDLE, STAND_AUTO, 0, o, 33));   // idle lying: prop it
  // resting too low -> stand pushes further out over time
  o.pitch = -55;
  float q = 0;
  for (int i = 0; i < 200; ++i) q = m.target(ST_RESTING, STAND_AUTO, 0, o, q);
  TEST_ASSERT_TRUE(q > q45 + 3);
  TEST_ASSERT_TRUE(m.trim() <= skills::RESTING_TRIM_MAX_DEG);
}

// ------------------------------------------------------------ follow-up fixes (B's runtime gaps)
static void test_gains_package_tunes_the_builtin(void) {
  const skills::Policy* pols[] = {&fixture_get_up_policy, &fixture_gains_policy};
  skills::Runtime rt;
  rt.begin(skills::StandGeometry(), pols, 2);
  TEST_ASSERT_EQUAL_INT(1, rt.tuned_builtins());
  TEST_ASSERT_EQUAL_INT(0, rt.unknown_tunings());
  const skills::Tuning& k = rt.tuning(SK_GET_UP);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 4.5, k.GETUP_HANDOVER_DEG);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 18.0, k.SWING_ACCEL);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, skills::SWING_CATCH_DEG, k.SWING_CATCH_DEG);  // untouched default
  TEST_ASSERT_FLOAT_WITHIN(1e-6, skills::REST_TOUCH_DEG, rt.tuning(SK_REST_DOWN).REST_TOUCH_DEG);
  TEST_ASSERT_TRUE(rt.balance_gains() != nullptr);  // the balance gains package still applies as before
  // the tuned built-in runs (not an instant DONE) and uses the override: hands over below 4.5 deg, not 7
  skills::Obs o;
  o.pitch = -6.0f;  // between the new and the default handover angle
  rt.start(SK_GET_UP, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::RUNNING, a.status);
  TEST_ASSERT_EQUAL_INT(PH_DETECT, a.phase);
  for (int i = 0; i < 100; ++i) a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(PH_STAND_PUSH, a.phase);   // default 7 would already have handed over at -6
  o.pitch = -4.0f;
  a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(PH_BALANCE, a.phase);
  // name lookup
  skills::Tuning t;
  TEST_ASSERT_TRUE(t.set("REST_LEAN_S", 0.3f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.3, t.REST_LEAN_S);
  TEST_ASSERT_FALSE(t.set("NOT_A_CONSTANT", 1.0f));
  // begin() again without packages restores the defaults
  rt.begin(skills::StandGeometry());
  TEST_ASSERT_FLOAT_WITHIN(1e-6, skills::GETUP_HANDOVER_DEG, rt.tuning(SK_GET_UP).GETUP_HANDOVER_DEG);
}

static void test_cmd_v_action(void) {
  const skills::Policy* pols[] = {&fixture_cmdv_policy};
  skills::Runtime rt;
  rt.begin(skills::StandGeometry(), pols, 1);
  skills::Obs o;
  TEST_ASSERT_TRUE(rt.start(35, o));
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 300.0, a.cmd_v);  // 0.3 m/s -> mm/s
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0, a.cmd_w);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, a.trim);
}

static void test_face_down_no_stand_and_armed_wait_lying(void) {
  skills::StandGeometry g;
  skills::StandManager m(&g);
  skills::Obs o;
  o.pitch = 47;  // on the nose bumper
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_IDLE, STAND_AUTO, 0, o, 30));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_FALLEN, STAND_AUTO, 0, o, 30));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_IDLE, STAND_DEPLOY, 0, o, 30));
  o.pitch = -60;  // on its back: still propped
  TEST_ASSERT_FLOAT_WITHIN(1e-3, g.q_touch_deg(-45), m.target(ST_FALLEN, STAND_AUTO, 0, o, 0));
  // catch on a forward fall keeps the stand in
  skills::Runtime rt;
  rt.begin(g);
  o = skills::Obs();
  o.pitch = 42;
  rt.start(SK_CATCH, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_TRUE(a.has_stand);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, a.stand);
  // the stuck-state bug: levered to ~37 deg as ARM arrived (ARMED_WAIT), then fell back onto the nose
  Rig r;
  r.pitch = 37;
  r.tick(10);
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, r.s.state());
  r.pitch = 47;
  r.tick();
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_GET_UP, r.s.skill_request());
  // without get-up (no stand) ARMED_WAIT keeps waiting for a hand, as before
  Rig n(false);
  n.pitch = 30;
  n.tick(10);
  n.u8(SRC_STUDIO, T_ARM, 1);
  n.pitch = 60;
  n.tick(50);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, n.s.state());
}

static void test_installed_skills_load(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry(), skills::GENERATED_POLICIES, skills::N_GENERATED_POLICIES);
  TEST_ASSERT_EQUAL_INT(0, rt.unknown_tunings());
  int tuned = 0;
  for (size_t i = 0; i < skills::N_GENERATED_POLICIES; ++i) {
    const skills::Policy* p = skills::GENERATED_POLICIES[i];
    TEST_ASSERT_TRUE(p != nullptr && rt.known(p->id));
    if (p->kind == skills::POLICY_GAINS && p->id != SK_BALANCE) {
      ++tuned;
      for (uint8_t t = 0; t < p->n_tune; ++t) {  // every override really landed in the built-in
        skills::Tuning probe = rt.tuning(p->id);
        TEST_ASSERT_TRUE(probe.set(p->tune_names[t], p->tune_values[t]));
      }
    }
  }
  TEST_ASSERT_EQUAL_INT(tuned, rt.tuned_builtins());
  // a tuned get_up still runs (not an instant DONE)
  skills::Obs o;
  o.pitch = -45;
  o.stand = o.stand_cmd = 50;
  rt.start(SK_GET_UP, o);
  TEST_ASSERT_EQUAL_INT(skills::RUNNING, rt.step(o).status);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_fall_catch_resting);
  RUN_TEST(test_disarm_lowering_resting);
  RUN_TEST(test_arm_from_resting_gets_up);
  RUN_TEST(test_arm_from_fallen_and_idle_lying);
  RUN_TEST(test_getup_retries_then_fallen);
  RUN_TEST(test_disarm_and_rearm_mid_skill);
  RUN_TEST(test_estop_keeps_stand_deployed);
  RUN_TEST(test_stand_frames);
  RUN_TEST(test_skill_frames);
  RUN_TEST(test_geometry_matches_python);
  RUN_TEST(test_builtin_get_up_and_rest_down);
  RUN_TEST(test_catch_and_turn);
  RUN_TEST(test_policies_match_python);
  RUN_TEST(test_stand_manager);
  RUN_TEST(test_gains_package_tunes_the_builtin);
  RUN_TEST(test_cmd_v_action);
  RUN_TEST(test_face_down_no_stand_and_armed_wait_lying);
  RUN_TEST(test_installed_skills_load);
  return UNITY_END();
}
