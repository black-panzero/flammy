// Kickstand supervisor transitions (protocol/PROTOCOL.md "Kickstand, get-up and skills"),
// the skill runtime (built-in get_up / rest_down / catch / turn, learned policies) and the
// stand manager. Expected numbers marked "python" come from robots/flamy/sim/skill_runtime.py.
#include <unity.h>

#include <math.h>
#include <string.h>

#include <initializer_list>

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
  Rig(bool stand = true, bool front = false) {
    s.begin(now);
    safety::Config c;
    c.stand_auto = stand;
    c.getup_enable = stand;
    c.getup_max_tries = 3;
    c.front_stand = front;
    s.set_config(c);
  }
  safety::RxResult stand_which(uint8_t src, uint8_t mode, int cdeg, uint8_t which) {
    uint8_t p[STAND_WHICH_LEN];
    const size_t n = build_stand(p, mode, cdeg, which);
    return send(src, T_STAND, p, n);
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

// ------------------------------------------------------------ front kickstand
static const float D2R = 0.0174532925f;

// Quasi-static plant on the front stand: wheels off -> the nose sits on the front foot (bisection), but never
// lower than `ground` (nose + guard on the floor) and never higher than `block` (a blocked push); balance ->
// pitch decays to the trim; hold -> tips forward slowly.
struct FrontPlant {
  skills::StandGeometry g = skills::StandGeometry().mirrored();
  float pitch = 47, stand = 0, rate = 0, ground = 100, block = 0;
  float on_stand_pitch(float q_deg) const {
    float lo = -10 * D2R, hi = 90 * D2R;
    const float q = q_deg * D2R;
    if (g.foot_height(q, hi) > 0) return 90;
    for (int i = 0; i < 40; ++i) {
      float mid = 0.5f * (lo + hi);
      if (g.foot_height(q, mid) > 0) lo = mid; else hi = mid;
    }
    return 0.5f * (lo + hi) * 57.2957795f;
  }
  void step(const skills::Action& a, float cmd, float dt) {
    stand = skills::approach(stand, cmd, 400 * dt);
    float target;
    if (a.wheels == skills::W_BALANCE) target = a.trim;
    else if (a.wheels == skills::W_ACCEL) target = pitch - 60.0f * dt / 0.05f;  // the throw lifts the body
    else if (a.wheels == skills::W_HOLD) target = pitch + 3.0f;
    else {
      target = on_stand_pitch(stand);
      if (target > ground) target = ground;
      if (target < block) target = block;
    }
    const float np = pitch + (target - pitch) * 0.05f;
    rate = (np - pitch) / dt;
    pitch = np;
  }
};

static int run_front(skills::Runtime& rt, uint8_t id, FrontPlant& pl, float seconds, uint8_t* phases, int* nph,
                     float* max_rear = nullptr) {
  skills::Obs o;
  o.has_front = true;
  o.front_rest_deg = 50;
  float cmd = pl.stand, rear = 0;
  o.pitch = pl.pitch;
  o.front = pl.stand;
  o.front_cmd = cmd;
  rt.start(id, o);
  *nph = 0;
  for (int i = 0; i < (int)(seconds / DT); ++i) {
    o.pitch = pl.pitch;
    o.pitch_rate = pl.rate;
    o.front = pl.stand;
    o.front_cmd = cmd;
    o.stand = o.stand_cmd = rear;
    skills::Action a = rt.step(o);
    if ((*nph == 0 || phases[*nph - 1] != a.phase) && *nph < 16) phases[(*nph)++] = a.phase;
    if (a.has_front) cmd = skills::approach(cmd, a.front, (a.front_rate > 0 ? a.front_rate : 120) * DT);
    if (a.has_stand) rear = skills::approach(rear, a.stand, (a.stand_rate > 0 ? a.stand_rate : 120) * DT);
    if (max_rear && rear > *max_rear) *max_rear = rear;
    pl.step(a, cmd, DT);
    if (a.status != skills::RUNNING) return a.status;
  }
  return -1;
}

static bool has_phase(const uint8_t* ph, int n, uint8_t p) {
  for (int i = 0; i < n; ++i)
    if (ph[i] == p) return true;
  return false;
}

static void test_front_geometry(void) {
  skills::StandGeometry rear;
  skills::StandGeometry f = rear.mirrored();
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0, f.side);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -rear.pivot_x, f.pivot_x);
  for (float p : {5.0f, 20.0f, 40.0f, 60.0f}) {  // mirror image: front at +p == rear at -p
    TEST_ASSERT_FLOAT_WITHIN(1e-3, rear.q_touch_deg(-p), f.q_touch_deg(p));
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.0, f.foot_height(f.q_touch_deg(p) * D2R, p * D2R));
  }
  TEST_ASSERT_FLOAT_WITHIN(0.05, 50.6948, f.q_touch_deg(45));  // python: front mirror of the rear 45 deg rest
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 40.0, skills::front_rest_pitch_deg(50));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 60.0, skills::front_rest_pitch_deg(10));  // clamped to 30 from the ground
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 30.0, skills::front_rest_pitch_deg(75));
}

static void test_front_catch(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry());
  // forward fall with the front stand: fast out to the alpha-45 angle, wheels held, rear stays in
  FrontPlant pl;
  pl.pitch = 42;
  uint8_t ph[16];
  int n = 0;
  float max_rear = 0;
  skills::Obs o;
  o.has_front = true;
  o.pitch = 42;
  rt.start(SK_CATCH, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_TRUE(a.has_front);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, rt.front_geometry().q_touch_deg(45), a.front);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, skills::STAND_FAST_DPS, a.front_rate);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, a.stand);
  TEST_ASSERT_EQUAL_INT(skills::W_HOLD, a.wheels);
  pl.pitch = 20;  // still falling forward when the catch starts
  TEST_ASSERT_EQUAL_INT(skills::DONE, run_front(rt, SK_CATCH, pl, 5.0f, ph, &n, &max_rear));
  TEST_ASSERT_FLOAT_WITHIN(skills::CATCH_OK_DEG, 40.0, pl.pitch);   // front rest 50 deg from the ground
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, max_rear);
  // without a front stand: unchanged (rear in, fails off the stand -> FALLEN)
  o.has_front = false;
  rt.start(SK_CATCH, o);
  a = rt.step(o);
  TEST_ASSERT_FALSE(a.has_front);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, a.stand);
  TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
  // backward fall with a front stand fitted: rear catches, front folded
  o.has_front = true;
  o.pitch = -42;
  rt.start(SK_CATCH, o);
  a = rt.step(o);
  TEST_ASSERT_TRUE(a.has_front);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, a.front);
  TEST_ASSERT_TRUE(a.stand > 10);
}

static void test_front_get_up(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry());
  uint8_t ph[16];
  int n = 0;
  float max_rear = 0;
  // nose bumper (47 deg), nose + guard (~100 deg, wheels in the air), resting on the front stand (40 deg)
  for (float start : {47.0f, 100.0f, 40.0f}) {
    FrontPlant pl;
    pl.pitch = start;
    pl.stand = start == 40.0f ? pl.g.q_touch_deg(40) : 0;
    max_rear = 0;
    TEST_ASSERT_EQUAL_INT_MESSAGE(skills::DONE, run_front(rt, SK_GET_UP, pl, 9.0f, ph, &n, &max_rear), "front get-up");
    TEST_ASSERT_TRUE(has_phase(ph, n, PH_STAND_PUSH));
    TEST_ASSERT_FALSE(has_phase(ph, n, PH_SWING_UP));  // no wheel throw needed
    TEST_ASSERT_TRUE(has_phase(ph, n, PH_BALANCE));
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, max_rear);       // rear never levers the nose down
    TEST_ASSERT_TRUE(pl.stand < skills::GETUP_STOWED_DEG);
  }
  // push blocked at 25 deg (wheels on the floor): stall -> finishes with the wheel throw
  FrontPlant pl;
  pl.pitch = 47;
  pl.block = 25;
  TEST_ASSERT_EQUAL_INT(skills::DONE, run_front(rt, SK_GET_UP, pl, 9.0f, ph, &n));
  TEST_ASSERT_TRUE(has_phase(ph, n, PH_STAND_PUSH) && has_phase(ph, n, PH_SWING_UP));
  // blocked with the wheels in the air (> SWING_MAX_DEG): fails -> supervisor retries / FALLEN
  pl = FrontPlant();
  pl.pitch = 100;
  pl.block = 80;
  TEST_ASSERT_EQUAL_INT(skills::FAILED, run_front(rt, SK_GET_UP, pl, 9.0f, ph, &n));
  // FRONT_STALL_SWING tunable: 0 = never throw
  skills::Tuning t;
  TEST_ASSERT_TRUE(t.set("FRONT_STALL_SWING", 0.0f));
  TEST_ASSERT_TRUE(t.set("FRONT_HANDOVER_DEG", 5.0f));
  TEST_ASSERT_TRUE(t.set("FRONT_STAND_MAX_DEG", 120.0f));
  // without a front stand the face-down path is the wheel throw, as before
  skills::Obs o;
  o.pitch = 47;
  rt.start(SK_GET_UP, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_FALSE(a.has_front);
  for (int i = 0; i < 400 && a.phase == PH_DETECT; ++i) a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(PH_SWING_UP, a.phase);
}

static void test_front_stand_manager(void) {
  skills::StandGeometry g;
  skills::StandGeometry fg = g.mirrored();
  skills::StandManager m(&g, &fg);
  skills::Obs o;
  o.has_front = true;
  const float qf = fg.q_touch_deg(skills::front_rest_pitch_deg(50));
  const float qr = g.q_touch_deg(skills::rest_pitch_deg(45));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.front_target(ST_BALANCING, STAND_AUTO, 0, o, 40));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, qf, m.front_target(ST_BALANCING, STAND_DEPLOY, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, fg.q_touch_deg(30), m.front_target(ST_IDLE, STAND_DEPLOY, 6000, o, 0));
  // ESTOP upright: both stands deploy (the fall direction is not known yet)
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qf, m.front_target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qr, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  // ESTOP face down: front props the nose, rear stays where it is (would lever the nose down)
  o.pitch = 60;
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qf, m.front_target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  // ESTOP on its back: rear props, front stays where it is
  o.pitch = -60;
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qr, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, m.front_target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, m.front_target(ST_IDLE, STAND_DEPLOY, 0, o, 30));  // on its back: never
  // face down while idle / fallen: front props the nose (phone off the floor), rear in
  o.pitch = 47;
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qf, m.front_target(ST_IDLE, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qf, m.front_target(ST_FALLEN, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, m.target(ST_FALLEN, STAND_AUTO, 0, o, 30));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, m.front_target(ST_FALLEN, STAND_STOW, 0, o, 30));
  // resting on the front stand: rear stowed; nose too low -> front pushes further out over time
  o.pitch = 46;
  float q = 0;
  for (int i = 0; i < 200; ++i) q = m.front_target(ST_RESTING, STAND_AUTO, 0, o, q);
  TEST_ASSERT_TRUE(q > qf + 3);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.target(ST_RESTING, STAND_AUTO, 0, o, 50));
  // resting on the rear stand: front stowed
  o.pitch = -45;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.front_target(ST_RESTING, STAND_AUTO, 0, o, 20));
  // no front stand: front always 0, rear exactly as before (ESTOP face down still deploys)
  o.has_front = false;
  o.pitch = 60;
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, m.front_target(ST_ESTOP, STAND_DEPLOY, 0, o, 30));
  TEST_ASSERT_FLOAT_WITHIN(1e-3, qr, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0, skills::StandManager(&g).front_target(ST_IDLE, STAND_DEPLOY, 0, o, 0));
}

static void test_front_stand_frames_and_supervisor(void) {
  Rig r(true, true);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand_which(SRC_STUDIO, STAND_DEPLOY, 5500, STAND_FRONT).status);
  TEST_ASSERT_EQUAL_INT(STAND_DEPLOY, r.s.stand_override(STAND_FRONT));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 55.0, r.s.stand_rest_override_deg(STAND_FRONT));
  TEST_ASSERT_EQUAL_INT(STAND_AUTO, r.s.stand_override(STAND_REAR));  // rear untouched
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand_which(SRC_STUDIO, STAND_STOW, 0, STAND_BOTH).status);
  TEST_ASSERT_EQUAL_INT(STAND_STOW, r.s.stand_override(STAND_FRONT));
  TEST_ASSERT_EQUAL_INT(STAND_STOW, r.s.stand_override(STAND_REAR));
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.stand(SRC_STUDIO, STAND_AUTO, 0).status);  // legacy 3 bytes = rear
  TEST_ASSERT_EQUAL_INT(STAND_AUTO, r.s.stand_override(STAND_REAR));
  TEST_ASSERT_EQUAL_INT(STAND_STOW, r.s.stand_override(STAND_FRONT));
  uint8_t bad[4] = {1, 0, 0, 3};
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_STAND, bad, 4).status);  // which 3
  uint8_t five[5] = {1, 0, 0, 1, 0};
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_STAND, five, 5).status);
  r.stand_which(SRC_STUDIO, STAND_AUTO, 0, STAND_BOTH);
  // forward fall -> catch (the skill picks the front stand) -> RESTING -> ARM -> get up -> BALANCING
  r.balance();
  r.pitch = 50;
  r.tick();
  TEST_ASSERT_EQUAL_INT(ST_LOWERING, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_CATCH, r.s.skill_request());
  r.s.skill_finished(SK_CATCH, true);
  TEST_ASSERT_EQUAL_INT(ST_RESTING, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.stand_which(SRC_STUDIO, STAND_STOW, 0, STAND_FRONT).status);  // on it
  r.pitch = 40;
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_GET_UP, r.s.skill_request());
  r.s.skill_finished(SK_GET_UP, true);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  // violent forward fall the stand could not catch -> FALLEN; ARM gets up from face down
  r.pitch = 95;
  r.tick();
  r.s.skill_finished(SK_CATCH, false);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  // ESTOP: latched, stand commands refused
  r.send(SRC_PHONE, T_ESTOP);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.stand_which(SRC_STUDIO, STAND_STOW, 0, STAND_FRONT).status);
  // without a front stand: which=front refused, which=both applies to the rear only
  Rig n;
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, n.stand_which(SRC_STUDIO, STAND_DEPLOY, 0, STAND_FRONT).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, n.stand_which(SRC_STUDIO, STAND_DEPLOY, 0, STAND_BOTH).status);
  TEST_ASSERT_EQUAL_INT(STAND_DEPLOY, n.s.stand_override(STAND_REAR));
  TEST_ASSERT_EQUAL_INT(STAND_AUTO, n.s.stand_override(STAND_FRONT));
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


// ------------------------------------------------------------ parking leg / tail (StandGeometry TAIL: every Flamy with an MG90S stand)
static skills::StandGeometry tail_geometry(void) {
  skills::StandGeometry g;  // flamy_config.h FLAMY_ROBOT_SHELL = robots/flamy_shell/mjcf/flamy.xml (Flamy 3)
  g.kind = skills::TAIL;
  g.pivot_x = -0.03896f;
  g.pivot_z = 0.01832f;
  g.leg = 0.05704f;
  g.foot_r = 0.0051f;
  g.wheel_r = 0.050f;
  g.q_down = 2.94036f;   // parks 3 deg short of its hard stop: q_down is not the joint limit ...
  g.max_deg = 171.47f;   // ... max_deg is
  return g;
}
static const float QD = 168.4702f;  // q_down in degrees

// Flamy 2 (default profile) and Flamy 1 (FLAMY_ROBOT_DC): the parking leg of robots/flamy/cad/build_flamy.py,
// numbers = flamy_config.h = <robot>/cad/mass_properties.json stand.tail. The leg parks ON its hard stop.
static skills::StandGeometry park_leg_geometry(bool dc) {
  skills::StandGeometry g;
  g.kind = skills::TAIL;
  g.pivot_x = dc ? -0.054552f : -0.057734f;
  g.pivot_z = dc ? 0.030067f : 0.020351f;
  g.leg = dc ? 0.048763f : 0.047048f;
  g.foot_r = 0.006f;
  g.wheel_r = dc ? 0.033f : 0.045f;
  g.q_down = dc ? 2.897247f : 2.879793f;
  g.max_deg = dc ? 166.0f : 165.0f;
  return g;
}

static void test_tail_geometry_matches_python(void) {
  const skills::StandGeometry g = tail_geometry();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -10.0053f, g.park_pitch_deg());                   // python
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.00618f, g.foot_height(2.94036f, 0.0f));        // python: 6.2 mm clear upright
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.081731f, g.foot_height(1.0f, -3.0f * 0.0174532925f));  // python
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, g.foot_height(2.94036f, g.park_pitch_deg() * 0.0174532925f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, g.q_touch_deg(-3.0f));                       // only ever stowed or fully down
  TEST_ASSERT_TRUE(g.q_touch_deg(-3.0f) < g.max_deg - 2.5f);                       // down is short of the joint limit
  TEST_ASSERT_FLOAT_WITHIN(0.01f, g.park_pitch_deg(), g.rest_pitch(45.0f));        // one park lean, whatever stand_rest_deg says
  TEST_ASSERT_TRUE(g.tail_clear(-11.0f));
  TEST_ASSERT_FALSE(g.tail_clear(-12.0f));
  // Flamy 2 and Flamy 1: park leans of the CAD (13 and 9 deg), the leg down = on the stop = the joint limit
  const skills::StandGeometry f2 = park_leg_geometry(false), f1 = park_leg_geometry(true);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -13.0f, f2.park_pitch_deg());
  TEST_ASSERT_FLOAT_WITHIN(0.01f, -9.0f, f1.park_pitch_deg());
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.012303f, f2.foot_height(f2.q_down, 0.0f));     // python: 12.3 mm clear upright
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.008304f, f1.foot_height(f1.q_down, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, f2.max_deg, f2.q_touch_deg(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, f1.max_deg, f1.q_touch_deg(0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, skills::StandGeometry().park_pitch_deg()); // a swing leg has none
}

static void test_tail_skills(void) {
  const skills::StandGeometry g = tail_geometry();
  const float park = g.park_pitch_deg();
  skills::Runtime rt;
  rt.begin(g);
  skills::Obs o;
  o.dt = DT;
  o.fall_angle = 40;
  // parked on the tail: get_up goes straight to the balance loop and keeps the tail down until nearly upright
  o.pitch = park;
  o.stand = o.stand_cmd = QD;
  rt.start(SK_GET_UP, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(PH_BALANCE, a.phase);
  TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
  TEST_ASSERT_TRUE(a.reset_balance);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, a.stand);
  o.pitch = -4.0f;
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, a.stand);
  o.pitch = -2.0f;
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);  // stows ...
  o.pitch = -5.0f;
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);  // ... and stays stowed
  o.pitch = 0.5f;
  o.stand = o.stand_cmd = 0;
  int st = skills::RUNNING;
  for (int i = 0; i < 200 && st == skills::RUNNING; ++i) st = rt.step(o).status;
  TEST_ASSERT_EQUAL_INT(skills::DONE, st);
  // on its back: the tail cannot push, the skill fails without driving the tail into the floor
  o.pitch = -70;
  o.stand = o.stand_cmd = 0;
  rt.start(SK_GET_UP, o);
  st = skills::RUNNING;
  for (int i = 0; i < 400 && st == skills::RUNNING; ++i) {
    a = rt.step(o);
    st = a.status;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);
  }
  TEST_ASSERT_EQUAL_INT(skills::FAILED, st);
  // a fall past the park lean: catch leaves the tail alone and fails
  o.pitch = -45;
  rt.start(SK_CATCH, o);
  st = skills::RUNNING;
  for (int i = 0; i < 400 && st == skills::RUNNING; ++i) {
    a = rt.step(o);
    st = a.status;
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);
  }
  TEST_ASSERT_EQUAL_INT(skills::FAILED, st);
  // tipped back slowly (aborted get-up): the tail gets down first and the body lands on it
  o.pitch = -2;
  o.stand = o.stand_cmd = 0;
  rt.start(SK_CATCH, o);
  a = rt.step(o);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, a.stand);
  o.pitch = park;
  o.stand = o.stand_cmd = QD;
  st = skills::RUNNING;
  for (int i = 0; i < 400 && st == skills::RUNNING; ++i) st = rt.step(o).status;
  TEST_ASSERT_EQUAL_INT(skills::DONE, st);
  // rest_down: tail down while balancing, lean back, wheels off, done at the park lean
  o.pitch = 0;
  o.stand = o.stand_cmd = 0;
  rt.start(SK_REST_DOWN, o);
  a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, a.stand);
  o.stand = o.stand_cmd = QD;
  o.pitch = park;
  st = skills::RUNNING;
  for (int i = 0; i < 1200 && st == skills::RUNNING; ++i) {
    a = rt.step(o);
    st = a.status;
  }
  TEST_ASSERT_EQUAL_INT(skills::DONE, st);
  TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
}

static void test_tail_stand_manager_and_parked_arm(void) {
  const skills::StandGeometry g = tail_geometry();
  skills::StandManager m(&g);
  skills::Obs o;
  o.dt = DT;
  o.fall_angle = 40;
  o.pitch = g.park_pitch_deg();
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, m.target(ST_RESTING, STAND_AUTO, 0, o, QD));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, m.target(ST_IDLE, STAND_AUTO, 0, o, QD));   // stays where it is
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.target(ST_IDLE, STAND_AUTO, 0, o, 0));
  o.pitch = 0;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.target(ST_BALANCING, STAND_AUTO, 0, o, QD));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));    // ESTOP upright: tail down
  TEST_ASSERT_FLOAT_WITHIN(0.01f, QD, m.target(ST_IDLE, STAND_DEPLOY, 0, o, 0));
  o.pitch = -60;  // on its back: never driven into the floor
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.target(ST_ESTOP, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.target(ST_FALLEN, STAND_AUTO, 0, o, 0));
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, m.target(ST_IDLE, STAND_DEPLOY, 0, o, 0));
  // supervisor: leaning on the tail in IDLE (after a power cycle) counts like lying: ARM starts the get-up
  Rig r;
  safety::Config c;
  c.stand_auto = c.getup_enable = true;
  c.park_pitch_deg = g.park_pitch_deg();
  r.s.set_config(c);
  r.pitch = g.park_pitch_deg() + 0.8f;
  r.tick(20);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_GETTING_UP, r.s.state());
  TEST_ASSERT_EQUAL_INT(SK_GET_UP, r.s.skill_request());
  // without a tail the same lean waits for an upright body
  Rig r2;
  r2.pitch = g.park_pitch_deg();
  r2.tick(20);
  r2.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, r2.s.state());
}

// rest_down on a parking leg (Flamy 1 / 2): the wheels are only let go while the body is tipping back, and if it
// comes forward again past upright the skill balances and leans once more instead of letting it fall on its face
static void test_park_leg_rest_down_lets_go_only_tipping_back(void) {
  for (int dc = 0; dc < 2; ++dc) {
    const skills::StandGeometry g = park_leg_geometry(dc != 0);
    skills::Runtime rt;
    rt.begin(g);
    skills::Obs o;
    o.dt = DT;
    o.fall_angle = 40;
    rt.start(SK_REST_DOWN, o);
    skills::Action a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, g.max_deg, a.stand);          // leg down to the stop while still balancing
    o.stand = o.stand_cmd = g.max_deg;
    a = rt.step(o);                                               // stage 1: lean
    o.pitch = -2.0f;                                              // leaning back enough, but swinging FORWARD
    o.pitch_rate = 5.0f;
    for (int i = 0; i < 20; ++i) a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);           // not let go
    o.pitch_rate = -6.0f;                                         // tipping back
    a = rt.step(o);
    a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
    o.pitch = 1.5f;                                               // it came back up past upright
    o.pitch_rate = 8.0f;
    a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
    TEST_ASSERT_TRUE(a.reset_balance);
    o.pitch = -2.0f;                                              // second lean works
    o.pitch_rate = -6.0f;
    a = rt.step(o);
    a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
    o.pitch = g.park_pitch_deg();
    o.pitch_rate = 0;
    int st = skills::RUNNING;
    for (int i = 0; i < 1200 && st == skills::RUNNING; ++i) st = rt.step(o).status;
    TEST_ASSERT_EQUAL_INT(skills::DONE, st);
    // get-up: parked -> straight to the balance loop; flat on the back -> FAILED, the leg is never driven
    o.stand = o.stand_cmd = g.max_deg;
    rt.start(SK_GET_UP, o);
    a = rt.step(o);
    TEST_ASSERT_EQUAL_INT(PH_BALANCE, a.phase);
    TEST_ASSERT_EQUAL_INT(skills::W_BALANCE, a.wheels);
    o.pitch = -86;
    o.stand = o.stand_cmd = 0;
    rt.start(SK_GET_UP, o);
    st = skills::RUNNING;
    for (int i = 0; i < 400 && st == skills::RUNNING; ++i) {
      a = rt.step(o);
      st = a.status;
      TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);
      TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
    }
    TEST_ASSERT_EQUAL_INT(skills::FAILED, st);
  }
}

static void test_get_up_folds_the_leg_in_first_when_flat_on_the_back(void) {
  skills::Runtime rt;
  rt.begin(skills::StandGeometry());
  skills::Obs o;
  o.dt = DT;
  o.fall_angle = 40;
  o.pitch = -100;                  // flat on its back ...
  o.stand = o.stand_cmd = 60;      // ... with the leg out: it fell over the leg
  rt.start(SK_GET_UP, o);
  skills::Action a = rt.step(o);
  TEST_ASSERT_EQUAL_INT(PH_DETECT, a.phase);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, a.stand);
  TEST_ASSERT_EQUAL_INT(skills::W_OFF, a.wheels);
  o.stand = o.stand_cmd = 20;
  TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, rt.step(o).stand);
  o.stand = o.stand_cmd = 2;       // folded: now the normal get-up, pushing from zero
  rt.step(o);
  int ph = PH_DETECT;
  for (int i = 0; i < 400 && ph == PH_DETECT; ++i) ph = rt.step(o).phase;
  TEST_ASSERT_EQUAL_INT(PH_STAND_PUSH, ph);
  // resting on the leg at 45 deg is not "flat": no folding
  o.pitch = -45;
  o.stand = o.stand_cmd = 66;
  rt.start(SK_GET_UP, o);
  TEST_ASSERT_TRUE(rt.step(o).stand >= 66.0f);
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
  RUN_TEST(test_front_geometry);
  RUN_TEST(test_front_catch);
  RUN_TEST(test_front_get_up);
  RUN_TEST(test_front_stand_manager);
  RUN_TEST(test_front_stand_frames_and_supervisor);
  RUN_TEST(test_get_up_folds_the_leg_in_first_when_flat_on_the_back);
  RUN_TEST(test_tail_geometry_matches_python);
  RUN_TEST(test_tail_skills);
  RUN_TEST(test_tail_stand_manager_and_parked_arm);
  RUN_TEST(test_park_leg_rest_down_lets_go_only_tipping_back);
  return UNITY_END();
}
