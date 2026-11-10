// Crab supervisor + motion layer: parameter table vs robot.yaml, sit / stand / walk / limp
// transitions, ownership / phone priority / TTL / cmd timeout, ESTOP latch, fall + re-stand,
// low battery, calibration, servo fault. Mirrors crab_sim.Supervisor and CrabSim._control.
#include <unity.h>

#include "near.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "crab_params.h"
#include "crab_state.h"
#include "mini_json.h"
#include "repo_path.h"

using namespace crab;
using namespace crab::proto;

void setUp(void) {}
void tearDown(void) {}

// ------------------------------------------------------------------ harness
struct Rig {
  Kinematics kin;
  GaitEngine gait{kin};
  Supervisor sup;
  Motion motion{kin, gait};
  params_core::Store params{crab_params::TABLE, crab_params::COUNT};
  uint32_t now = 0;
  double q_meas[JOINTS];
  double roll = 0, pitch = 0, vbat = 12300;
  int stood_events = 0;

  Rig() {
    // sitting on the belly, legs on the sitting circle (CrabSim.reset)
    Vec3 f[LEGS];
    kin.neutral(STAND_FOOT_RADIUS_M, SIT_HEIGHT_M, f);
    kin.ik_all(f, q_meas);
    sup.begin(0);
    motion.begin(q_meas);
  }
  SupConfig sc() const {
    SupConfig c;
    c.max_speed_mm_s = params.get(crab_params::MAX_SPEED_MM_S);
    c.max_turn_mrad_s = params.get(crab_params::MAX_TURN_MRAD_S);
    c.cmd_timeout_ms = params.get(crab_params::CMD_TIMEOUT_MS);
    return c;
  }
  GaitConfig gc() const {
    GaitConfig g;
    g.step_height_mm = params.get(crab_params::STEP_HEIGHT_MM);
    g.stride_mm = params.get(crab_params::STRIDE_MM);
    g.body_height_mm = params.get(crab_params::BODY_HEIGHT_MM);
    g.cycle_s = params.get(crab_params::CYCLE_S);
    return g;
  }
  RxResult rx(uint8_t src, uint8_t type, const uint8_t* p = nullptr, size_t n = 0) {
    return sup.on_frame(now, src, type, p, n, sc());
  }
  RxResult arm(uint8_t src, bool on) {
    uint8_t b = on ? 1 : 0;
    return rx(src, T_ARM, &b, 1);
  }
  RxResult drive3(uint8_t src, int vx, int vy, int w, int ttl) {
    uint8_t p[8];
    const int16_t v[3] = {(int16_t)vx, (int16_t)vy, (int16_t)w};
    for (int i = 0; i < 3; ++i) { p[2 * i] = (uint8_t)v[i]; p[2 * i + 1] = (uint8_t)((uint16_t)v[i] >> 8); }
    p[6] = (uint8_t)ttl;
    p[7] = (uint8_t)(ttl >> 8);
    return rx(src, T_DRIVE3, p, 8);
  }
  // One 100 Hz control tick (ideal servos: measured = commanded while torque is on).
  void tick() {
    now += 10;
    const double dt = 0.01;
    sup.tick(now, dt, roll, pitch, vbat, sc());
    Request r = sup.take_request();
    const int gp = (int)params.get(crab_params::GAIT);
    if (r != REQ_NONE) motion.request(r, q_meas, gp);
    if (motion.step(dt, gc(), gp, sup.cmd(), pitch * M_PI / 180, roll * M_PI / 180, q_meas)) {
      sup.stood_up();
      ++stood_events;
    }
    if (motion.torque()) memcpy(q_meas, motion.q_cmd(), sizeof q_meas);
  }
  void run_ms(int ms, uint8_t keepalive_src = 0) {
    for (int t = 0; t < ms; t += 10) {
      if (keepalive_src && (t % 100) == 0) rx(keepalive_src, 0x01);  // HEARTBEAT
      tick();
    }
  }
};

// ------------------------------------------------------------------ params
static void test_params_match_manifest(void) {
  std::string path = repo::find("robots/crab/robot.yaml"), text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "robot.yaml");
  params_core::Store s(crab_params::TABLE, crab_params::COUNT);
  TEST_ASSERT_TRUE(s.valid());
  int n = 0;
  size_t at = 0;
  while ((at = text.find("- {id: ", at)) != std::string::npos) {
    int id;
    char name[40];
    float def, mn, mx;
    if (sscanf(text.c_str() + at, "- {id: %d, name: %39[^,], default: %f, min: %f, max: %f", &id, name, &def, &mn, &mx) == 5) {
      const params_core::Def* d = s.find((uint8_t)id);
      TEST_ASSERT_TRUE_MESSAGE(d != nullptr, name);
      TEST_ASSERT_EQUAL_STRING(name, d->name);
      EXPECT_NEAR(1e-6, def, d->def);
      EXPECT_NEAR(1e-6, mn, d->min);
      EXPECT_NEAR(1e-6, mx, d->max);
      ++n;
    }
    ++at;
  }
  TEST_ASSERT_EQUAL_INT(crab_params::COUNT, n);
  TEST_ASSERT_FALSE(s.known(31));  // Flamy's range
  TEST_ASSERT_FALSE(s.known(40));
}

static void test_param_store_clamps(void) {
  params_core::Store s(crab_params::TABLE, crab_params::COUNT);
  float a;
  TEST_ASSERT_TRUE(s.set(crab_params::STRIDE_MM, 500.0f, &a));
  EXPECT_NEAR(1e-6, 110.0, a);
  s.set(crab_params::GAIT, 1.6f);
  TEST_ASSERT_TRUE(crab_params::normalize(s, crab_params::GAIT));
  EXPECT_NEAR(1e-6, 2.0, s.get(crab_params::GAIT));
  s.set(crab_params::GAIT, 0.5f);  // Python round(0.5) == 0
  crab_params::normalize(s, crab_params::GAIT);
  EXPECT_NEAR(1e-6, 0.0, s.get(crab_params::GAIT));
  TEST_ASSERT_TRUE(s.set(crab_params::CYCLE_S, NAN, &a));
  EXPECT_NEAR(1e-6, 0.9, a);
  TEST_ASSERT_FALSE(s.set(5, 1.0f));
}

// ------------------------------------------------------------------ stand / walk / sit
static void test_arm_stands_up_then_walks(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
  TEST_ASSERT_FALSE(r.motion.torque());
  RxResult a = r.arm(SRC_STUDIO, true);
  TEST_ASSERT_TRUE(a.ack);
  TEST_ASSERT_EQUAL_INT(ACK_OK, a.status);
  TEST_ASSERT_EQUAL_INT(S_ARMED_WAIT, r.sup.state());
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.sup.owner());
  r.run_ms(100, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(MO_PREPOSE, r.motion.mode());
  TEST_ASSERT_TRUE(r.motion.torque());
  int t = 100;
  while (r.sup.state() != S_ACTIVE && t < 5000) { r.run_ms(10, SRC_STUDIO); t += 10; }
  printf("  stand-up took %d ms (prepose %.1f s + standup %.1f s)\n", t, PREPOSE_S, STANDUP_S);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
  TEST_ASSERT_TRUE(t >= 2400 && t <= 2430);
  TEST_ASSERT_EQUAL_INT(1, r.stood_events);
  // joints at the standing pose
  Vec3 f[LEGS];
  double q[JOINTS];
  r.kin.neutral(STAND_FOOT_RADIUS_M, 0.110, f);
  r.kin.ik_all(f, q);
  for (int k = 0; k < JOINTS; ++k) EXPECT_NEAR(1e-6, q[k], r.motion.q_cmd()[k]);
  // DRIVE3 crab-walk sideways: setpoint ramps at 400 mm/s^2
  TEST_ASSERT_FALSE(r.drive3(SRC_STUDIO, 0, 80, 0, 500).ack);
  r.tick();
  EXPECT_NEAR(1e-9, 4.0, r.sup.cmd()[1]);
  for (int k = 0; k < 40; ++k) { r.drive3(SRC_STUDIO, 0, 80, 0, 500); r.tick(); }
  EXPECT_NEAR(1e-9, 80.0, r.sup.cmd()[1]);
  TEST_ASSERT_TRUE(r.motion.walking());
  double tw[3];
  r.motion.twist(tw);
  EXPECT_NEAR(1e-9, 0.08, tw[1]);
  // TTL expiry: no new DRIVE -> setpoint ramps back to 0 while standing
  r.run_ms(1000, SRC_STUDIO);
  EXPECT_NEAR(1e-9, 0.0, r.sup.cmd()[1]);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
}

static void test_drive_rules(void) {
  Rig r;
  r.arm(SRC_PHONE, true);
  r.run_ms(2500, SRC_PHONE);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
  // not owner
  RxResult d = r.drive3(SRC_STUDIO, 100, 0, 0, 300);
  TEST_ASSERT_TRUE(d.ack);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, d.status);
  // bad payload
  uint8_t p[7] = {0};
  d = r.rx(SRC_PHONE, T_DRIVE3, p, 7);
  TEST_ASSERT_TRUE(d.ack);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, d.status);
  d = r.rx(SRC_PHONE, T_DRIVE, p, 6);  // DRIVE (no vy) is accepted too
  TEST_ASSERT_FALSE(d.ack);
  // speed scaled to max_speed_mm_s (150) keeping direction, w clamped to max_turn (800)
  r.drive3(SRC_PHONE, 300, 400, 5000, 2000);
  for (int k = 0; k < 100; ++k) { r.drive3(SRC_PHONE, 300, 400, 5000, 2000); r.tick(); }
  EXPECT_NEAR(1e-6, 90.0, r.sup.cmd()[0]);
  EXPECT_NEAR(1e-6, 120.0, r.sup.cmd()[1]);
  EXPECT_NEAR(1e-6, 800.0, r.sup.cmd()[2]);
  // robot / sim sources are not command sources: no ACK
  d = r.rx(3, T_ARM, p, 1);
  TEST_ASSERT_FALSE(d.ack);
}

static void test_disarm_sits_down_then_limp(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  for (int k = 0; k < 50; ++k) { r.drive3(SRC_STUDIO, 100, 0, 0, 500); r.tick(); }
  TEST_ASSERT_TRUE(r.motion.walking());
  RxResult a = r.arm(SRC_STUDIO, false);
  TEST_ASSERT_EQUAL_INT(ACK_OK, a.status);
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
  r.tick();
  TEST_ASSERT_EQUAL_INT(MO_STOPPING, r.motion.mode());  // finishes the steps first
  int t = 10;
  while (r.motion.mode() != MO_LIMP && t < 6000) { r.run_ms(10, SRC_STUDIO); t += 10; }
  printf("  disarm -> limp in %d ms\n", t);
  TEST_ASSERT_EQUAL_INT(MO_LIMP, r.motion.mode());
  TEST_ASSERT_FALSE(r.motion.torque());
  // feet ended on the sitting circle
  Vec3 f[LEGS];
  double q[JOINTS];
  r.kin.neutral(STAND_FOOT_RADIUS_M, SIT_HEIGHT_M, f);
  r.kin.ik_all(f, q);
  for (int k = 0; k < JOINTS; ++k) EXPECT_NEAR(1e-3, q[k], r.q_meas[k]);
}

static void test_estop_latches_limp(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
  RxResult e = r.rx(SRC_PHONE, T_ESTOP);  // any source
  TEST_ASSERT_TRUE(e.ack);
  TEST_ASSERT_EQUAL_INT(ACK_OK, e.status);
  TEST_ASSERT_EQUAL_INT(S_ESTOP, r.sup.state());
  r.tick();
  TEST_ASSERT_EQUAL_INT(MO_LIMP, r.motion.mode());
  TEST_ASSERT_FALSE(r.motion.torque());
  RxResult d = r.drive3(SRC_STUDIO, 100, 0, 0, 500);
  TEST_ASSERT_FALSE(d.ack);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, d.status);
  r.run_ms(2000, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_ESTOP, r.sup.state());  // latched
  r.arm(SRC_STUDIO, false);
  TEST_ASSERT_EQUAL_INT(S_ESTOP, r.sup.state());  // disarm does not clear it
  r.arm(SRC_STUDIO, true);
  TEST_ASSERT_EQUAL_INT(S_ARMED_WAIT, r.sup.state());
  r.run_ms(2500, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
}

static void test_fall_and_restand(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  r.roll = 50;
  r.tick();
  TEST_ASSERT_EQUAL_INT(S_FALLEN, r.sup.state());
  TEST_ASSERT_TRUE(r.sup.faults() & F_TILT);
  TEST_ASSERT_FALSE(r.motion.torque());
  r.roll = 20;  // not upright enough
  r.run_ms(2000, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_FALLEN, r.sup.state());
  r.roll = 5;
  r.run_ms(990, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_FALLEN, r.sup.state());
  r.run_ms(30, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_ARMED_WAIT, r.sup.state());
  TEST_ASSERT_FALSE(r.sup.faults() & F_TILT);
  r.run_ms(2500, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());
  // fallen + disarm -> IDLE, tilt cleared, no re-stand
  r.pitch = -60;
  r.tick();
  TEST_ASSERT_EQUAL_INT(S_FALLEN, r.sup.state());
  r.arm(SRC_STUDIO, false);
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
  r.pitch = 0;
  r.run_ms(2000, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
}

static void test_ownership_and_phone_priority(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.sup.owner());
  uint8_t zero = 0, one = 1;
  RxResult c = r.rx(SRC_PHONE, T_CLAIM, &zero, 1);  // the phone always may claim
  TEST_ASSERT_EQUAL_INT(ACK_OK, c.status);
  TEST_ASSERT_EQUAL_INT(SRC_PHONE, r.sup.owner());
  r.now += 500;
  c = r.rx(SRC_STUDIO, T_CLAIM, &zero, 1);  // phone heard 500 ms ago
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, c.status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.arm(SRC_STUDIO, true).status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.arm(SRC_STUDIO, false).status);
  c = r.rx(SRC_STUDIO, T_CLAIM, &one, 1);  // force
  TEST_ASSERT_EQUAL_INT(ACK_OK, c.status);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.sup.owner());
  r.rx(SRC_PHONE, T_CLAIM, &zero, 1);
  r.now += 1500;  // phone silent > 1 s: studio may claim without force
  c = r.rx(SRC_STUDIO, T_CLAIM, &zero, 1);
  TEST_ASSERT_EQUAL_INT(ACK_OK, c.status);
}

static void test_cmd_timeout(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  for (int k = 0; k < 30; ++k) { r.drive3(SRC_STUDIO, 100, 0, 0, 1000); r.tick(); }
  TEST_ASSERT_TRUE(r.sup.cmd()[0] > 50);
  r.run_ms(520);  // owner silent > cmd_timeout_ms (500)
  TEST_ASSERT_TRUE(r.sup.faults() & F_CMD_TIMEOUT);
  r.run_ms(500);
  EXPECT_NEAR(1e-9, 0.0, r.sup.cmd()[0]);
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, r.sup.state());  // keeps standing
  r.rx(SRC_STUDIO, 0x01);
  TEST_ASSERT_FALSE(r.sup.faults() & F_CMD_TIMEOUT);
}

static void test_low_battery(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  r.vbat = 10200;
  r.run_ms(1990, SRC_STUDIO);
  TEST_ASSERT_FALSE(r.sup.faults() & F_LOW_BATT);
  r.run_ms(20, SRC_STUDIO);
  TEST_ASSERT_TRUE(r.sup.faults() & F_LOW_BATT);
  for (int k = 0; k < 100; ++k) { r.drive3(SRC_STUDIO, 100, 0, 0, 500); r.tick(); }
  EXPECT_NEAR(1e-9, 50.0, r.sup.cmd()[0]);  // half speed
  r.arm(SRC_STUDIO, false);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.arm(SRC_STUDIO, true).status);
}

static void test_modes_and_calibration(void) {
  Rig r;
  uint8_t m = M_WHEELS_TEST;
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.rx(SRC_STUDIO, T_MODE, &m, 1).status);
  m = 9;
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.rx(SRC_STUDIO, T_MODE, &m, 1).status);
  m = M_CALIBRATE;
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.rx(SRC_STUDIO, T_MODE, &m, 1).status);
  TEST_ASSERT_EQUAL_INT(S_CALIBRATING, r.sup.state());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.arm(SRC_STUDIO, true).status);
  r.run_ms(2010, SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
  r.arm(SRC_STUDIO, true);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.rx(SRC_STUDIO, T_MODE, &m, 1).status);  // disarm first
  m = M_IDLE;  // MODE 0 = disarm
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.rx(SRC_STUDIO, T_MODE, &m, 1).status);
  TEST_ASSERT_FALSE(r.sup.armed());
}

static void test_servo_fault_sits_and_blocks_arm(void) {
  Rig r;
  r.arm(SRC_STUDIO, true);
  r.run_ms(2500, SRC_STUDIO);
  const uint32_t ev = r.sup.event_counter();
  r.sup.servo_fault("servo 9 not answering");
  TEST_ASSERT_TRUE(r.sup.event_counter() == ev + 1);
  TEST_ASSERT_EQUAL_STRING("servo 9 not answering", r.sup.last_event());
  TEST_ASSERT_EQUAL_INT(S_IDLE, r.sup.state());
  TEST_ASSERT_TRUE(r.sup.faults() & F_MOTOR);
  r.tick();
  TEST_ASSERT_EQUAL_INT(MO_SITDOWN, r.motion.mode());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.arm(SRC_STUDIO, true).status);
}

static void test_odometry(void) {
  Odometry o;
  const double t[3] = {0.1, 0.0, 0.0};
  for (int k = 0; k < 100; ++k) o.update(0.01, t, 0.0);
  EXPECT_NEAR(1e-6, 100.0, o.x_mm);
  for (int k = 0; k < 100; ++k) o.update(0.01, t, 270.0);  // 270 deg of yaw
  EXPECT_NEAR(1e-6, -90.0, o.heading_deg);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_params_match_manifest);
  RUN_TEST(test_param_store_clamps);
  RUN_TEST(test_arm_stands_up_then_walks);
  RUN_TEST(test_drive_rules);
  RUN_TEST(test_disarm_sits_down_then_limp);
  RUN_TEST(test_estop_latches_limp);
  RUN_TEST(test_fall_and_restand);
  RUN_TEST(test_ownership_and_phone_priority);
  RUN_TEST(test_cmd_timeout);
  RUN_TEST(test_low_battery);
  RUN_TEST(test_modes_and_calibration);
  RUN_TEST(test_servo_fault_sits_and_blocks_arm);
  RUN_TEST(test_odometry);
  return UNITY_END();
}
