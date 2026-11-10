// Crab setup skills (SKILL 64-67): supervisor acceptance rules and the SkillRunner sequences
// (servo_scan over a fake bus, zero_pose interpolation + hold, stand_test via the real Motion
// layer, imu_check). Mirrors robots/crab/sim/crab_sim.py CrabSim._sk_*.
#include <unity.h>

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>
#include <vector>

#include "crab_skills.h"
#include "crab_state.h"

using namespace crab;
using namespace crab::proto;

void setUp(void) {}
void tearDown(void) {}

static std::vector<std::string> drain(SkillRunner& r) {
  std::vector<std::string> out;
  setup_skills::Line l;
  while (r.pop_line(&l)) out.push_back(l.text);
  return out;
}

static bool has_prefix(const std::vector<std::string>& v, const char* p) {
  for (const auto& s : v)
    if (s.rfind(p, 0) == 0) return true;
  return false;
}

class FakeBus : public ServoReader {
 public:
  bool read(uint8_t id, ServoReading* r) override {
    if (id == 4) return false;  // missing
    r->pos = 2048 + id;
    r->volt = 12.1f;
    r->temp_c = id == 11 ? 72 : 30;
    r->error = 0;
    return true;
  }
};

static SkillIn in_at(uint32_t now, const double* q, MotionMode m = MO_LIMP) {
  SkillIn in;
  in.now_ms = now;
  in.imu = {0.2f, -0.1f, 0.01f, 0.0f, -0.02f, 1.0f, true};
  in.q_meas = q;
  in.motion = m;
  in.reachable = true;
  return in;
}

static void test_supervisor_skill_frames(void) {
  Supervisor s;
  SupConfig c;
  uint8_t sk[4] = {SK_SERVO_SCAN, 1, 0, 0};
  TEST_ASSERT_EQUAL_INT(ACK_OK, s.on_frame(10, SRC_STUDIO, T_SKILL, sk, 4, c).status);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, s.owner());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, s.on_frame(11, SRC_STUDIO, T_SKILL, sk, 4, c).status);  // busy
  uint8_t id, act;
  int16_t arg;
  TEST_ASSERT_TRUE(s.take_skill_request(&id, &act, &arg));
  TEST_ASSERT_EQUAL_INT(SK_SERVO_SCAN, id);
  s.skill_finished();
  TEST_ASSERT_FALSE(s.skill_busy());
  uint8_t bad[4] = {99, 1, 0, 0};
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, s.on_frame(12, SRC_STUDIO, T_SKILL, bad, 4, c).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, s.on_frame(12, SRC_STUDIO, T_SKILL, sk, 3, c).status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, s.on_frame(12, SRC_PHONE, T_SKILL, sk, 4, c).status);
  uint8_t arm = 1;
  s.on_frame(13, SRC_STUDIO, T_ARM, &arm, 1, c);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, s.on_frame(14, SRC_STUDIO, T_SKILL, sk, 4, c).status);  // needs IDLE
  uint8_t stop[4] = {SK_ZERO_POSE, 0, 0, 0};
  TEST_ASSERT_EQUAL_INT(ACK_OK, s.on_frame(15, SRC_STUDIO, T_SKILL, stop, 4, c).status);
}

static void test_servo_scan(void) {
  SkillRunner r;
  FakeBus bus;
  double q[JOINTS] = {0};
  SkillOut out;
  r.start(SK_SERVO_SCAN, 0, in_at(0, q));
  int n = 0, servos = 0;
  std::string done;
  for (uint32_t t = 10; r.active() && t < 1000; t += 10) {
    r.tick(in_at(t, q), bus, &out);
    for (const auto& s : drain(r)) {
      if (s.rfind("servo ", 0) == 0) ++servos;
      if (s.rfind("skill servo_scan done ", 0) == 0) done = s;
    }
    ++n;
  }
  TEST_ASSERT_EQUAL_INT(18, servos);
  TEST_ASSERT_EQUAL_INT(18, n);  // one servo per control tick
  TEST_ASSERT_EQUAL_STRING("skill servo_scan done FAIL 16/18 ok, check id 4, 11", done.c_str());
  r.start(SK_SERVO_SCAN, 0, in_at(0, q));
  r.tick(in_at(10, q), bus, &out);
  const auto lines = drain(r);
  TEST_ASSERT_TRUE(has_prefix(lines, "servo 1 id=1 joint=leg0_coxa pos=2049 deg=+0.1 volt=12.1 temp=30 err=0 ok"));
}

static void test_zero_pose_hold_and_release(void) {
  SkillRunner r;
  FakeBus bus;
  double q[JOINTS];
  for (int k = 0; k < JOINTS; ++k) q[k] = 0.5;
  SkillOut out;
  r.start(SK_ZERO_POSE, 2, in_at(0, q));  // hold 2 s
  r.tick(in_at(10, q), bus, &out);
  TEST_ASSERT_TRUE(out.hold_joints);
  TEST_ASSERT_TRUE(out.q[0] > 0.49 && out.q[0] <= 0.5);
  r.tick(in_at(750, q), bus, &out);
  TEST_ASSERT_TRUE(fabs(out.q[0] - 0.25) < 0.01);  // halfway (smoothstep)
  for (int k = 0; k < JOINTS; ++k) q[k] = 0.01;      // the servos got there
  r.tick(in_at(1500, q), bus, &out);
  TEST_ASSERT_TRUE(fabs(out.q[5]) < 1e-9);
  r.tick(in_at(1810, q), bus, &out);
  TEST_ASSERT_FALSE(r.active());
  TEST_ASSERT_TRUE(r.holding());
  const auto lines = drain(r);
  TEST_ASSERT_TRUE(has_prefix(lines, "zero_pose joints=18 max_err_deg=0.6 hold_s=2 ok"));
  TEST_ASSERT_TRUE(has_prefix(lines, "skill zero_pose done PASS legs straight"));
  r.tick(in_at(3000, q), bus, &out);
  TEST_ASSERT_TRUE(out.hold_joints);
  r.tick(in_at(3900, q), bus, &out);  // 1.81 + 2 s
  TEST_ASSERT_FALSE(out.hold_joints);
  TEST_ASSERT_TRUE(has_prefix(drain(r), "zero pose released"));
  // stop while holding releases at once
  r.start(SK_ZERO_POSE, 0, in_at(5000, q));
  r.tick(in_at(6900, q), bus, &out);
  TEST_ASSERT_TRUE(r.holding());
  r.stop("stopped");
  TEST_ASSERT_FALSE(r.holding());
}

static void test_stand_test_with_motion(void) {
  Kinematics kin;
  GaitEngine gait(kin);
  Motion motion(kin, gait);
  double q[JOINTS];
  Vec3 f[LEGS];
  kin.neutral(STAND_FOOT_RADIUS_M, SIT_HEIGHT_M, f);
  kin.ik_all(f, q);
  motion.begin(q);
  GaitConfig gc;
  const double cmd[3] = {0, 0, 0};
  SkillRunner r;
  FakeBus bus;
  SkillOut out;
  r.start(SK_STAND_TEST, 0, in_at(0, q, motion.mode()));
  bool stood = false;
  std::string done;
  uint32_t t = 0;
  for (; t < 15000 && r.active(); t += 10) {
    r.tick(in_at(t, q, motion.mode()), bus, &out);
    if (out.request != REQ_NONE) motion.request(out.request, q, 0);
    motion.step(0.01, gc, 0, cmd, 0, 0, q);
    memcpy(q, motion.q_cmd(), sizeof q);  // ideal servos
    if (motion.mode() == MO_ACTIVE) stood = true;
    for (const auto& s : drain(r))
      if (s.rfind("skill stand_test done ", 0) == 0) done = s;
  }
  TEST_ASSERT_TRUE(stood);
  TEST_ASSERT_EQUAL_INT(MO_LIMP, motion.mode());
  TEST_ASSERT_EQUAL_STRING("skill stand_test done PASS stood 3 s, level within 0.2 deg", done.c_str());
  TEST_ASSERT_TRUE(t > 3000 + 2400 && t < 9000);  // prepose + standup + 3 s hold + sit
}

static void test_imu_check(void) {
  SkillRunner r;
  FakeBus bus;
  double q[JOINTS] = {0};
  SkillOut out;
  r.start(SK_IMU_CHECK, 0, in_at(0, q));
  for (uint32_t t = 10; r.active() && t < 2000; t += 10) r.tick(in_at(t, q), bus, &out);
  const auto lines = drain(r);
  TEST_ASSERT_TRUE(has_prefix(lines, "imu pitch_deg=+0.20 roll_deg=-0.10"));
  TEST_ASSERT_TRUE(has_prefix(lines, "skill imu_check done PASS still"));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_supervisor_skill_frames);
  RUN_TEST(test_servo_scan);
  RUN_TEST(test_zero_pose_hold_and_release);
  RUN_TEST(test_stand_test_with_motion);
  RUN_TEST(test_imu_check);
  return UNITY_END();
}
