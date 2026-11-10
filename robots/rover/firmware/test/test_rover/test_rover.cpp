// Rover native tests: skid-steer mixer (vs RoverSim numbers), supervisor
// (IDLE -> ACTIVE, FALLEN on tip-over, re-arm, STAND/SKILL ACKs, low battery),
// and the param table vs robots/rover/robot.yaml.
#include <unity.h>

#include <math.h>
#include <stdio.h>
#include <string>
#include <string.h>
#include <stdlib.h>

#include "fwp1.h"
#include "mini_json.h"
#include "params_core.h"
#include "repo_path.h"
#include "rover_params.h"
#include "rover_skills.h"
#include "rover_supervisor.h"
#include "skid_steer.h"

using namespace fwp1;

void setUp(void) {}
void tearDown(void) {}

static const float DT = 0.005f;

// ------------------------------------------------------------ mixer
static void test_mixer_matches_rover_sim(void) {
  rover::SkidConfig c;  // defaults = robot.yaml defaults (gain 1.6, 350 mm/s)
  rover::SkidSteer s;
  // Reference values from robots/rover/sim/rover_sim.py _control (same formula, python).
  rover::SkidOut o = s.step(c, 200, 500, 10, 7600, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 16.38227, o.v_l);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 383.61773, o.v_r);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.0636677, o.duty_l);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0, o.duty_r);  // saturated
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0016273, s.yaw_integral());
  s.reset();
  o = s.step(c, 300, 0, 0, 7400, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.8412764, o.duty_l);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.8412764, o.duty_r);
  TEST_ASSERT_FLOAT_WITHIN(1e-2, 361.632, rover::no_load_mm_s(c, 7400));
  // no battery sensed: nominal 7.4 V
  TEST_ASSERT_FLOAT_WITHIN(1e-3, rover::no_load_mm_s(c, 7400), rover::no_load_mm_s(c, 0));
}

static void test_mixer_signs_deadzone_and_clamps(void) {
  rover::SkidConfig c;
  rover::SkidSteer s;
  rover::SkidOut o = s.step(c, 0, 0, 0, 7400, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, o.duty_l);  // zero is zero (no friction kick)
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, o.duty_r);
  TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, rover::side_duty(4.9f, 360));  // deadzone
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.99f * 10 / 360 + 0.02f, rover::side_duty(10, 360));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -(0.99f * 10 / 360 + 0.02f), rover::side_duty(-10, 360));
  // + w (CCW): right side faster, left back when turning in place
  s.reset();
  o = s.step(c, 0, 500, 0, 7400, DT);
  TEST_ASSERT_TRUE(o.v_r > 0 && o.v_l < 0);
  TEST_ASSERT_TRUE(o.duty_r > 0 && o.duty_l < 0);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -o.v_l, o.v_r);
  // slip gain scales the feed-forward turn
  rover::SkidConfig g1 = c;
  g1.turn_slip_gain = 1.0f;
  rover::SkidSteer a, b;
  float dv16 = a.step(c, 0, 500, 28.6479f, 7400, DT).v_r;   // yaw rate = command: no feedback
  float dv10 = b.step(g1, 0, 500, 28.6479f, 7400, DT).v_r;
  TEST_ASSERT_FLOAT_WITHIN(0.5, 1.6 * dv10, dv16);
  // side speed clamp 1.6 x max_speed
  s.reset();
  o = s.step(c, 350, 4000, 0, 7400, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 560.0, o.v_r);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -560.0, o.v_l);
  // gyro PI holds heading: robot yawing CCW with w = 0 -> correct clockwise, integral grows
  s.reset();
  for (int i = 0; i < 100; ++i) o = s.step(c, 200, 0, 20, 7400, DT);
  TEST_ASSERT_TRUE(o.v_l > o.v_r);
  TEST_ASSERT_TRUE(s.yaw_integral() < 0);
  for (int i = 0; i < 5000; ++i) s.step(c, 200, 0, 200, 7400, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -rover::YAW_I_MAX, s.yaw_integral());  // anti-windup
  // command-model side speeds (STATE v_left / v_right)
  float vl, vr;
  rover::side_speeds(100, 1000, 284, &vl, &vr);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 100 - 142, vl);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 100 + 142, vr);
}

// ------------------------------------------------------------ supervisor
struct Rig {
  rover::Supervisor s;
  params_core::Store p{rover_params::TABLE, rover_params::COUNT};
  uint32_t now = 1000;
  float pitch = 0, roll = 0, vbat = 7800;
  bool imu_ok = true;
  Rig() {
    s.begin(now);
    cfg();
  }
  void cfg() {
    using namespace rover_params;
    s.set_config(rover::config_from(p.get(MAX_SPEED_MM_S), p.get(MAX_TURN_MRAD_S), p.get(MAX_ACCEL_MM_S2),
                                    p.get(CMD_TIMEOUT_MS), p.get(FALL_ANGLE_DEG)));
  }
  safety_core::RxResult send(uint8_t src, uint8_t type, const uint8_t* b = nullptr, size_t n = 0) {
    return s.on_frame(now, src, type, b, n);
  }
  safety_core::RxResult u8(uint8_t src, uint8_t type, uint8_t v) { return send(src, type, &v, 1); }
  void drive(uint8_t src, int v, int w, int ttl) {
    uint8_t b[DRIVE_LEN];
    build_drive(b, v, w, ttl);
    send(src, T_DRIVE, b, DRIVE_LEN);
  }
  void tick(uint8_t src, int n) {
    for (int i = 0; i < n; ++i) {
      if (i % 20 == 0) {
        uint8_t hb[4];
        build_heartbeat(hb, now);
        send(src, T_HEARTBEAT, hb, 4);
      }
      now += 5;
      safety_core::TickIn in;
      in.now_ms = now;
      in.dt = DT;
      in.pitch_deg = pitch;
      in.roll_deg = roll;
      in.imu_ok = imu_ok;
      in.vbat_mv = vbat;
      s.tick(in);
    }
  }
};

static void test_idle_arm_active_and_ramp(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());  // no upright wait: the rover does not balance
  TEST_ASSERT_TRUE(r.s.motors_enabled());
  for (int i = 0; i < 6; ++i) {
    r.drive(SRC_PHONE, 1000, -5000, 300);  // clamped to 350 / 700
    r.tick(SRC_PHONE, 50);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 350.0, r.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -700.0, r.s.cmd_w());
  // accel ramp: 600 mm/s² (robot.yaml default)
  Rig q;
  q.u8(SRC_PHONE, T_ARM, 1);
  q.drive(SRC_PHONE, 300, 0, 1000);
  q.tick(SRC_PHONE, 1);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 600.0 * DT, q.s.cmd_v());
  // DRIVE3 vy ignored
  uint8_t d3[DRIVE3_LEN];
  build_drive3(d3, 100, 300, 0, 1000);
  q.send(SRC_PHONE, T_DRIVE3, d3, DRIVE3_LEN);
  q.tick(SRC_PHONE, 150);  // inside the 1000 ms ttl
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 100.0, q.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, q.s.cmd_w());
}

static void test_tip_over_and_rearm(void) {
  Rig r;
  r.u8(SRC_PHONE, T_ARM, 1);
  r.roll = 49;
  r.tick(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  r.roll = 51;  // > fall_angle_deg 50
  r.tick(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_TRUE(r.s.faults() & F_TILT);
  r.roll = 30;  // not upright yet (< 25 needed)
  r.tick(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.roll = 5;
  r.tick(SRC_PHONE, 190);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.tick(SRC_PHONE, 12);  // > 1 s upright
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  TEST_ASSERT_FALSE(r.s.faults() & F_TILT);
  // pitch tip-over too; ARM(1) from FALLEN re-arms immediately (sim)
  r.pitch = -60;
  r.tick(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.pitch = 0;
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  // disarmed robots stay down
  r.pitch = 70;
  r.tick(SRC_PHONE, 1);
  r.u8(SRC_PHONE, T_ARM, 0);
  r.pitch = 0;
  r.tick(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  // ESTOP latches
  r.u8(SRC_PHONE, T_ARM, 1);
  r.send(SRC_GAMEPAD, T_ESTOP);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  r.tick(SRC_PHONE, 100);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
}

static void test_stand_skill_calibrate_and_low_batt(void) {
  Rig r;
  uint8_t st[STAND_LEN], sk[SKILL_LEN];
  build_stand(st, 1, 4500);
  build_skill(sk, 4, 1, 9000);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.send(SRC_PHONE, T_STAND, st, STAND_LEN).status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN).status);
  r.u8(SRC_PHONE, T_CLAIM, 0);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.send(SRC_PHONE, T_STAND, st, STAND_LEN).status);
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_PHONE, T_STAND, st, 2).status);
  build_skill(sk, 4, 7, 0);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN).status);
  // calibration refused while driving
  r.u8(SRC_PHONE, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_PHONE, T_MODE, MODE_CALIBRATE_IMU).status);
  r.u8(SRC_PHONE, T_ARM, 0);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_MODE, MODE_CALIBRATE_IMU).status);
  r.s.calibration_done(true);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  // low battery: 6.6 V for 2 s -> speed and turn halved
  r.u8(SRC_PHONE, T_ARM, 1);
  r.vbat = 6500;
  for (int i = 0; i < 12; ++i) {
    r.drive(SRC_PHONE, 300, 600, 300);
    r.tick(SRC_PHONE, 40);
  }
  TEST_ASSERT_TRUE(r.s.faults() & F_LOW_BATT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 150.0, r.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 300.0, r.s.cmd_w());
}

// ------------------------------------------------------------ setup skills (SKILL 64-66)
static void test_setup_skill_frames(void) {
  Rig r;
  r.tick(SRC_STUDIO, 2);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  uint8_t sk[SKILL_LEN];
  build_skill(sk, rover_skills::CHANNEL_TEST, 1, 40);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);  // no owner: studio takes it
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.s.owner());
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN).status);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);  // one at a time
  uint8_t id, act;
  int16_t arg;
  TEST_ASSERT_TRUE(r.s.take_skill_request(&id, &act, &arg));
  TEST_ASSERT_EQUAL_INT(65, id);
  TEST_ASSERT_EQUAL_INT(1, act);
  TEST_ASSERT_EQUAL_INT(40, arg);
  TEST_ASSERT_FALSE(r.s.take_skill_request(&id, &act, &arg));
  r.s.skill_finished();
  TEST_ASSERT_FALSE(r.s.skill_busy());
  build_skill(sk, rover_skills::SUSPENSION_CHECK, 1, 0);  // manual on hardware: ACK 1 + LOG
  const uint32_t ev0 = r.s.event_counter();
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);
  TEST_ASSERT_TRUE(r.s.event_counter() > ev0);
  TEST_ASSERT_TRUE(strstr(r.s.last_event(), "manual check") != nullptr);
  build_skill(sk, 99, 1, 0);
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);
  r.u8(SRC_STUDIO, T_ARM, 1);  // armed: setup skills need IDLE
  build_skill(sk, rover_skills::IMU_CHECK, 1, 0);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);
  build_skill(sk, rover_skills::IMU_CHECK, 0, 0);  // stop is always accepted
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.send(SRC_STUDIO, T_SKILL, sk, SKILL_LEN).status);
}

static void test_channel_test_sequence(void) {
  rover_skills::Runner run;
  const setup_skills::ImuSample still = {0, 0, 0, 0, 0, 1.0f, true};
  uint32_t now = 5000;
  run.start(rover_skills::CHANNEL_TEST, 40, now);
  int first_fwd[8], first_back[8];
  for (int i = 0; i < 8; ++i) first_fwd[i] = first_back[i] = -1;
  int lines = 0, chan_lines = 0, t = 0;
  bool pass = false;
  std::string order;
  float duty[8];
  for (; run.active() && t < 20000; t += 5, now += 5) {
    run.tick(now, still, duty);
    int nonzero = 0;
    for (int c = 0; c < 8; ++c) {
      if (duty[c] != 0) ++nonzero;
      if (duty[c] > 0 && first_fwd[c] < 0) first_fwd[c] = t;
      if (duty[c] < 0 && first_back[c] < 0) first_back[c] = t;
      if (duty[c] != 0) TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.4f, fabsf(duty[c]));
    }
    TEST_ASSERT_TRUE(nonzero <= 1);  // one channel at a time
    setup_skills::Line ln;
    while (run.pop_line(&ln)) {
      ++lines;
      if (strncmp(ln.text, "ch ", 3) == 0) {
        ++chan_lines;
        order += strstr(ln.text, "name=") + 5;
        order.resize(order.size() - strlen(strstr(ln.text, " side=")));
        order += ",";
      }
      if (strcmp(ln.text, "skill channel_test done PASS 8/8 channels ran forward then back (verify each direction by eye)") == 0)
        pass = true;
    }
  }
  setup_skills::Line ln;
  while (run.pop_line(&ln))
    if (strncmp(ln.text, "skill channel_test done PASS", 28) == 0) pass = true;
  TEST_ASSERT_FALSE(run.active());
  TEST_ASSERT_EQUAL_INT(8, chan_lines);
  TEST_ASSERT_TRUE(pass);
  TEST_ASSERT_EQUAL_STRING("lff,lfr,lrf,lrr,rff,rfr,rrf,rrr,", order.c_str());
  for (int c = 0; c < 8; ++c) {
    TEST_ASSERT_TRUE(first_fwd[c] >= 0 && first_back[c] > first_fwd[c]);
    TEST_ASSERT_TRUE(abs((first_back[c] - first_fwd[c]) - 400) <= 10);  // 0.4 s forward, then back
    if (c) TEST_ASSERT_TRUE(abs((first_fwd[c] - first_fwd[c - 1]) - 900) <= 10);
  }
  // stop mid-run -> FAIL line
  run.start(rover_skills::CHANNEL_TEST, 0, now);
  run.tick(now + 5, still, duty);
  run.stop("stopped");
  bool fail = false;
  while (run.pop_line(&ln)) fail |= strcmp(ln.text, "skill channel_test done FAIL stopped") == 0;
  TEST_ASSERT_TRUE(fail);
}

static void test_imu_check(void) {
  rover_skills::Runner run;
  float duty[8];
  setup_skills::Line ln;
  for (int noisy = 0; noisy < 2; ++noisy) {
    uint32_t now = 100;
    run.start(rover_skills::IMU_CHECK, 0, now);
    for (int i = 0; run.active() && i < 400; ++i, now += 5) {
      const float n = noisy ? ((i % 2) ? 2.0f : -2.0f) : 0.05f * ((i % 3) - 1);
      const setup_skills::ImuSample s = {0.3f, -0.2f, n, 0.1f, n, 1.01f, true};
      run.tick(now, s, duty);
    }
    TEST_ASSERT_FALSE(run.active());
    std::string done;
    bool imu_line = false;
    while (run.pop_line(&ln)) {
      if (strncmp(ln.text, "imu pitch_deg=+0.30 roll_deg=-0.20", 34) == 0) imu_line = true;
      if (strncmp(ln.text, "skill imu_check done ", 21) == 0) done = ln.text + 21;
    }
    TEST_ASSERT_TRUE(imu_line);
    TEST_ASSERT_EQUAL_STRING(noisy ? "FAIL" : "PASS", done.substr(0, 4).c_str());
  }
}

// ------------------------------------------------------------ params vs robot.yaml
static void test_param_table_matches_robot_yaml(void) {
  std::string path = repo::find("robots/rover/robot.yaml");
  std::string text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "robot.yaml not found");
  params_core::Store s(rover_params::TABLE, rover_params::COUNT);
  TEST_ASSERT_TRUE(s.valid());
  int found = 0;
  size_t pos = 0;
  while ((pos = text.find("- {id:", pos)) != std::string::npos) {
    size_t eol = text.find('\n', pos);
    std::string line = text.substr(pos, eol - pos);
    pos = eol;
    int id;
    char name[40];
    double def, mn, mx;
    if (sscanf(line.c_str(), "- {id: %d, name: %39[^,], default: %lf, min: %lf, max: %lf", &id, name, &def, &mn,
               &mx) == 5) {
      const params_core::Def* d = s.find((uint8_t)id);
      TEST_ASSERT_TRUE_MESSAGE(d != nullptr, line.c_str());
      TEST_ASSERT_EQUAL_STRING_MESSAGE(name, d->name, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)def, d->def, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)mn, d->min, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)mx, d->max, line.c_str());
      ++found;
    }
  }
  TEST_ASSERT_EQUAL_INT(rover_params::COUNT, found);
  TEST_ASSERT_FALSE(s.known(11));  // Flamy ids are unknown to the rover (ACK 2)
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_mixer_matches_rover_sim);
  RUN_TEST(test_mixer_signs_deadzone_and_clamps);
  RUN_TEST(test_idle_arm_active_and_ramp);
  RUN_TEST(test_tip_over_and_rearm);
  RUN_TEST(test_stand_skill_calibrate_and_low_batt);
  RUN_TEST(test_param_table_matches_robot_yaml);
  RUN_TEST(test_setup_skill_frames);
  RUN_TEST(test_channel_test_sequence);
  RUN_TEST(test_imu_check);
  return UNITY_END();
}
