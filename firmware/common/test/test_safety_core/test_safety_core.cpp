// safety_core + params_core tests, driven through a minimal non-balancing robot
// (IDLE -(ARM)-> ACTIVE) that only implements the required hooks.
#include <unity.h>

#include <math.h>

#include "fwp1.h"
#include "params_core.h"
#include "safety_core.h"

using namespace fwp1;

void setUp(void) {}
void tearDown(void) {}

static const float DT = 0.005f;

// Minimal robot on the core: everything robot-specific is a hook.
class MiniRobot : public safety_core::Core {
 public:
  int robot_frames = 0;
  int drives_seen = 0;
  void autodrive(bool on, float v, float w) { set_auto_setpoint(on, v, w); }

 protected:
  bool drive_state(uint8_t st) const override { return st == ST_ACTIVE || st == ST_WHEELS_TEST; }
  bool fault_stops(uint8_t st) const override { return drive_state(st) || st == ST_FALLEN; }
  void apply_mode_state() override {
    if (state_ == ST_ESTOP || state_ == ST_CALIBRATING) return;
    if (!armed_) enter(ST_IDLE);
    else if (mode_ == MODE_WHEELS_TEST) enter(ST_WHEELS_TEST);
    else enter(ST_ACTIVE);
  }
  void tick_states(const safety_core::TickIn& in, bool) override {
    if (drive_state(state_) && fabsf(in.roll_deg) > cfg_.fall_angle_deg) {
      faults_ |= F_TILT;
      enter(ST_FALLEN);
    }
  }
  void on_owner_drive() override { ++drives_seen; }
  safety_core::RxResult on_robot_frame(uint32_t, uint8_t src, uint8_t type, const uint8_t*, size_t) override {
    ++robot_frames;
    if (type == T_SKILL) return {true, is_owner(src) ? (uint8_t)ACK_UNKNOWN_SKILL : (uint8_t)ACK_NOT_OWNER};
    return {false, ACK_OK};
  }
};

struct Rig {
  MiniRobot s;
  uint32_t now = 1000;
  float roll = 0, vbat = 12000;
  bool imu_ok = true, motor_ok = true;
  Rig() {
    s.begin(now);
    s.set_config(safety_core::Config());
  }
  safety_core::RxResult send(uint8_t src, uint8_t type, const uint8_t* p = nullptr, size_t n = 0) {
    return s.on_frame(now, src, type, p, n);
  }
  safety_core::RxResult u8(uint8_t src, uint8_t type, uint8_t v) { return send(src, type, &v, 1); }
  safety_core::RxResult drive(uint8_t src, int v, int w, int ttl) {
    uint8_t p[DRIVE_LEN];
    build_drive(p, v, w, ttl);
    return send(src, T_DRIVE, p, DRIVE_LEN);
  }
  void tick(int n = 1) {
    for (int i = 0; i < n; ++i) {
      now += 5;
      safety_core::TickIn in;
      in.now_ms = now;
      in.dt = DT;
      in.roll_deg = roll;
      in.imu_ok = imu_ok;
      in.vbat_mv = vbat;
      in.motor_ok = motor_ok;
      s.tick(in);
    }
  }
  void tick_alive(uint8_t src, int n) {
    for (int i = 0; i < n; ++i) {
      if (i % 20 == 0) {
        uint8_t hb[4];
        build_heartbeat(hb, now);
        send(src, T_HEARTBEAT, hb, 4);
      }
      tick();
    }
  }
};

static void test_arm_to_active_and_drive_ttl(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.drive(SRC_PHONE, 100, 0, 300).status);  // no owner yet
  auto a = r.u8(SRC_PHONE, T_ARM, 1);
  TEST_ASSERT_TRUE(a.ack);
  TEST_ASSERT_EQUAL_INT(ACK_OK, a.status);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  TEST_ASSERT_TRUE(r.s.take_reset_request());
  for (int i = 0; i < 100; ++i) {
    if (i % 10 == 0) TEST_ASSERT_FALSE(r.drive(SRC_PHONE, 300, 500, 300).ack);  // DRIVE ok: no ACK
    r.tick();
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 300.0, r.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 500.0, r.s.cmd_w());
  TEST_ASSERT_TRUE(r.s.drives_seen >= 10);
  // ttl expires -> ramp (not a jump) to 0, still ACTIVE
  r.tick_alive(SRC_PHONE, 62);
  float v1 = r.s.cmd_v();
  TEST_ASSERT_TRUE(v1 < 300.0f && v1 > 0.0f);
  r.tick_alive(SRC_PHONE, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  // ttl capped at 1000 ms, speed clamped to max
  r.drive(SRC_PHONE, 5000, 0, 60000);
  r.tick_alive(SRC_PHONE, 120);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 600.0, r.s.cmd_v());
  r.tick_alive(SRC_PHONE, 200);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  // ARM(0) -> IDLE
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 0).status);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
}

static void test_estop_from_anyone_latches(void) {
  Rig r;
  r.u8(SRC_PHONE, T_ARM, 1);
  r.drive(SRC_PHONE, 300, 0, 1000);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.send(9, T_ESTOP).status);  // unknown src id still wins
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  r.u8(SRC_PHONE, T_MODE, MODE_BALANCE);
  r.u8(SRC_PHONE, T_ARM, 0);
  r.tick_alive(SRC_PHONE, 100);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
}

static void test_ownership_and_phone_priority(void) {
  Rig r;
  r.u8(SRC_PHONE, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.drive(SRC_STUDIO, 300, 0, 300).status);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_CLAIM, 0).status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.u8(SRC_STUDIO, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.u8(SRC_STUDIO, T_MODE, MODE_IDLE).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_CLAIM, 1).status);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.s.owner());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_CLAIM, 0).status);  // phone always wins
  r.tick_alive(SRC_STUDIO, 210);  // phone silent > 1 s
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_CLAIM, 0).status);
  // robot / sim src ids are ignored for control frames
  TEST_ASSERT_FALSE(r.u8(SRC_ROBOT, T_ARM, 1).ack);
  // malformed payloads
  uint8_t bad[3] = {0};
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_DRIVE, bad, 3).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.send(SRC_STUDIO, T_ARM, bad, 2).status);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.u8(SRC_STUDIO, T_MODE, 9).status);
}

static void test_cmd_timeout_and_faults(void) {
  Rig r;
  r.u8(SRC_PHONE, T_ARM, 1);
  r.drive(SRC_PHONE, 300, 0, 1000);
  r.tick(102);  // owner silent > 500 ms
  TEST_ASSERT_TRUE(r.s.faults() & F_CMD_TIMEOUT);
  TEST_ASSERT_EQUAL_INT(ST_ACTIVE, r.s.state());
  r.tick(100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_FALSE(r.s.faults() & F_CMD_TIMEOUT);
  // IMU fault stops the motors and blocks ARM
  r.imu_ok = false;
  r.tick_alive(SRC_PHONE, safety_core::IMU_FAIL_TICKS);
  TEST_ASSERT_TRUE(r.s.faults() & F_IMU);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_PHONE, T_ARM, 1).status);
  r.imu_ok = true;
  r.tick_alive(SRC_PHONE, 210);  // recovers after 1 s of good reads
  TEST_ASSERT_FALSE(r.s.faults() & F_IMU);
  // motor fault is permanent
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_ARM, 1).status);
  r.motor_ok = false;
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  r.motor_ok = true;
  r.tick_alive(SRC_PHONE, 400);
  TEST_ASSERT_TRUE(r.s.faults() & F_MOTOR);
  // tilt hook from the robot
  Rig t;
  t.u8(SRC_PHONE, T_ARM, 1);
  t.roll = 60;
  t.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, t.s.state());
  TEST_ASSERT_TRUE(t.s.faults() & F_TILT);
}

static void test_low_battery(void) {
  Rig r;
  safety_core::Config c;
  c.vbat_low_mv = 6600;
  c.low_batt_hyst_mv = 200;
  c.low_batt_scales_turn = true;
  r.s.set_config(c);
  r.u8(SRC_PHONE, T_ARM, 1);
  r.vbat = 6500;
  r.tick_alive(SRC_PHONE, 380);
  TEST_ASSERT_FALSE(r.s.faults() & F_LOW_BATT);
  for (int i = 0; i < 200; ++i) {
    if (i % 20 == 0) r.drive(SRC_PHONE, 400, 600, 1000);
    r.tick();
  }
  TEST_ASSERT_TRUE(r.s.faults() & F_LOW_BATT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 200.0, r.s.cmd_v());  // halved
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 300.0, r.s.cmd_w());  // turn halved too (rover)
  r.u8(SRC_PHONE, T_ARM, 0);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_PHONE, T_ARM, 1).status);
  r.vbat = 6750;  // inside hysteresis: stays low
  r.tick_alive(SRC_PHONE, 500);
  TEST_ASSERT_TRUE(r.s.faults() & F_LOW_BATT);
  r.vbat = 6900;
  r.tick_alive(SRC_PHONE, 410);
  TEST_ASSERT_FALSE(r.s.faults() & F_LOW_BATT);
  // no battery sensed (USB bench) never raises LOW_BATT
  Rig b;
  b.vbat = 0;
  b.tick(1000);
  TEST_ASSERT_FALSE(b.s.faults() & F_LOW_BATT);
}

static void test_calibration_and_wheels_test(void) {
  Rig r;
  r.u8(SRC_STUDIO, T_CLAIM, 0);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_MODE, MODE_CALIBRATE_IMU).status);
  TEST_ASSERT_EQUAL_INT(ST_CALIBRATING, r.s.state());
  TEST_ASSERT_TRUE(r.s.calibration_requested());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_ARM, 1).status);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_MODE, MODE_BALANCE).status);
  r.s.calibration_done(true);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_EQUAL_INT(MODE_BALANCE, r.s.mode());
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_MODE, MODE_WHEELS_TEST).status);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_WHEELS_TEST, r.s.state());
  TEST_ASSERT_TRUE(r.s.motors_enabled());
  // ESTOP refuses calibration (default calibrate_allowed hook)
  r.send(SRC_STUDIO, T_ESTOP);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_MODE, MODE_CALIBRATE_IMU).status);
}

static void test_robot_frame_hook_and_auto_setpoint(void) {
  Rig r;
  uint8_t sk[SKILL_LEN];
  build_skill(sk, 99, 1, 0);
  auto res = r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, res.status);
  r.u8(SRC_PHONE, T_ARM, 1);
  res = r.send(SRC_PHONE, T_SKILL, sk, SKILL_LEN);
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, res.status);
  TEST_ASSERT_EQUAL_INT(2, r.s.robot_frames);
  // core-handled types never reach the hook
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(2, r.s.robot_frames);
  // autonomous setpoint (skills): overrides DRIVE, ramped, stopped by cmd timeout
  r.s.autodrive(true, 200, -400);
  r.tick_alive(SRC_PHONE, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 200.0, r.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -400.0, r.s.cmd_w());
  r.tick(300);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  // leaving the drive state clears it
  r.tick_alive(SRC_PHONE, 1);
  r.u8(SRC_PHONE, T_ARM, 0);
  r.u8(SRC_PHONE, T_ARM, 1);
  r.tick_alive(SRC_PHONE, 100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
}

// ------------------------------------------------------------ params_core
static const params_core::Def TABLE[] = {
    {32, "max_speed_mm_s", 350, 50, 600},
    {33, "max_turn_mrad_s", 700, 100, 4000},
    {36, "turn_slip_gain", 1.6f, 1.0f, 3.0f},
};

static void test_params_core_store(void) {
  params_core::Store s(TABLE, 3);
  TEST_ASSERT_TRUE(s.valid());
  TEST_ASSERT_EQUAL_INT(3, s.count());
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 350, s.get(32));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.6, s.get(36));
  float applied = 0;
  TEST_ASSERT_TRUE(s.set(32, 9999, &applied));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 600, applied);
  TEST_ASSERT_TRUE(s.set(33, NAN, &applied));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 700, applied);
  TEST_ASSERT_FALSE(s.set(34, 1));
  TEST_ASSERT_FALSE(s.set(0, 1));
  TEST_ASSERT_FALSE(s.set(200, 1));
  TEST_ASSERT_FALSE(s.known(1));
  TEST_ASSERT_EQUAL_STRING("turn_slip_gain", s.find(36)->name);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0, s.get(1));
  s.reset_defaults();
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 350, s.get(32));
  // malformed tables are flagged
  static const params_core::Def dup[] = {{40, "a", 1, 0, 2}, {40, "b", 1, 0, 2}};
  TEST_ASSERT_FALSE(params_core::Store(dup, 2).valid());
  static const params_core::Def oob[] = {{41, "a", 5, 0, 2}};
  TEST_ASSERT_FALSE(params_core::Store(oob, 1).valid());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_arm_to_active_and_drive_ttl);
  RUN_TEST(test_estop_from_anyone_latches);
  RUN_TEST(test_ownership_and_phone_priority);
  RUN_TEST(test_cmd_timeout_and_faults);
  RUN_TEST(test_low_battery);
  RUN_TEST(test_calibration_and_wheels_test);
  RUN_TEST(test_robot_frame_hook_and_auto_setpoint);
  RUN_TEST(test_params_core_store);
  return UNITY_END();
}
