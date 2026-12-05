// Controller, safety supervisor, filter and parameter-table tests.
#include <unity.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#include "comp_filter.h"
#include "controller.h"
#include "fwp1.h"
#include "mini_json.h"
#include "motor_math.h"
#include "param_table.h"
#include "repo_path.h"
#include "safety.h"

using namespace fwp1;

void setUp(void) {}
void tearDown(void) {}

static const float DT = 0.005f;

// ------------------------------------------------------------ controller
static void test_positive_pitch_gives_positive_wheel_accel(void) {
  control::BalanceController c;
  control::Gains g;
  control::Input in;
  in.pitch_deg = 5.0f;
  c.reset();
  control::Output o = c.step(g, in, DT);
  TEST_ASSERT_TRUE(o.a_cmd > 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5, g.kp_pitch * 5.0f, o.a_cmd);
  TEST_ASSERT_TRUE(o.v_wheel_mm_s > 0.0f);
  TEST_ASSERT_TRUE(o.v_left_mm_s > 0.0f && o.v_right_mm_s > 0.0f);
  // integrate: v = a*1000*dt
  TEST_ASSERT_FLOAT_WITHIN(1e-4, o.a_cmd * 1000.0f * DT, o.v_wheel_mm_s);

  // negative pitch -> backwards; positive pitch rate adds forward accel
  c.reset();
  in.pitch_deg = -5.0f;
  TEST_ASSERT_TRUE(c.step(g, in, DT).a_cmd < 0.0f);
  c.reset();
  in.pitch_deg = 0.0f;
  in.pitch_rate_dps = 20.0f;
  TEST_ASSERT_FLOAT_WITHIN(1e-5, g.kd_pitch * 20.0f, c.step(g, in, DT).a_cmd);
}

static void test_speed_loop_sign_and_tilt_clamp(void) {
  control::BalanceController c;
  control::Gains g;
  control::Input in;
  in.cmd_v_mm_s = 200.0f;  // want to go forward -> lean forward
  c.reset();
  control::Output o = c.step(g, in, DT);
  TEST_ASSERT_TRUE(o.target_pitch_deg > 0.0f);
  // first speed-loop tick also integrates one dt of error
  TEST_ASSERT_FLOAT_WITHIN(1e-4, g.kp_speed * 200.0f + g.ki_speed * 200.0f * DT, o.target_pitch_deg);
  // Robot upright with forward lean target -> wheels first go BACKWARD
  // (non-minimum phase: that is how the body is tipped forward).
  TEST_ASSERT_TRUE(o.a_cmd < 0.0f);

  // Large error: clamp to ±max_tilt, then trim added on top.
  g.pitch_trim_deg = 1.5f;
  c.reset();
  in.cmd_v_mm_s = 2000.0f;
  o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, g.max_tilt_deg + 1.5f, o.target_pitch_deg);
  c.reset();
  in.cmd_v_mm_s = -2000.0f;
  o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, -g.max_tilt_deg + 1.5f, o.target_pitch_deg);
}

static void test_speed_loop_runs_at_50hz(void) {
  control::BalanceController c;
  control::Gains g;
  g.ki_speed = 0.0f;
  control::Input in;
  c.reset();
  in.cmd_v_mm_s = 100.0f;
  float t0 = c.step(g, in, DT).target_pitch_deg;  // tick 0: speed loop runs
  in.cmd_v_mm_s = 0.0f;
  // ticks 1..3 hold the target
  for (int i = 0; i < 3; ++i) TEST_ASSERT_FLOAT_WITHIN(1e-6, t0, c.step(g, in, DT).target_pitch_deg);
  // tick 4: updated
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, c.step(g, in, DT).target_pitch_deg);
}

static void test_speed_integral_anti_windup(void) {
  control::BalanceController c;
  control::Gains g;
  control::Input in;
  in.cmd_v_mm_s = 600.0f;
  c.reset();
  for (int i = 0; i < 20000; ++i) c.step(g, in, DT);
  TEST_ASSERT_TRUE(g.ki_speed * c.speed_integral() <= g.max_tilt_deg + 1e-3f);
}

static void test_wheel_speed_clamps(void) {
  control::BalanceController c;
  control::Gains g;
  control::Input in;
  in.pitch_deg = 30.0f;  // huge accel request
  c.reset();
  control::Output o;
  for (int i = 0; i < 2000; ++i) o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, g.max_speed_mm_s, o.v_wheel_mm_s);
  TEST_ASSERT_TRUE(o.v_left_mm_s <= g.max_speed_mm_s && o.v_right_mm_s <= g.max_speed_mm_s);
  in.cmd_w_mrad_s = 3000.0f;  // with yaw on top, each wheel still clamped
  o = c.step(g, in, DT);
  TEST_ASSERT_TRUE(o.v_right_mm_s <= g.max_speed_mm_s + 1e-3f);
  TEST_ASSERT_TRUE(o.v_left_mm_s >= -g.max_speed_mm_s - 1e-3f);
  // balance first: at full common speed there is no room for a differential, the mean stays where it was
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0f, o.dv_mm_s);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, o.v_wheel_mm_s, 0.5f * (o.v_left_mm_s + o.v_right_mm_s));
  // and the turn integral does not wind up while it is limited
  for (int i = 0; i < 400; ++i) o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, c.yaw_integral());
}

static void test_yaw_ccw_makes_right_wheel_faster(void) {
  control::Gains g;
  control::BalanceController c;
  control::Input in;
  in.cmd_w_mrad_s = 1000.0f;  // 1 rad/s CCW
  c.reset();
  control::Output o = c.step(g, in, DT);
  TEST_ASSERT_TRUE(o.v_right_mm_s > o.v_left_mm_s);
  // dv = (k_yaw*1 + kp_yaw*(e + I/Ti)) * track/2 with e = 1 rad/s and I = e*DT after the first step
  TEST_ASSERT_FLOAT_WITHIN(1e-3, (g.k_yaw + g.kp_yaw * (1.0f + DT / control::YAW_TI_S)) * 88.0f, o.dv_mm_s);
  // yaw-rate feedback: already turning at the commanded rate -> only feedforward
  float dv = control::yaw_differential(g, 1000.0f, 57.29578f);
  TEST_ASSERT_FLOAT_WITHIN(1e-2, 1.0f * 88.0f, dv);
}

static void test_yaw_integral_closes_the_turn_rate_error(void) {
  // A robot that turns at only half the commanded rate (DC motors without encoders, scrubbing tyres): the
  // integral keeps raising the differential until its term reaches the limit, and it clears on reset.
  control::Gains g;
  control::BalanceController c;
  control::Input in;
  in.cmd_w_mrad_s = 1000.0f;
  in.yaw_rate_dps = 0.5f * 57.29578f;
  c.reset();
  control::Output o = c.step(g, in, DT);
  const float dv0 = o.dv_mm_s;
  for (int i = 0; i < 200; ++i) o = c.step(g, in, DT);   // 1 s: I = 0.5 rad
  TEST_ASSERT_FLOAT_WITHIN(0.5f, (g.k_yaw + g.kp_yaw * (0.5f + 0.5f * 201 * DT / control::YAW_TI_S)) * 88.0f, o.dv_mm_s);
  TEST_ASSERT_TRUE(o.dv_mm_s > dv0 + 30.0f);
  for (int i = 0; i < 20000; ++i) o = c.step(g, in, DT);  // held for 100 s: the term stops at the limit
  TEST_ASSERT_FLOAT_WITHIN(0.05f, (g.k_yaw + g.kp_yaw * 0.5f + control::YAW_I_MAX_RAD_S) * 88.0f, o.dv_mm_s);
  // turning exactly at the command with nothing integrated: feedforward only, as before
  c.reset();
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, c.yaw_integral());
  in.yaw_rate_dps = 57.29578f;
  o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-2, 88.0f, o.dv_mm_s);
  // kp_yaw = 0 switches the feedback off, integral included
  g.kp_yaw = 0.0f;
  in.yaw_rate_dps = 0.0f;
  for (int i = 0; i < 200; ++i) o = c.step(g, in, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 88.0f, o.dv_mm_s);
}

static void test_controller_is_deterministic(void) {
  control::Gains g;
  control::BalanceController a, b;
  a.reset();
  b.reset();
  control::Input in;
  for (int i = 0; i < 500; ++i) {
    in.pitch_deg = 3.0f * sinf(i * 0.05f);
    in.pitch_rate_dps = 10.0f * cosf(i * 0.05f);
    in.v_meas_mm_s = a.v_wheel();
    control::Output oa = a.step(g, in, DT), ob = b.step(g, in, DT);
    TEST_ASSERT_TRUE(memcmp(&oa, &ob, sizeof oa) == 0);
  }
}

// ------------------------------------------------------------ supervisor helpers
struct Rig {
  safety::Supervisor s;
  uint32_t now = 1000;
  float pitch = 0.0f;
  float duty = -1.0f;  // previous tick's |mean duty|, -1 = not known
  float vbat = 12000.0f;
  bool imu_ok = true;
  uint8_t seq = 0;
  Rig() {
    s.begin(now);
    safety::Config c;
    s.set_config(c);
  }
  safety::RxResult send(uint8_t src, uint8_t type, const uint8_t* p = nullptr, size_t n = 0) {
    return s.on_frame(now, src, type, p, n);
  }
  safety::RxResult u8(uint8_t src, uint8_t type, uint8_t v) { return send(src, type, &v, 1); }
  safety::RxResult drive(uint8_t src, int v, int w, int ttl) {
    uint8_t p[DRIVE_LEN];
    build_drive(p, v, w, ttl);
    return send(src, T_DRIVE, p, DRIVE_LEN);
  }
  safety::RxResult drive3(uint8_t src, int vx, int vy, int w, int ttl) {
    uint8_t p[DRIVE3_LEN];
    build_drive3(p, vx, vy, w, ttl);
    return send(src, T_DRIVE3, p, DRIVE3_LEN);
  }
  void tick(int n = 1) {
    for (int i = 0; i < n; ++i) {
      now += 5;
      safety::TickIn in;
      in.now_ms = now;
      in.dt = DT;
      in.pitch_deg = pitch;
      in.imu_ok = imu_ok;
      in.vbat_mv = vbat;
      in.duty = duty;
      s.tick(in);
    }
  }
  // tick while the owner keeps sending heartbeats every 100 ms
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
  void arm_and_balance(uint8_t src = SRC_PHONE) {
    pitch = 0.0f;
    u8(src, T_ARM, 1);
    tick_alive(src, 110);  // > 0.5 s upright
  }
};

static void test_boot_to_idle_and_arm_wait(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  r.pitch = 60.0f;  // lying on its back, out of the balance loop's reach
  auto res = r.u8(SRC_PHONE, T_ARM, 1);
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_OK, res.status);
  TEST_ASSERT_EQUAL_INT(SRC_PHONE, r.s.owner());
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, r.s.state());
  r.tick_alive(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, r.s.state());  // too far over: keep waiting
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  r.pitch = 30.0f;  // within reach (<= fall_angle 40): balancing on the next tick, nobody lifts it upright
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  TEST_ASSERT_TRUE(r.s.motors_enabled());
  TEST_ASSERT_TRUE(r.s.take_reset_request());
  TEST_ASSERT_FALSE(r.s.take_reset_request());
}

// ARM on a robot resting on its body (the shell rests at about +-27 deg): balancing at once, no lift or wheel spin
static void test_arm_self_starts_from_rest(void) {
  for (float rest : {-27.0f, 27.0f, 3.6f}) {
    Rig r;
    safety::Config c = r.s.config();
    c.fall_angle_deg = 180.0f;  // the shell's saved value: the self-start reach stays 45 deg
    r.s.set_config(c);
    r.pitch = rest;
    r.tick(10);
    r.u8(SRC_STUDIO, T_ARM, 1);
    r.tick_alive(SRC_STUDIO, 1);
    TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  }
  Rig f;
  safety::Config c = f.s.config();
  c.fall_angle_deg = 180.0f;
  f.s.set_config(c);
  f.pitch = 80.0f;  // flat on its back: wait
  f.u8(SRC_STUDIO, T_ARM, 1);
  f.tick_alive(SRC_STUDIO, 100);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, f.s.state());
}

// Full duty and a body that does not move = the wheels do nothing (motor supply off): disarm after 2 s
static void test_stall_disarms(void) {
  Rig r;
  r.arm_and_balance();
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  r.pitch = -2.5f;
  r.duty = 1.0f;
  r.tick_alive(SRC_PHONE, 390);  // 1.95 s
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  r.tick_alive(SRC_PHONE, 20);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_FALSE(r.s.armed());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  // re-arm is allowed (supply back on)
  r.duty = 0.2f;
  r.u8(SRC_PHONE, T_ARM, 1);
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  // full duty while the body swings (righting itself): no stall
  Rig m;
  m.arm_and_balance();
  m.duty = 1.0f;
  for (int i = 0; i < 1000; ++i) {  // 5 s
    m.pitch = 20.0f * sinf(i * 0.02f);
    m.tick_alive(SRC_PHONE, 1);
  }
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, m.s.state());
  // duty not known (steppers): never
  Rig n;
  n.arm_and_balance();
  n.duty = -1.0f;
  n.tick_alive(SRC_PHONE, 1000);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, n.s.state());
}

static void test_drive_ttl_expiry_ramps_to_zero(void) {
  Rig r;
  r.arm_and_balance();
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  // ramp up at max_accel (1500 mm/s²): 300 mm/s in 0.2 s
  for (int i = 0; i < 60; ++i) {  // 300 ms of 20 Hz-ish drives
    if (i % 10 == 0) r.drive(SRC_PHONE, 300, 0, 300);
    r.tick();
  }
  TEST_ASSERT_FLOAT_WITHIN(1.0, 300.0, r.s.cmd_v());
  // first ramp step is bounded by max_accel*dt
  // stop sending DRIVE: after ttl, the setpoint must ramp (not jump) to 0
  r.tick_alive(SRC_PHONE, 50);  // 250 ms, still inside last ttl (sent 250 ms ago... 300 ms ttl)
  float before = r.s.cmd_v();
  TEST_ASSERT_TRUE(before > 0.0f);
  r.tick_alive(SRC_PHONE, 12);  // ttl expires
  float v1 = r.s.cmd_v();
  TEST_ASSERT_TRUE(v1 < before);
  TEST_ASSERT_TRUE(v1 > 0.0f);  // ramping, not snapped
  float prev = v1;
  for (int i = 0; i < 40; ++i) {
    r.tick_alive(SRC_PHONE, 1);
    float v = r.s.cmd_v();
    TEST_ASSERT_TRUE(prev - v <= 1500.0f * DT + 1e-3f);  // ramp rate limit
    prev = v;
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());  // keeps balancing
}

static void test_drive_clamps_and_ttl_cap(void) {
  Rig r;
  r.arm_and_balance();
  r.drive(SRC_PHONE, 5000, -20000, 60000);
  r.tick_alive(SRC_PHONE, 300);  // 1.5 s: ttl capped at 1000 ms -> back to 0
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());
  r.drive(SRC_PHONE, 5000, -20000, 1000);
  for (int i = 0; i < 150; ++i) {
    if (i % 20 == 0) r.drive(SRC_PHONE, 5000, -20000, 1000);
    r.tick();
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 600.0, r.s.cmd_v());     // max_speed_mm_s
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -3000.0, r.s.cmd_w());   // max_turn_mrad_s
}

static void test_drive3_maps_vx_and_w_ignores_vy(void) {
  Rig r;
  r.arm_and_balance();
  // not ACKed on success, exactly like DRIVE
  safety::RxResult res = r.drive3(SRC_PHONE, 200, 500, -400, 1000);
  TEST_ASSERT_FALSE(res.ack);
  for (int i = 0; i < 150; ++i) {
    if (i % 20 == 0) r.drive3(SRC_PHONE, 200, 500, -400, 1000);
    r.tick();
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 200.0, r.s.cmd_v());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, -400.0, r.s.cmd_w());
  // same ownership and payload rules
  res = r.drive3(SRC_STUDIO, 100, 0, 0, 300);
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, res.status);
  uint8_t shortp[DRIVE_LEN] = {0};
  res = r.send(SRC_PHONE, T_DRIVE3, shortp, DRIVE_LEN);
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, res.status);
}

static void test_estop_latches_until_arm(void) {
  Rig r;
  r.arm_and_balance();
  r.drive(SRC_PHONE, 300, 0, 1000);
  auto res = r.send(SRC_GAMEPAD, T_ESTOP);  // from a non-owner: still wins
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_OK, res.status);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, r.s.cmd_v());
  // nothing but ARM(1) leaves ESTOP
  r.u8(SRC_PHONE, T_MODE, MODE_BALANCE);
  r.drive(SRC_PHONE, 300, 0, 1000);
  r.u8(SRC_PHONE, T_ARM, 0);
  r.tick_alive(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  // ESTOP from an unknown src id also accepted
  r.send(9, T_ESTOP);
  TEST_ASSERT_EQUAL_INT(ST_ESTOP, r.s.state());
  r.u8(SRC_PHONE, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_ARMED_WAIT, r.s.state());
  r.tick_alive(SRC_PHONE, 110);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
}

static void test_fall_cutoff_and_auto_recover(void) {
  Rig r;
  r.arm_and_balance();
  r.pitch = 39.0f;
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  r.pitch = 41.0f;  // > fall_angle_deg (40)
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_TRUE(r.s.faults() & F_TILT);
  r.pitch = -80.0f;
  r.tick_alive(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.pitch = 3.0f;  // held upright: needs 1 s
  r.tick_alive(SRC_PHONE, 190);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.tick_alive(SRC_PHONE, 12);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  TEST_ASSERT_FALSE(r.s.faults() & F_TILT);

  // disarmed robots do not re-arm themselves
  r.pitch = 60.0f;
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.u8(SRC_PHONE, T_ARM, 0);
  r.pitch = 0.0f;
  r.tick_alive(SRC_PHONE, 400);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
}

// ARM(0) on a fallen robot (even one lying down) returns it to IDLE, so calibrate and the wheels test work
// again (FALLEN-disarmed used to be a dead end: Setup's "Disarm first" could never be met).
// Direct law (bal_mode 1): PID on the tilt -> duty. Checked on a pendulum on a speed-source motor (duty sets the
// wheel speed through a short lag), which is what a geared TT motor is.
static control::Gains direct_gains() {
  control::Gains g;
  g.direct = true;
  g.bal_kp = 0.08f;
  g.bal_ki = 0.5f;
  g.bal_kd = 0.0025f;
  g.v_full_mm_s = 1291.0f;
  g.max_speed_mm_s = 500.0f;
  g.pitch_trim_deg = 0.0f;
  g.kp_speed = 0.0258f;
  g.ki_speed = 0.008f;
  return g;
}

static float g_pend_travel_m = 0, g_pend_speed_m_s = 0;  // set by direct_pendulum: max |x|, final |v|

// Returns the largest |pitch| in deg over the last second of `seconds`, starting leaned by `start_deg`.
// `bias_deg`: the stored upright point is off the true balance point by this much; `cmd_v`: drive command.
static float direct_pendulum(const control::Gains& g, float start_deg, float seconds, float bias_deg = 0.0f,
                             float cmd_v = 0.0f) {
  control::BalanceController c;
  c.reset();
  const float dt = 0.005f, len = 0.10f, grav = 9.81f, lag = 0.05f;
  float th = start_deg * control::DEG2RAD, om = 0, v = 0, worst = 0, x = 0;
  g_pend_travel_m = 0;
  const int n = (int)(seconds / dt);
  for (int i = 0; i < n; ++i) {
    control::Input in;
    in.pitch_deg = th / control::DEG2RAD + bias_deg;
    in.cmd_v_mm_s = cmd_v;
    in.pitch_rate_dps = om / control::DEG2RAD;
    const control::Output o = c.step(g, in, dt);
    const float v_cmd = o.v_wheel_mm_s * 0.001f;        // m/s
    const float a = (v_cmd - v) / lag;                  // wheel acceleration
    v += a * dt;
    x += v * dt;
    if (fabsf(x) > g_pend_travel_m) g_pend_travel_m = fabsf(x);
    g_pend_speed_m_s = fabsf(v);
    om += (grav * th - a) / len * dt;                   // l·θ'' = g·θ - a
    th += om * dt;
    if (fabsf(th) > 1.0f) return 90.0f;                 // fell
    if (i >= n - 200 && fabsf(th / control::DEG2RAD) > worst) worst = fabsf(th / control::DEG2RAD);
  }
  return worst;
}

static void test_direct_balances_a_pendulum_and_needs_the_integral(void) {
  control::Gains g = direct_gains();
  TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 6.0f) < 0.5f);    // recovers from 3 deg and settles
  TEST_ASSERT_TRUE(direct_pendulum(g, -3.0f, 6.0f) < 0.5f);
  g.kp_speed = g.ki_speed = 0.0f;                             // the tilt law on its own:
  TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 6.0f) < 0.5f);    // balances with the integral
  g.bal_ki = 0.0f;                                            // PD only: leans, drives, tips over
  TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 6.0f) > 30.0f);
  g.bal_ki = 0.05f;                                           // below g / v_full: still falls
  TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 6.0f) > 30.0f);
}

static void test_direct_rests_at_upright_and_does_not_wind_past_full_duty(void) {
  control::BalanceController c;
  c.reset();
  control::Gains g = direct_gains();
  g.kp_speed = g.ki_speed = 0.0f;                             // the tilt integral on its own
  control::Input in;
  control::Output o = c.step(g, in, 0.005f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, o.v_wheel_mm_s);       // at the upright point, fresh: motors off
  in.pitch_deg = 5.0f;                                        // held leaned for 20 s: saturates, no further wind-up
  for (int i = 0; i < 4000; ++i) o = c.step(g, in, 0.005f);
  TEST_ASSERT_FLOAT_WITHIN(1e-4, g.v_full_mm_s, o.v_wheel_mm_s);
  TEST_ASSERT_TRUE(g.bal_ki * c.pitch_integral() <= 1.0f + 1e-4f);
  in.pitch_deg = -5.0f;                                       // leaned the other way: reverses within 2 s
  for (int i = 0; i < 400; ++i) o = c.step(g, in, 0.005f);
  TEST_ASSERT_TRUE(o.v_wheel_mm_s < 0.0f);
}

// The stored upright point is never exactly the balance point. With speed regulation the robot stops within
// half a metre and stays; without it the tilt integral runs it to full throttle (recording 20261115-031108).
static void test_direct_holds_position_with_a_wrong_upright_point(void) {
  control::Gains g = direct_gains();
  for (float bias : {1.0f, -2.0f, 3.0f, 8.0f}) {   // 8 deg: beyond the old 5 deg limit
    TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 30.0f, bias) < 5.0f);
    TEST_ASSERT_TRUE(g_pend_travel_m < (fabsf(bias) > 5.0f ? 1.5f : 0.6f));
    TEST_ASSERT_TRUE(g_pend_speed_m_s < 0.02f);
  }
  g.kp_speed = g.ki_speed = 0.0f;                             // no speed regulation: runs away and falls
  TEST_ASSERT_TRUE(direct_pendulum(g, 3.0f, 30.0f, 1.0f) > 30.0f || g_pend_travel_m > 5.0f);
}

// Driving on the direct law. Plant: l·θ'' = grav·θ - a with l = 0.10 m; `grav` is the lean authority (speed gained
// per rad of lean per second): 9.81 with the weight 10 cm above the axle, about 1.6 on the shell Flamy as built
// (weight at the axle; fitted from the recordings of 2026-12-04). Motors: a speed source with a short lag that does
// nothing below `dead` duty (TT motors on the L298N: 0.60-0.65), driven through motor_math::dc_duty with
// `deadband` as the firmware's compensation. Script: stand 4 s, forward 6 s, stop 3 s, back 6 s, stop 3 s.
struct DriveRun {
  bool fell = false;
  float stand_rock_deg = 0;   // peak to peak, 1-4 s
  float fwd_m = 0, back_m = 0;  // travel in the forward / back part
  float fwd_v = 0, back_v = 0;  // mean speed over the last 2 s of each [m/s]
  float stop_v = 0;             // |speed| 3 s after the last stop
  float worst_deg = 0;
  float overshoot_v = 0;        // fastest it ran the WRONG way in the 3 s after the forward part [m/s]
};
static DriveRun drive_run(control::Gains g, float grav, float dead, float deadband, float vmax, float accel,
                          bool old_map = false) {
  control::BalanceController c;
  c.reset();
  DriveRun r;
  const float dt = 0.005f, len = 0.10f, lag = 0.05f;
  float th = 0, om = 0, v = 0, cmd = 0, x = 0, pmin = 99, pmax = -99, x4 = 0, x10 = 0, x13 = 0, x19 = 0;
  int nf = 0, nb = 0;
  for (int i = 0; i < 4400; ++i) {
    const float t = i * dt;
    const float want = t < 4 ? 0 : t < 10 ? vmax : t < 13 ? 0 : t < 19 ? -vmax : 0;
    cmd = cmd < want ? fminf(cmd + accel * dt, want) : fmaxf(cmd - accel * dt, want);
    control::Input in;
    in.pitch_deg = th / control::DEG2RAD + 0.5f;              // the stored upright point is half a degree off
    in.pitch_rate_dps = om / control::DEG2RAD;
    in.cmd_v_mm_s = cmd;
    const control::Output o = c.step(g, in, dt);
    float duty;
    if (old_map) {                                            // 0.9.3: the deadband added on top
      duty = o.v_wheel_mm_s / g.v_full_mm_s;
      const float m = fabsf(duty);
      duty = control::clampf(duty + (duty < 0 ? -deadband : deadband) * (m >= 0.15f ? 1.0f : m / 0.15f), -1, 1);
    } else {
      duty = motor_math::dc_duty(0, o.v_wheel_mm_s, 0, deadband, g.v_full_mm_s);
    }
    const float moved = fabsf(duty) > dead ? (fabsf(duty) - dead) / (1.0f - dead) : 0.0f;   // the real motor
    const float vt = (duty < 0 ? -moved : moved) * g.v_full_mm_s * 0.001f;
    const float a = (vt - v) / lag;
    v += a * dt;
    x += v * dt;
    om += (grav * th - a) / len * dt;
    th += om * dt;
    if (fabsf(th) > 1.0f) { r.fell = true; return r; }
    const float deg = th / control::DEG2RAD;
    if (fabsf(deg) > r.worst_deg) r.worst_deg = fabsf(deg);
    if (t >= 1 && t < 4) { pmin = fminf(pmin, deg); pmax = fmaxf(pmax, deg); }
    if (i == 800) x4 = x;
    if (i == 2000) x10 = x;
    if (i == 2600) x13 = x;
    if (i == 3800) x19 = x;
    if (t >= 8 && t < 10) { r.fwd_v += v; ++nf; }
    if (t >= 17 && t < 19) { r.back_v += v; ++nb; }
    if (t >= 10 && t < 13 && -v > r.overshoot_v) r.overshoot_v = -v;
  }
  r.stand_rock_deg = pmax - pmin;
  r.fwd_m = x10 - x4;
  r.back_m = x19 - x13;
  r.fwd_v /= nf;
  r.back_v /= nb;
  r.stop_v = fabsf(v);
  return r;
}

// the shell robot's values (BRINGUP_LOG: 2026-11-16 15:00, and kp_speed from the 0.9.4 entry)
static control::Gains shell_gains() {
  control::Gains g = direct_gains();
  g.bal_kp = 0.06f;
  g.bal_ki = 0.3f;
  g.bal_kd = 0.002f;
  g.kp_speed = 0.015f;
  g.ki_speed = 0.004f;
  return g;
}

static void test_direct_drive_command_sets_the_speed(void) {
  const control::Gains g = direct_gains();
  TEST_ASSERT_TRUE(direct_pendulum(g, 0.0f, 15.0f, 0.5f, 300.0f) < 10.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.03, 0.30f, g_pend_speed_m_s);   // regulated to the commanded speed, balanced
  TEST_ASSERT_TRUE(direct_pendulum(g, 0.0f, 15.0f, 0.5f, -300.0f) < 10.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.03, 0.30f, g_pend_speed_m_s);
}

// Forward, stop, back, stop with ideal motors, from a body with its weight well up (9.81) to the shell as built
// (1.6) and below. Until 0.9.3 this run fell at every one of these, at the stop or on the way back.
static void test_direct_forward_stop_back_stop(void) {
  for (float grav : {9.81f, 4.0f, 1.6f}) {
    for (float accel : {300.0f, 1200.0f}) {
      for (float vmax : {350.0f, 500.0f}) {
        const DriveRun r = drive_run(shell_gains(), grav, 0.0f, 0.0f, vmax, accel);
        TEST_ASSERT_FALSE(r.fell);
        TEST_ASSERT_TRUE(r.fwd_m > 0.8f);                     // it went forward
        TEST_ASSERT_TRUE(r.back_m < -0.8f);                   // and back
        TEST_ASSERT_TRUE(r.fwd_v > 0.6f * vmax * 0.001f && r.back_v < -0.6f * vmax * 0.001f);
        TEST_ASSERT_TRUE(r.worst_deg < 20.0f);
        TEST_ASSERT_TRUE(r.stop_v < 0.3f);                    // and comes to a stand after the last stop
      }
    }
  }
  // the stick let go: it brakes while the command ramps down, not in one lurch at the end that reverses it
  const DriveRun r = drive_run(shell_gains(), 9.81f, 0.0f, 0.0f, 500.0f, 300.0f);
  TEST_ASSERT_TRUE(r.overshoot_v < 0.25f);
}

// The shell Flamy as built: weight at the axle, motors that do nothing below 0.6 duty.
static void test_direct_drives_the_shell_as_built(void) {
  const float grav = 1.6f, dead = 0.6f;
  // compensated a little under the real start duty (what Studio's motor start test sets): calm, and it drives
  for (float deadband : {0.54f, 0.56f, 0.60f}) {
    const DriveRun r = drive_run(shell_gains(), grav, dead, deadband, 350.0f, 300.0f);
    TEST_ASSERT_FALSE(r.fell);
    TEST_ASSERT_TRUE(r.stand_rock_deg < 12.0f);
    TEST_ASSERT_TRUE(r.fwd_m > 0.6f && r.fwd_v > 0.15f);
    TEST_ASSERT_TRUE(r.back_m < -0.6f && r.back_v < -0.15f);
    TEST_ASSERT_TRUE(r.worst_deg < 20.0f);
  }
  // what was on the robot until 2026-12-04 (0.20 added on top): it rocks hard standing, as recorded (+-8 deg)
  const DriveRun was = drive_run(shell_gains(), grav, dead, 0.20f, 350.0f, 300.0f, true);
  TEST_ASSERT_TRUE(was.fell || was.stand_rock_deg > 15.0f);
  // a start duty that has halved (better driver, lower PWM frequency) with the compensation following it
  const DriveRun half = drive_run(shell_gains(), grav, 0.3f, 0.28f, 350.0f, 300.0f);
  TEST_ASSERT_FALSE(half.fell);
  TEST_ASSERT_TRUE(half.stand_rock_deg < 5.0f && half.fwd_m > 0.6f && half.back_m < -0.6f);
}

// Take-off and stop (0.9.6, k_accel_lean). The shell as built with everything the robot has between the law and the
// floor: weight at the axle (lean authority `grav`), motors dead below `dead`, the pulses, 30 ms of actuation delay.
// Stand 4 s, forward at 350 mm/s (ramp 300 mm/s2) for `hold` s, let go, 4 s more.
struct Takeoff {
  bool fell = false;
  float t_moving = -1;   // s after the command until the robot really runs at 150 mm/s
  float t_10cm = -1;     // ... until it has covered 10 cm
  float coast_m = 0;     // travel after the stick is let go
  float worst_deg = 0, stand_rock_deg = 0;
};
static Takeoff takeoff_run(float k_accel_lean, float grav, float dead, float hold) {
  control::Gains g = shell_gains();
  g.bal_kp = 0.04f;                                           // 0.9.5 shell profile
  g.k_accel_lean = k_accel_lean;
  control::BalanceController c;
  c.reset();
  motor_math::PulseDuty pl;
  Takeoff r;
  const float dt = 0.005f, len = 0.10f, lag = 0.05f;
  float th = 0, om = 0, v = 0, cmd = 0, x = 0, x0 = 0, xrel = 0, pmin = 99, pmax = -99;
  float q[7] = {0, 0, 0, 0, 0, 0, 0};
  const int n = (int)((8.0f + hold) / dt);
  for (int i = 0; i < n; ++i) {
    const float t = i * dt;
    const float want = (t >= 4 && t < 4 + hold) ? 350.0f : 0.0f;
    cmd = cmd < want ? fminf(cmd + 300.0f * dt, want) : fmaxf(cmd - 300.0f * dt, want);
    control::Input in;
    in.pitch_deg = th / control::DEG2RAD + 0.5f;
    in.pitch_rate_dps = om / control::DEG2RAD;
    in.cmd_v_mm_s = cmd;
    const control::Output o = c.step(g, in, dt);
    const float pc = pl.step(o.v_wheel_mm_s / g.v_full_mm_s, 0.25f);
    for (int k = 0; k < 6; ++k) q[k] = q[k + 1];
    q[6] = motor_math::dc_duty(0, pc * g.v_full_mm_s, 0, 0.56f, g.v_full_mm_s);
    const float duty = q[0];
    const float moved = fabsf(duty) > dead ? (fabsf(duty) - dead) / (1.0f - dead) : 0.0f;
    const float vt = (duty < 0 ? -moved : moved) * g.v_full_mm_s * 0.001f;
    const float a = (vt - v) / lag;
    v += a * dt;
    x += v * dt;
    om += (grav * th - a) / len * dt;
    th += om * dt;
    if (fabsf(th) > 1.0f) { r.fell = true; return r; }
    const float deg = th / control::DEG2RAD;
    if (fabsf(deg) > r.worst_deg) r.worst_deg = fabsf(deg);
    if (t >= 1 && t < 4) { pmin = fminf(pmin, deg); pmax = fmaxf(pmax, deg); }
    if (i == 800) x0 = x;
    if (t >= 4) {
      if (r.t_moving < 0 && v > 0.15f) r.t_moving = t - 4;
      if (r.t_10cm < 0 && x - x0 > 0.10f) r.t_10cm = t - 4;
    }
    if (i == (int)((4.0f + hold) / dt)) xrel = x;
  }
  r.coast_m = x - xrel;
  r.stand_rock_deg = pmax - pmin;
  return r;
}

static void test_direct_takeoff_and_stop_follow_the_command(void) {
  // as recorded on 2026-12-05 (fw 0.9.5): the wheels drive 1.8 s after the stick and the robot runs on after it
  const Takeoff was = takeoff_run(0.0f, 1.6f, 0.6f, 5.0f);
  const Takeoff now = takeoff_run(0.02f, 1.6f, 0.6f, 5.0f);   // 0.9.6 shell profile
  printf("shell take-off: moving after %.2f -> %.2f s, 10 cm after %.2f -> %.2f s, coast %.2f -> %.2f m, worst tilt %.1f -> %.1f deg\n",
         was.t_moving, now.t_moving, was.t_10cm, now.t_10cm, was.coast_m, now.coast_m, was.worst_deg, now.worst_deg);
  TEST_ASSERT_FALSE(was.fell);
  TEST_ASSERT_TRUE(was.t_moving > 1.3f && was.coast_m > 0.4f);
  TEST_ASSERT_FALSE(now.fell);
  TEST_ASSERT_TRUE(now.t_moving > 0 && now.t_moving < 0.6f * was.t_moving);
  TEST_ASSERT_TRUE(now.t_10cm < 0.7f * was.t_10cm);
  TEST_ASSERT_TRUE(fabsf(now.coast_m) < 0.2f);
  TEST_ASSERT_TRUE(now.worst_deg < 13.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.01f, was.stand_rock_deg, now.stand_rock_deg);   // standing is not touched
  // a body that answers a lean less or more than the fit, a start duty above the compensation, a short tap
  for (float grav : {1.2f, 1.6f, 2.5f}) {
    for (float dead : {0.6f, 0.65f}) {
      for (float hold : {0.8f, 5.0f}) {
        const Takeoff r = takeoff_run(0.02f, grav, dead, hold);
        TEST_ASSERT_FALSE(r.fell);
        TEST_ASSERT_TRUE(r.worst_deg < 20.0f);
        TEST_ASSERT_TRUE(fabsf(r.coast_m) < 0.35f);
      }
    }
  }
}

// The term alone (speed loop off): forward while the command rises, gone at a steady command, back while it falls.
static void test_direct_accel_lean_is_only_there_while_the_command_changes(void) {
  control::Gains g = shell_gains();
  g.kp_speed = g.ki_speed = 0.0f;
  g.k_accel_lean = 0.02f;
  control::BalanceController c;
  c.reset();
  control::Input in;
  float cmd = 0, rising = 0, steady = 0, falling = 0;
  for (int i = 0; i < 1200; ++i) {
    const float want = i < 600 ? 350.0f : 0.0f;
    cmd = cmd < want ? fminf(cmd + 300.0f * 0.005f, want) : fmaxf(cmd - 300.0f * 0.005f, want);
    in.cmd_v_mm_s = cmd;
    const control::Output o = c.step(g, in, 0.005f);
    if (i == 150) rising = o.target_pitch_deg;     // 0.75 s into the ramp up
    if (i == 550) steady = o.target_pitch_deg;     // 1.6 s after it ended
    if (i == 750) falling = o.target_pitch_deg;    // 0.75 s into the ramp down
  }
  TEST_ASSERT_FLOAT_WITHIN(0.2f, 6.0f, rising);    // 300 mm/s2 x 0.02 deg per mm/s2
  TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, steady);
  TEST_ASSERT_FLOAT_WITHIN(0.2f, -6.0f, falling);
  g.k_accel_lean = 0.0f;                           // off: the target never moves (0.9.5)
  c.reset();
  cmd = 0;
  for (int i = 0; i < 300; ++i) {
    cmd = fminf(cmd + 300.0f * 0.005f, 350.0f);
    in.cmd_v_mm_s = cmd;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, c.step(g, in, 0.005f).target_pitch_deg);
  }
}

// Small commands as pulses (0.9.5, motor_math::PulseDuty): off = unchanged; below the band the average equals the
// command and every pulse is the band itself; above the band the command passes.
static void test_pulse_duty(void) {
  motor_math::PulseDuty p;
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.1f, p.step(0.1f, 0.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -0.4f, p.step(-0.4f, 0.25f));
  for (float c : {0.02f, 0.1f, -0.15f, 0.24f}) {
    motor_math::PulseDuty q;
    float sum = 0;
    for (int i = 0; i < 1000; ++i) {
      const float o = q.step(c, 0.25f);
      TEST_ASSERT_TRUE(o == 0.0f || fabsf(fabsf(o) - 0.25f) < 1e-6f);
      TEST_ASSERT_TRUE(o * c >= 0.0f);
      sum += o;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.002f, c, sum / 1000.0f);
  }
}

// Standing on the plant fitted to recording 20261205-004734 (shell, fw 0.9.4): the motors give no torque below
// 0.55 duty and the same torque (-2000 deg/s2 of body tilt acceleration) above 0.65, 25 ms late, torque building over
// 10 ms; weight at the axle. 0.9.4 (no pulses, bal_kp 0.06) shakes at about 4 Hz with the duty pinned above the
// start duty, as the robot did (30 ms late in all); 0.9.5 (pulses under 0.25, bal_kp 0.04) stands within a fraction of a degree.
static float shell_standing_std(float kp, float band, float push_dps = 0.0f, float* worst = nullptr) {
  control::Gains g = shell_gains();
  g.bal_kp = kp;
  control::BalanceController c;
  c.reset();
  motor_math::PulseDuty pl;
  const float dt = 0.005f;
  float th = 0.05f, om = 0, ul = 0, s = 0, s2 = 0, w = 0;
  int n = 0;
  float q[6] = {0, 0, 0, 0, 0, 0};  // 30 ms
  for (int i = 0; i < 2400; ++i) {
    if (push_dps != 0.0f && i == 1400) om += push_dps * control::DEG2RAD;
    control::Input in;
    in.pitch_deg = th / control::DEG2RAD + 0.5f;
    in.pitch_rate_dps = om / control::DEG2RAD;
    const control::Output o = c.step(g, in, dt);
    const float cmd = pl.step(o.v_wheel_mm_s / g.v_full_mm_s, band);
    const float duty = motor_math::dc_duty(0, cmd * g.v_full_mm_s, 0, 0.56f, g.v_full_mm_s);
    const float d = q[0];
    for (int k = 0; k < 5; ++k) q[k] = q[k + 1];
    q[5] = duty;
    const float m = fabsf(d);
    const float u = (m <= 0.55f ? 0.0f : m >= 0.65f ? 1.0f : (m - 0.55f) / 0.1f) * (d < 0 ? -1.0f : 1.0f);
    ul += (u - ul) * dt / 0.01f;  // torque builds over 10 ms
    const float alpha = (-2000.0f * ul - 20.0f * om / control::DEG2RAD + 16.0f * th / control::DEG2RAD) * control::DEG2RAD;
    om += alpha * dt;
    th += om * dt;
    const float deg = th / control::DEG2RAD;
    if (fabsf(deg) > w && i >= 400) w = fabsf(deg);
    if (i >= 400 && i < 1400) { s += deg; s2 += deg * deg; ++n; }
  }
  if (worst) *worst = w;
  const float mean = s / n;
  return sqrtf(fmaxf(0.0f, s2 / n - mean * mean));
}

static void test_shell_stands_still_with_pulses(void) {
  const float was = shell_standing_std(0.06f, 0.0f);   // 0.9.4 on the robot
  const float now = shell_standing_std(0.04f, 0.25f);  // 0.9.5 shell profile
  printf("shell standing std: 0.9.4 %.2f deg, 0.9.5 %.2f deg\n", was, now);
  TEST_ASSERT_TRUE(was > 1.5f);
  TEST_ASSERT_TRUE(now < 0.5f);
  float w_was = 0, w_now = 0;  // a 200 deg/s shove
  shell_standing_std(0.06f, 0.0f, 200.0f, &w_was);
  shell_standing_std(0.04f, 0.25f, 200.0f, &w_now);
  printf("shell 200 deg/s shove, worst: 0.9.4 %.1f deg, 0.9.5 %.1f deg\n", w_was, w_now);
  TEST_ASSERT_TRUE(w_now < 15.0f && w_now < w_was);
}

static void test_direct_drive_command_leans_the_target(void) {
  control::BalanceController c;
  c.reset();
  const control::Gains g = direct_gains();
  control::Input in;
  in.cmd_v_mm_s = 100.0f;
  const control::Output o = c.step(g, in, 0.005f);
  // lean forward to go: kp_speed deg per mm/s under the commanded speed (the integral adds to it with time)
  TEST_ASSERT_FLOAT_WITHIN(0.02, g.kp_speed * 100.0f, o.target_pitch_deg);
  {  // over the commanded speed it leans back at once, also while a command is held (braking, reversals)
    control::BalanceController d;
    d.reset();
    control::Input id;
    id.cmd_v_mm_s = 100.0f;
    id.pitch_deg = 20.0f;                                     // held forward: the duty (speed estimate) saturates
    float lowest = 99.0f;
    for (int k = 0; k < 2000; ++k) lowest = fminf(lowest, d.step(g, id, 0.005f).target_pitch_deg);
    TEST_ASSERT_TRUE(lowest < g.pitch_trim_deg - 5.0f);
    TEST_ASSERT_TRUE(lowest >= g.pitch_trim_deg - control::DIRECT_MAX_LEAN_DEG - 1e-3f);   // within its limit
  }
  {  // the speed integral does not wind past the limit: it comes off the limit as soon as the error turns
    control::BalanceController s2;
    s2.reset();
    control::Gains g2 = direct_gains();
    control::Input i2;
    i2.pitch_deg = 30.0f;                                     // held far forward: duty and the regulation saturate
    for (int k = 0; k < 4000; ++k) s2.step(g2, i2, 0.005f);
    TEST_ASSERT_TRUE(s2.step(g2, i2, 0.005f).target_pitch_deg < -11.0f);
    TEST_ASSERT_TRUE(fabsf(g2.ki_speed * s2.speed_integral()) <= control::DIRECT_MAX_LEAN_DEG + 1e-3f);
  }
  {  // take_speed_trim moves the learned angle into the upright point without changing the target
    control::BalanceController s3;
    s3.reset();
    control::Gains g3 = direct_gains();
    g3.kp_speed = 0.002f;                                     // held in the hand (open loop): keep it from latching
    control::Input i3;
    i3.pitch_deg = 0.6f;                                      // small, so the regulation is not at its limit
    for (int k = 0; k < 60; ++k) s3.step(g3, i3, 0.005f);
    const float before = s3.step(g3, i3, 0.005f).target_pitch_deg;
    const float c = s3.take_speed_trim(g3, 0.5f);
    TEST_ASSERT_TRUE(fabsf(c) > 1e-4f && fabsf(c) <= 0.5f + 1e-5f);
    g3.pitch_trim_deg += c;
    TEST_ASSERT_FLOAT_WITHIN(0.15f, before, s3.step(g3, i3, 0.005f).target_pitch_deg);
  }
  {  // the command reaches the wheels through the lean only
    control::BalanceController d;
    d.reset();
    control::Gains gd = direct_gains();
    control::Input id;
    id.cmd_v_mm_s = -200.0f;
    const control::Output first = d.step(gd, id, 0.005f);
    TEST_ASSERT_TRUE(first.target_pitch_deg < 0.0f);          // leans back to go back
    TEST_ASSERT_TRUE(first.v_wheel_mm_s > 0.0f);              // the wheels first step forward, under the lean
    TEST_ASSERT_TRUE(first.v_wheel_mm_s < 0.5f * gd.v_full_mm_s);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0f, o.a_cmd);
  in.cmd_w_mrad_s = 1000.0f;                                  // turning: right wheel faster
  const control::Output t2 = c.step(g, in, 0.005f);
  TEST_ASSERT_TRUE(t2.v_right_mm_s > t2.v_left_mm_s);
}

// IMU mounting learned from gravity: whatever way the chip is fitted, the pose set as upright reads pitch 0,
// and after "forward" a forward lean reads positive.
static float pitch_of(const float R[9], const float acc[3]) {
  float b[3];
  imu_math::frame_apply(R, acc, b);
  return imu_math::accel_pitch_deg(b[0], b[2]);
}

static void test_imu_mounting_from_gravity(void) {
  const float ups[][3] = {{0, 0, 1}, {0, 0, -1}, {1, 0, 0}, {0, -1, 0}, {0.6f, 0.0f, -0.8f}, {0.1f, 0.7f, 0.7f}};
  for (const auto& up : ups) {
    float R[9];
    imu_math::frame_from_orient(0, R);
    float u[3] = {up[0], up[1], up[2]};
    imu_math::frame_norm3(u);
    TEST_ASSERT_TRUE(imu_math::frame_set_up(u, R));
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0f, pitch_of(R, u));
    // rows stay orthonormal and right-handed (x × y = z)
    const float cx = R[1] * R[5] - R[2] * R[4], cy = R[2] * R[3] - R[0] * R[5], cz = R[0] * R[4] - R[1] * R[3];
    TEST_ASSERT_FLOAT_WITHIN(1e-4, R[6], cx);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, R[7], cy);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, R[8], cz);
    // lean 20 deg towards an arbitrary horizontal direction f, call that forward
    float f[3] = {R[0] * 0.3f - R[3] * 0.95f, R[1] * 0.3f - R[4] * 0.95f, R[2] * 0.3f - R[5] * 0.95f};
    imu_math::frame_norm3(f);
    const float c = cosf(20.0f / imu_math::RAD2DEG), s = sinf(20.0f / imu_math::RAD2DEG);
    const float lean[3] = {c * u[0] - s * f[0], c * u[1] - s * f[1], c * u[2] - s * f[2]};
    TEST_ASSERT_TRUE(imu_math::frame_set_forward(lean, R));
    TEST_ASSERT_FLOAT_WITHIN(0.05, 20.0f, pitch_of(R, lean));
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0.0f, pitch_of(R, u));
    const float small[3] = {u[0] - 0.05f * f[0], u[1] - 0.05f * f[1], u[2] - 0.05f * f[2]};
    TEST_ASSERT_FALSE(imu_math::frame_set_forward(small, R));   // under 8 deg: refused
  }
  float R[9];
  imu_math::frame_from_orient(0, R);
  const float freefall[3] = {0.1f, 0.0f, 0.2f};
  TEST_ASSERT_FALSE(imu_math::frame_set_up(freefall, R));
}

static void test_disarm_while_fallen_goes_idle(void) {
  Rig r;
  r.arm_and_balance();
  r.pitch = 70.0f;
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_EQUAL_INT(ST_FALLEN, r.s.state());
  r.u8(SRC_PHONE, T_ARM, 0);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_FALSE(r.s.faults() & F_TILT);
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  r.u8(SRC_PHONE, T_MODE, MODE_WHEELS_TEST);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());  // mode set, not armed yet
  r.u8(SRC_PHONE, T_MODE, MODE_CALIBRATE_IMU);
  TEST_ASSERT_EQUAL_INT(ST_CALIBRATING, r.s.state());
}

static void test_owner_refusal_and_phone_priority(void) {
  Rig r;
  r.arm_and_balance(SRC_PHONE);
  // studio may not drive
  auto res = r.drive(SRC_STUDIO, 300, 0, 300);
  TEST_ASSERT_TRUE(res.ack);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, res.status);
  r.tick_alive(SRC_PHONE, 40);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, r.s.cmd_v());
  // studio CLAIM refused while phone active
  res = r.u8(SRC_STUDIO, T_CLAIM, 0);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, res.status);
  TEST_ASSERT_EQUAL_INT(SRC_PHONE, r.s.owner());
  // studio ARM is an implicit claim -> also refused
  res = r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, res.status);
  // studio MODE refused (not owner)
  res = r.u8(SRC_STUDIO, T_MODE, MODE_IDLE);
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, res.status);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  // force=1 wins
  res = r.u8(SRC_STUDIO, T_CLAIM, 1);
  TEST_ASSERT_EQUAL_INT(ACK_OK, res.status);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.s.owner());
  // now the phone is the one refused for DRIVE...
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, r.drive(SRC_PHONE, 100, 0, 300).status);
  // ...but a phone CLAIM always succeeds
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_PHONE, T_CLAIM, 0).status);
  TEST_ASSERT_EQUAL_INT(SRC_PHONE, r.s.owner());
  // once the phone is silent > 1 s, a plain studio CLAIM succeeds
  r.tick_alive(SRC_STUDIO, 210);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_CLAIM, 0).status);
  TEST_ASSERT_EQUAL_INT(SRC_STUDIO, r.s.owner());
  // no owner -> nobody drives
  Rig q;
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, q.drive(SRC_PHONE, 100, 0, 300).status);
  // robot/sim src ids are ignored for control frames
  TEST_ASSERT_FALSE(q.u8(SRC_ROBOT, T_ARM, 1).ack);
  TEST_ASSERT_EQUAL_INT(0, q.s.owner());
}

static void test_cmd_timeout_fault(void) {
  Rig r;
  r.arm_and_balance();
  r.drive(SRC_PHONE, 300, 0, 1000);
  r.tick(100);  // owner silent 500 ms (cmd_timeout_ms default 500)
  r.tick(2);
  TEST_ASSERT_TRUE(r.s.faults() & F_CMD_TIMEOUT);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());  // keeps balancing
  r.tick(100);
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 0.0, r.s.cmd_v());  // setpoint -> 0
  // any owner frame clears it
  r.tick_alive(SRC_PHONE, 1);
  TEST_ASSERT_FALSE(r.s.faults() & F_CMD_TIMEOUT);
}

static void test_low_battery_and_imu_fault(void) {
  Rig r;
  r.vbat = 10000.0f;  // < 10500
  r.tick_alive(SRC_PHONE, 380);  // 1.9 s: not yet (2 s hold)
  TEST_ASSERT_FALSE(r.s.faults() & F_LOW_BATT);
  r.tick_alive(SRC_PHONE, 30);
  TEST_ASSERT_TRUE(r.s.faults() & F_LOW_BATT);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_PHONE, T_ARM, 1).status);
  // USB bench power (no battery) never raises LOW_BATT
  Rig b;
  b.vbat = 0.0f;
  b.tick(1000);
  TEST_ASSERT_FALSE(b.s.faults() & F_LOW_BATT);

  Rig i;
  i.arm_and_balance();
  i.imu_ok = false;
  i.tick_alive(SRC_PHONE, safety::IMU_FAIL_TICKS);
  TEST_ASSERT_TRUE(i.s.faults() & F_IMU);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, i.s.state());
  TEST_ASSERT_FALSE(i.s.motors_enabled());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, i.u8(SRC_PHONE, T_ARM, 1).status);
}

static void test_wheels_test_and_calibration_modes(void) {
  Rig r;
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_CLAIM, 0).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_MODE, MODE_WHEELS_TEST).status);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());  // not armed yet
  r.u8(SRC_STUDIO, T_ARM, 1);
  TEST_ASSERT_EQUAL_INT(ST_WHEELS_TEST, r.s.state());
  r.pitch = 90.0f;  // on a stand / lying down: no tilt cutoff in wheels test
  for (int i = 0; i < 100; ++i) {
    if (i % 10 == 0) r.drive(SRC_STUDIO, 200, 0, 300);
    r.tick();
  }
  TEST_ASSERT_EQUAL_INT(ST_WHEELS_TEST, r.s.state());
  TEST_ASSERT_TRUE(r.s.motors_enabled());
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 200.0, r.s.cmd_v());
  // calibration
  TEST_ASSERT_EQUAL_INT(ACK_OK, r.u8(SRC_STUDIO, T_MODE, MODE_CALIBRATE_IMU).status);
  TEST_ASSERT_EQUAL_INT(ST_CALIBRATING, r.s.state());
  TEST_ASSERT_FALSE(r.s.motors_enabled());
  TEST_ASSERT_TRUE(r.s.calibration_requested());
  r.s.calibration_done(true);
  TEST_ASSERT_EQUAL_INT(ST_IDLE, r.s.state());
  TEST_ASSERT_EQUAL_INT(MODE_BALANCE, r.s.mode());
  // bad mode
  TEST_ASSERT_EQUAL_INT(ACK_BAD_PAYLOAD, r.u8(SRC_STUDIO, T_MODE, 9).status);
  // calibration refused while balancing
  r.arm_and_balance(SRC_STUDIO);
  TEST_ASSERT_EQUAL_INT(ST_BALANCING, r.s.state());
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_MODE, MODE_CALIBRATE_IMU).status);
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, r.u8(SRC_STUDIO, T_MODE, MODE_WHEELS_TEST).status);
}

// ------------------------------------------------------------ filter / motors
static void test_complementary_filter(void) {
  imu_math::ComplementaryFilter f;
  // Static lean forward 10 deg: ax = -sin, az = cos.
  const float th = 10.0f / imu_math::RAD2DEG;
  imu_math::Body b{-sinf(th), 0.0f, cosf(th), 0.0f, 0.0f, 0.0f};
  TEST_ASSERT_FLOAT_WITHIN(1e-3, 10.0, imu_math::accel_pitch_deg(b.ax, b.az));
  f.reset(imu_math::Body{0, 0, 1, 0, 0, 0});
  for (int i = 0; i < 2000; ++i) f.update(b, 0.98f, DT);
  TEST_ASSERT_FLOAT_WITHIN(0.05, 10.0, f.pitch_deg());
  // gyro integration dominates short term
  f.reset(imu_math::Body{0, 0, 1, 0, 0, 0});
  imu_math::Body g{0, 0, 1, 0, 100.0f, 0};  // +100 deg/s about +y (lean forward)
  f.update(g, 0.98f, DT);
  TEST_ASSERT_TRUE(f.pitch_deg() > 0.45f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 100.0, f.pitch_rate_dps());
  // modified filter: |a| = 2 g -> accelerometer ignored
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, imu_math::accel_trust(0, 0, 2.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0, imu_math::accel_trust(0, 0, 1.0f));
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.5, imu_math::accel_trust(0, 0, 1.25f));
  f.reset(imu_math::Body{0, 0, 1, 0, 0, 0});
  imu_math::Body kick{-1.5f, 0, 1.0f, 0, 0, 0};  // big forward-axis kick, |a|=1.8 g
  for (int i = 0; i < 100; ++i) f.update(kick, 0.98f, DT);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, f.pitch_deg());
  // axis remap
  float s[3] = {1, 2, 3}, o[3];
  imu_math::remap(2, s, o);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 2, o[0]);
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -1, o[1]);
}

static void test_motor_math(void) {
  // 90 mm wheel, 3200 steps/rev: 282.74 mm per rev
  TEST_ASSERT_FLOAT_WITHIN(0.01, 3200.0, motor_math::mm_s_to_steps_s(282.743f, 90.0f, 3200.0f));
  TEST_ASSERT_FLOAT_WITHIN(0.01, 282.743, motor_math::steps_to_mm(3200.0f, 90.0f, 3200.0f));
  // DC duty: zero is zero; the command range lands on [deadband, 1], signed; a full command is full duty
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.0, motor_math::dc_duty(0, 0, 0.8f, 0.06f, 1500));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.06f + 0.94f * 0.4f, motor_math::dc_duty(0.5f, 0, 0.8f, 0.06f, 1500));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, -(0.06f + 0.94f * 0.4f), motor_math::dc_duty(-0.5f, 0, 0.8f, 0.06f, 1500));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.06f + 0.94f * 0.5f, motor_math::dc_duty(0, 750, 0.8f, 0.06f, 1500));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0, motor_math::dc_duty(10, 0, 0.8f, 0.06f, 1500));
  TEST_ASSERT_FLOAT_WITHIN(1e-5, 0.6f + 0.4f * 0.5f, motor_math::dc_duty(0, 750, 0, 0.6f, 1500));   // TT on an L298N
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 1.0, motor_math::dc_duty(0, 1500, 0, 0.6f, 1500));
  TEST_ASSERT_TRUE(motor_math::dc_duty(0, 1400, 0, 0.6f, 1500) < 1.0f);                        // no early saturation
  // a sign change is a ramp, not a step: half the fade-in gives half the offset
  TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.3f + 0.4f * 0.03f, motor_math::dc_duty(0, 0.03f * 1500, 0, 0.6f, 1500));
}

// ------------------------------------------------------------ params
static void test_param_table_matches_protocol_py(void) {
  std::string path = repo::find("studio/perceptx_studio/protocol.py");
  std::string text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "protocol.py not found");
  size_t start = text.find("PARAMS: Dict");
  TEST_ASSERT_TRUE(start != std::string::npos);
  size_t end = text.find("\n}", start);
  int found = 0;
  size_t pos = text.find('\n', start);
  while (pos != std::string::npos && pos < end) {
    size_t eol = text.find('\n', pos + 1);
    std::string line = text.substr(pos + 1, eol - pos - 1);
    pos = eol;
    int id;
    char name[40];
    double def, mn, mx;
    if (sscanf(line.c_str(), " %d: (\"%39[^\"]\", %lf, %lf, %lf)", &id, name, &def, &mn, &mx) == 5) {
      const params::Def* d = params::find((uint8_t)id);
      TEST_ASSERT_TRUE_MESSAGE(d != nullptr, line.c_str());
      TEST_ASSERT_EQUAL_STRING_MESSAGE(name, d->name, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)def, d->def, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)mn, d->min, line.c_str());
      TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, (float)mx, d->max, line.c_str());
      ++found;
    }
  }
  TEST_ASSERT_EQUAL_INT(params::COUNT, found);
}

static void test_param_store_clamps(void) {
  params::Store s;
  float applied = 0;
  TEST_ASSERT_TRUE(s.set(params::KP_PITCH, 99.0f, &applied));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 5.0, applied);
  TEST_ASSERT_TRUE(s.set(params::PITCH_TRIM_DEG, -50.0f, &applied));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, -10.0, applied);
  TEST_ASSERT_TRUE(s.set(params::COMP_ALPHA, NAN, &applied));  // rejected, unchanged
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 0.9938, applied);
  TEST_ASSERT_FALSE(s.set(0, 1.0f));
  TEST_ASSERT_FALSE(s.set(params::COUNT + 1, 1.0f));
  TEST_ASSERT_TRUE(s.set(params::FRONT_REST_DEG, 10.0f, &applied));  // front rest: phone clear of the floor
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 30.0, applied);
  TEST_ASSERT_TRUE(s.flag(params::FRONT_STAND_ENABLE));
  TEST_ASSERT_TRUE(s.set(params::STAND_REST_DEG, 75.0f, &applied));
  TEST_ASSERT_FLOAT_WITHIN(1e-6, 60.0, applied);
  TEST_ASSERT_TRUE(s.flag(params::INVERT_RIGHT));
  TEST_ASSERT_FALSE(s.flag(params::INVERT_LEFT));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_positive_pitch_gives_positive_wheel_accel);
  RUN_TEST(test_speed_loop_sign_and_tilt_clamp);
  RUN_TEST(test_speed_loop_runs_at_50hz);
  RUN_TEST(test_speed_integral_anti_windup);
  RUN_TEST(test_wheel_speed_clamps);
  RUN_TEST(test_yaw_ccw_makes_right_wheel_faster);
  RUN_TEST(test_yaw_integral_closes_the_turn_rate_error);
  RUN_TEST(test_controller_is_deterministic);
  RUN_TEST(test_boot_to_idle_and_arm_wait);
  RUN_TEST(test_arm_self_starts_from_rest);
  RUN_TEST(test_stall_disarms);
  RUN_TEST(test_drive_ttl_expiry_ramps_to_zero);
  RUN_TEST(test_direct_forward_stop_back_stop);
  RUN_TEST(test_direct_drives_the_shell_as_built);
  RUN_TEST(test_direct_takeoff_and_stop_follow_the_command);
  RUN_TEST(test_direct_accel_lean_is_only_there_while_the_command_changes);
  RUN_TEST(test_pulse_duty);
  RUN_TEST(test_shell_stands_still_with_pulses);
  RUN_TEST(test_drive_clamps_and_ttl_cap);
  RUN_TEST(test_drive3_maps_vx_and_w_ignores_vy);
  RUN_TEST(test_estop_latches_until_arm);
  RUN_TEST(test_fall_cutoff_and_auto_recover);
  RUN_TEST(test_disarm_while_fallen_goes_idle);
  RUN_TEST(test_imu_mounting_from_gravity);
  RUN_TEST(test_direct_balances_a_pendulum_and_needs_the_integral);
  RUN_TEST(test_direct_rests_at_upright_and_does_not_wind_past_full_duty);
  RUN_TEST(test_direct_holds_position_with_a_wrong_upright_point);
  RUN_TEST(test_direct_drive_command_sets_the_speed);
  RUN_TEST(test_direct_drive_command_leans_the_target);
  RUN_TEST(test_owner_refusal_and_phone_priority);
  RUN_TEST(test_cmd_timeout_fault);
  RUN_TEST(test_low_battery_and_imu_fault);
  RUN_TEST(test_wheels_test_and_calibration_modes);
  RUN_TEST(test_complementary_filter);
  RUN_TEST(test_motor_math);
  RUN_TEST(test_param_table_matches_protocol_py);
  RUN_TEST(test_param_store_clamps);
  return UNITY_END();
}
