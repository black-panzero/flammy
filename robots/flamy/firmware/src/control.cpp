// Control task. Runs on core 1 (core 0 on single-core C3/S2) at high priority,
// paced by vTaskDelayUntil (FreeRTOS tick = 1 kHz in Arduino-ESP32, so 5 ticks
// = 5 ms). No heap allocation and no blocking I/O other than the 14-byte I2C
// burst (~0.4 ms at 400 kHz, 5 ms timeout) on this path; logging goes through
// the supervisor's event counter, which the comms task turns into LOG frames.
#include "control.h"

#include <Arduino.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <math.h>

#include "comp_filter.h"
#include "flamy_config.h"
#include "controller.h"
#include "fwp1.h"
#include "imu_mpu6050.h"
#include "motor_math.h"
#include "motors.h"
#include "shared.h"
#include "skills.h"
#include "skills_generated.h"
#include "stand_servo.h"

// The generated packages are Flamy 2's (trained on the stepper plant, robots/flamy/skills). A robot that shares
// these sources but not that plant (Flamy 1, robots/flamy_dc) builds with -DFLAMY_SKILLS_NONE: built-in
// controllers only, and balance uses the parameter-table gains.
#if defined(FLAMY_SKILLS_NONE)
#define GENERATED_POLICIES_PTR nullptr
#define GENERATED_POLICIES_N 0
#else
#define GENERATED_POLICIES_PTR (skills::N_GENERATED_POLICIES ? skills::GENERATED_POLICIES : nullptr)
#define GENERATED_POLICIES_N skills::N_GENERATED_POLICIES
#endif

namespace {

Mpu6050 g_imu;
imu_math::ComplementaryFilter g_filter;
GyroCalibrator g_calib;
control::BalanceController g_ctrl;
Motors* g_motors = nullptr;
bool g_calib_running = false;
float g_new_bias[3] = {0, 0, 0};
skills::Runtime g_skills;
skills::StandManager g_stand_mgr;
StandServo g_stand;
StandServo g_front(FRONT_STAND_PULSE_MIN_US, FRONT_STAND_PULSE_PER_DEG_US, FRONT_STAND_MAX_TRAVEL_DEG);
// Neck (phone head): two MG90S, 500-2500 us over 180 deg, centre (head straight) at 1500 us. The servo class
// counts from 0, so the neck angle is offset by 90 deg; NECK_*_SIGN flips a servo mounted the other way round.
#ifndef NECK_PAN_SIGN
#define NECK_PAN_SIGN 1.0f
#endif
#ifndef NECK_TILT_SIGN
#define NECK_TILT_SIGN 1.0f
#endif
StandServo g_neck_pan(500.0f, 11.111f, 180.0f);
StandServo g_neck_tilt(500.0f, 11.111f, 180.0f);

// Front kickstand used: servo on PIN_FRONT_STAND and param front_stand_enable.
bool front_active() { return g_front.present() && g_params.flag(params::FRONT_STAND_ENABLE); }

skills::StandGeometry rear_geometry() {
  skills::StandGeometry g;
  g.pivot_x = STAND_PIVOT_X_M;
  g.pivot_z = STAND_PIVOT_Z_M;
  g.leg = STAND_LEG_M;
  g.phi0 = STAND_PHI0_RAD;
  g.foot_r = STAND_FOOT_R_M;
  g.wheel_r = STAND_WHEEL_R_M;
#if defined(STAND_TAIL)  // parking leg / tail (flamy_config.h, every Flamy with an MG90S stand): stowed or down on its stop
  g.kind = skills::TAIL;
  g.q_down = STAND_TAIL_DOWN_RAD;
  g.max_deg = STAND_MAX_TRAVEL_DEG;
#endif
  return g;
}

skills::StandGeometry front_geometry() {
  skills::StandGeometry g;
  g.wheel_r = STAND_WHEEL_R_M;
  g.pivot_x = FRONT_STAND_PIVOT_X_M;
  g.pivot_z = FRONT_STAND_PIVOT_Z_M;
  g.leg = FRONT_STAND_LEG_M;
  g.phi0 = FRONT_STAND_PHI0_RAD;
  g.foot_r = FRONT_STAND_FOOT_R_M;
  g.side = 1.0f;
  return g;
}

bool skill_known(uint8_t id) { return g_skills.known(id); }

inline float P(uint8_t id) { return g_params.get(id); }

control::Gains gains_from_params() {
  control::Gains g;
  g.kp_pitch = P(params::KP_PITCH);
  g.ki_pitch = P(params::KI_PITCH);
  g.kd_pitch = P(params::KD_PITCH);
  g.kp_speed = P(params::KP_SPEED);
  g.ki_speed = P(params::KI_SPEED);
  g.k_accel_lean = P(params::K_ACCEL_LEAN);
  g.k_yaw = P(params::K_YAW);
  g.kp_yaw = P(params::KP_YAW);
  g.pitch_trim_deg = P(params::PITCH_TRIM_DEG);
  g.max_tilt_deg = P(params::MAX_TILT_DEG);
  g.max_speed_mm_s = P(params::MAX_SPEED_MM_S);
  g.track_mm = P(params::TRACK_MM);
#if defined(FLAMY_MOTOR_DC)
  g.direct = g_params.flag(params::BAL_MODE) && !(g_motors && g_motors->has_encoders());
  g.bal_kp = P(params::BAL_KP);
  g.bal_ki = P(params::BAL_KI);
  g.bal_kd = P(params::BAL_KD);
  g.v_full_mm_s = DC_V_FULL_MM_S;
#endif
  return g;
}

safety::Config safety_from_params() {
  safety::Config c;
  c.fall_angle_deg = P(params::FALL_ANGLE_DEG);
  c.cmd_timeout_ms = P(params::CMD_TIMEOUT_MS);
  c.max_speed_mm_s = P(params::MAX_SPEED_MM_S);
  c.max_turn_mrad_s = P(params::MAX_TURN_MRAD_S);
  c.max_accel_mm_s2 = P(params::MAX_ACCEL_MM_S2);
  c.vbat_low_mv = P(params::VBAT_LOW_MV);
  c.pitch_trim_deg = P(params::PITCH_TRIM_DEG);
  c.stand_auto = g_params.flag(params::STAND_AUTO) && g_stand.present();
  c.getup_enable = g_params.flag(params::GETUP_ENABLE) && g_stand.present();
  c.getup_max_tries = (int)(P(params::GETUP_MAX_TRIES) + 0.5f);
  c.front_stand = front_active();
  c.park_pitch_deg = g_stand.present() ? g_skills.geometry().park_pitch_deg() : 0.0f;
  return c;
}

MotorConfig motor_from_params() {
  MotorConfig m;
  m.wheel_diameter_mm = P(params::WHEEL_DIAMETER_MM);
  m.steps_per_rev = P(params::STEPS_PER_REV);
  m.invert_left = g_params.flag(params::INVERT_LEFT);
  m.invert_right = g_params.flag(params::INVERT_RIGHT);
  m.kp_motor_dc = P(params::KP_MOTOR_DC);
  m.deadband_dc = P(params::DEADBAND_DC);
  return m;
}

}  // namespace

uint8_t control_begin() {
  uint8_t faults = 0;
  g_imu.set_orientation(FLAMY_IMU_ORIENT);
  {
    float R[9], ascale = 1.0f;
    if (imu_frame_load(R, &ascale)) {  // mounting learned with "Set upright here"
      g_imu.set_frame(R);
      g_imu.set_accel_scale(ascale);
      log_post(fwp1::LOG_INFO, "IMU mounting: learned (up = sensor %.2f %.2f %.2f)", R[6], R[7], R[8]);
    }
  }
  float bias[3];
  if (imu_bias_load(bias)) g_imu.set_bias(bias);
  if (!g_imu.begin(PIN_SDA, PIN_SCL, FLAMY_IMU_ADDR)) {
    faults |= fwp1::F_IMU;
    log_post(fwp1::LOG_ERROR, "MPU-6050 not found at 0x%02X (WHO_AM_I=0x%02X)", FLAMY_IMU_ADDR,
             g_imu.who_am_i());
  } else {
    log_post(fwp1::LOG_INFO, "MPU-6050 ok (WHO_AM_I=0x%02X)%s", g_imu.who_am_i(),
             imu_bias_load(bias) ? "" : ", no stored gyro bias: run CALIBRATE_IMU");
  }
  g_motors = motors_create();
  if (!g_motors->begin()) {
    faults |= fwp1::F_MOTOR;
    g_motor_ok = false;
    g_motors_init_ok = false;
    log_post(fwp1::LOG_ERROR, "motor backend init failed");
  }
  g_motors->enable(false);
  const skills::StandGeometry fg = front_geometry();
  g_skills.begin(rear_geometry(), GENERATED_POLICIES_PTR, GENERATED_POLICIES_N, &fg);
  g_stand_mgr.set_geometry(&g_skills.geometry());
  g_stand_mgr.set_front_geometry(&g_skills.front_geometry());
  if (g_stand.begin(PIN_STAND)) log_post(fwp1::LOG_INFO, "kickstand servo on GPIO %d", PIN_STAND);
  else log_post(fwp1::LOG_WARN, "no kickstand servo (PIN_STAND %d): falls go to FALLEN", PIN_STAND);
  if (g_front.begin(PIN_FRONT_STAND)) log_post(fwp1::LOG_INFO, "front kickstand servo on GPIO %d", PIN_FRONT_STAND);
  else log_post(fwp1::LOG_INFO, "no front kickstand (PIN_FRONT_STAND %d): forward falls rest on the bumper",
                PIN_FRONT_STAND);
  if (g_neck_pan.begin(PIN_NECK_PAN) | g_neck_tilt.begin(PIN_NECK_TILT)) {
    g_neck_pan.set_now(90.0f);
    g_neck_tilt.set_now(90.0f);
    log_post(fwp1::LOG_INFO, "neck servos on GPIO %d (pan) / %d (tilt)", PIN_NECK_PAN, PIN_NECK_TILT);
  }
  static StandServo* const servos[] = {&g_stand, &g_front, &g_neck_pan, &g_neck_tilt};
  servo_writer_start(servos, 4);  // servo PWM writes off the control loop (stand_servo.h)
  return faults;
}

void control_attach_supervisor() { g_sup.set_skill_known(skill_known); }

bool control_has_encoders() { return g_motors && g_motors->has_encoders(); }

bool control_save_bias() { return imu_bias_save(g_new_bias); }
bool control_save_frame() {
  float R[9];
  g_imu.get_frame(R);
  return imu_frame_save(R, g_imu.accel_scale());
}

// Loop profiler: the longest time each section took in the last 5 s, logged only when a tick ran long.
namespace {
enum Sec : uint8_t { S_WAIT, S_IMU, S_SUP, S_CTRL, S_SERVO, S_PUB, S_N };
const char* const SEC_NAME[S_N] = {"wait", "imu", "sup", "ctrl", "servo", "pub"};
uint32_t g_sec_max[S_N];
int64_t g_sec_t = 0;
inline void sec_mark(Sec s) {
  const int64_t t = esp_timer_get_time();
  const uint32_t d = (uint32_t)(t - g_sec_t);
  if (d > g_sec_max[s]) g_sec_max[s] = d;
  g_sec_t = t;
}
}  // namespace

void control_task(void*) {
  const bool wdt = esp_task_wdt_add(nullptr) == ESP_OK;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  int64_t prev_us = esp_timer_get_time();
  uint32_t loop_max = 0;
  uint32_t tick = 0;
  float x = 0, y = 0, heading_deg = 0;
  float prev_dl = 0, prev_dr = 0;
  bool odo_init = false;
  bool imu_ok = g_imu.ok();
  imu_math::Body body = {0, 0, 1, 0, 0, 0};
  uint32_t run_epoch = 0;
  uint8_t run_req = 0;
  float direct_v = 0, prev_l = 0, prev_r = 0;
  float last_duty = -1.0f;
#if defined(FLAMY_MOTOR_DC)
  motor_math::PulseDuty pulse_l, pulse_r;  // dc_pulse_band, per wheel
#endif  // |mean wheel duty| of the previous tick for the supervisor's stall check (DC only)

  uint32_t prof_ms = 0, prof_long = 0;
  for (;;) {
    g_sec_t = esp_timer_get_time();
    vTaskDelayUntil(&last_wake, period);
    sec_mark(S_WAIT);
    const int64_t t_us = esp_timer_get_time();
    const uint32_t loop_us = (uint32_t)(t_us - prev_us);
    prev_us = t_us;
    if (loop_us > loop_max) loop_max = loop_us;
    float dt = loop_us * 1e-6f;
    if (dt < 0.002f) dt = 0.002f;
    if (dt > 0.02f) dt = 0.02f;
    const uint32_t now_ms = (uint32_t)(t_us / 1000);

    // 1. IMU + filter (a read that blocks for ms = I2C trouble, e.g. motor noise on SDA/SCL)
    const int64_t imu_t0 = esp_timer_get_time();
    imu_ok = g_imu.read(&body);
    const uint32_t imu_us = (uint32_t)(esp_timer_get_time() - imu_t0);
    static uint32_t imu_warn_ms = 0, imu_slow = 0;
    if (imu_us > 3000) {
      ++imu_slow;
      if ((int32_t)(now_ms - imu_warn_ms) > 1000) {
        imu_warn_ms = now_ms;
        log_post(fwp1::LOG_WARN, "IMU read took %u ms%s (%u slow reads): check the MPU wires, keep them away "
                 "from the motor wires", (unsigned)(imu_us / 1000), imu_ok ? "" : " and failed", (unsigned)imu_slow);
      }
    }
    if (imu_ok) g_filter.update(body, P(params::COMP_ALPHA), dt);
    sec_mark(S_IMU);
    const float pitch = g_filter.pitch_deg();
    const float pitch_rate = imu_ok ? body.gy : 0.0f;
    const float yaw_rate = imu_ok ? body.gz : 0.0f;

    // 2. Supervisor
    safety::TickIn tin;
    tin.now_ms = now_ms;
    tin.dt = dt;
    tin.pitch_deg = pitch;
    tin.imu_ok = imu_ok;
    tin.vbat_mv = g_vbat_mv;
    tin.motor_ok = g_motor_ok;
    tin.duty = last_duty;
    uint8_t state, faults, owner, skill_req, stand_override, front_override;
    float cmd_v, cmd_w, stand_rest_override, front_rest_override;
    int16_t skill_arg;
    uint32_t skill_epoch;
    bool reset_req, calibrating;
    {
      SupLock l;
      g_sup.set_config(safety_from_params());
      g_sup.tick(tin);
      state = g_sup.state();
      faults = g_sup.faults();
      owner = g_sup.owner();
      cmd_v = g_sup.cmd_v();
      cmd_w = g_sup.cmd_w();
      reset_req = g_sup.take_reset_request();
      calibrating = g_sup.calibration_requested();
      skill_req = g_sup.skill_request();
      skill_arg = g_sup.skill_arg();
      skill_epoch = g_sup.skill_epoch();
      stand_override = g_sup.stand_override(fwp1::STAND_REAR);
      stand_rest_override = g_sup.stand_rest_override_deg(fwp1::STAND_REAR);
      front_override = g_sup.stand_override(fwp1::STAND_FRONT);
      front_rest_override = g_sup.stand_rest_override_deg(fwp1::STAND_FRONT);
    }

    sec_mark(S_SUP);
    // 2b. IMU mounting from gravity (param imu_cal, motors off): average 0.5 s of raw accelerometer, robot still.
    {
      static uint8_t cal_cmd = 0;
      static int cal_n = 0;
      static float cal_sum[3], cal_lo[3], cal_hi[3];
      const int want = (int)(P(params::IMU_CAL) + 0.5f);
      if (want) {
        g_params.set(params::IMU_CAL, 0.0f);
        const bool off = state == fwp1::ST_IDLE || state == fwp1::ST_FALLEN || state == fwp1::ST_RESTING;
        if (!off) log_post(fwp1::LOG_WARN, "IMU mounting refused: disarm first");
        else if (!imu_ok) log_post(fwp1::LOG_WARN, "IMU mounting refused: the IMU is not answering");
        else if (!cal_cmd) {
          cal_cmd = (uint8_t)want;
          cal_n = 0;
          for (int i = 0; i < 3; ++i) { cal_sum[i] = 0; cal_lo[i] = 9; cal_hi[i] = -9; }
        }
      }
      if (cal_cmd && imu_ok) {
        float a[3];
        g_imu.last_raw_accel(a);
        for (int i = 0; i < 3; ++i) {
          cal_sum[i] += a[i];
          if (a[i] < cal_lo[i]) cal_lo[i] = a[i];
          if (a[i] > cal_hi[i]) cal_hi[i] = a[i];
        }
        if (++cal_n >= 100) {
          const float avg[3] = {cal_sum[0] / cal_n, cal_sum[1] / cal_n, cal_sum[2] / cal_n};
          float spread = 0;
          for (int i = 0; i < 3; ++i) if (cal_hi[i] - cal_lo[i] > spread) spread = cal_hi[i] - cal_lo[i];
          float R[9];
          g_imu.get_frame(R);
          if (spread > 0.12f) {
            log_post(fwp1::LOG_WARN, "IMU mounting failed: hold the robot still");
          } else if (cal_cmd == 1 ? imu_math::frame_set_up(avg, R) : imu_math::frame_set_forward(avg, R)) {
            g_imu.set_frame(R);
            g_filter.invalidate();
            if (cal_cmd == 1) {
              const float n = sqrtf(avg[0] * avg[0] + avg[1] * avg[1] + avg[2] * avg[2]);
              if (n > 0.1f) g_imu.set_accel_scale(1.0f / n);  // a still robot reads 1 g from now on
              g_params.set(params::PITCH_TRIM_DEG, 0.0f);  // this pose IS upright now
              log_post(fwp1::LOG_INFO, "IMU mounting: upright set (up = sensor %.2f %.2f %.2f), pitch reads 0 here",
                       R[6], R[7], R[8]);
            } else {
              log_post(fwp1::LOG_INFO, "IMU mounting: forward set (forward = sensor %.2f %.2f %.2f)", R[0], R[1], R[2]);
            }
            g_frame_save_pending = cal_cmd;
          } else {
            log_post(fwp1::LOG_WARN, cal_cmd == 1 ? "IMU mounting failed: the accelerometer does not read 1 g"
                                                  : "IMU mounting failed: lean it forward at least 8 deg from upright first");
          }
          cal_cmd = 0;
        }
      }
    }
    // 3. Gyro calibration (motors are off in CALIBRATING)
    if (calibrating) {
      if (!g_calib_running) {
        g_calib.start();
        g_calib_running = true;
      }
      float raw[3];
      if (g_imu.read_raw_gyro(raw) && g_calib.add(raw)) {
        const bool ok = !g_calib.failed();
        if (ok) {
          g_calib.result(g_new_bias);
          g_imu.set_bias(g_new_bias);
          g_filter.invalidate();
          g_calib_save_pending = true;
        }
        g_calib_running = false;
        SupLock l;
        g_sup.calibration_done(ok);
      }
    } else {
      g_calib_running = false;
    }

    // 4. Skills (lib/skills, = robots/flamy/sim/flamy_sim.py _control) + drive
    const MotorConfig mc = motor_from_params();
    float vl_meas = 0, vr_meas = 0;
    g_motors->get_speeds(mc, &vl_meas, &vr_meas);
    // A tail robot that boots leaning on its tail: the servo is already down, so the first pulse must not stow it.
    static bool tail_checked = false;
    if (!tail_checked && g_filter.initialised()) {
      tail_checked = true;
      const skills::StandGeometry& tg = g_skills.geometry();
      if (tg.kind == skills::TAIL && fabsf(pitch - tg.park_pitch_deg()) < safety::PARK_WINDOW_DEG)
        g_stand.set_now(tg.q_touch_deg(0.0f));
    }
    skills::Obs obs;
    obs.pitch = pitch;
    obs.pitch_rate = pitch_rate;
    obs.yaw_rate = yaw_rate;
    obs.v_wheel = 0.5f * (vl_meas + vr_meas);
    obs.stand = g_stand.estimate_deg();
    obs.stand_cmd = g_stand.command_deg();
    obs.rest_deg = P(params::STAND_REST_DEG);
    obs.pitch_trim = P(params::PITCH_TRIM_DEG);
    obs.fall_angle = P(params::FALL_ANGLE_DEG);
    obs.stand_speed = P(params::STAND_SPEED_DPS);
    obs.accel_x = body.ax;
    obs.accel_z = body.az;
    obs.arg = skill_arg;
    obs.dt = dt;
    const bool has_front = front_active();
    obs.has_front = has_front;
    obs.front = g_front.estimate_deg();
    obs.front_cmd = g_front.command_deg();
    obs.front_rest_deg = P(params::FRONT_REST_DEG);
    if (skill_req != run_req || skill_epoch != run_epoch) {
      run_req = skill_req;
      run_epoch = skill_epoch;
      if (skill_req == fwp1::SK_NONE || skill_req == fwp1::SK_BALANCE) g_skills.stop();
      else g_skills.start(skill_req, obs);
    }
    bool have_act = false;
    skills::Action act;
    if (g_skills.active_id()) {
      act = g_skills.step(obs);
      have_act = true;
      if (act.status != skills::RUNNING) {
        SupLock l;
        g_sup.skill_finished(skill_req, act.status == skills::DONE);
        state = g_sup.state();
      }
    }
    const uint8_t phase =
        have_act ? act.phase : (state == fwp1::ST_BALANCING ? fwp1::PH_BALANCE : fwp1::PH_NONE);
    const bool skill_state = state == fwp1::ST_GETTING_UP || state == fwp1::ST_LOWERING;
    float out_l = 0, out_r = 0, a_out = 0;
    bool on = false;
    if (state == fwp1::ST_BALANCING || (skill_state && have_act && act.wheels == skills::W_BALANCE)) {
      if (reset_req) g_ctrl.reset(0.0f);
      else if (have_act && act.reset_balance) g_ctrl.reset(0.5f * (vl_meas + vr_meas));  // wheels take over
      control::Gains g = gains_from_params();
      if (have_act && act.speed_limit > g.max_speed_mm_s) g.max_speed_mm_s = act.speed_limit;
      const float* bg = state == fwp1::ST_BALANCING ? g_skills.balance_gains() : nullptr;
      if (bg) {  // promoted balance skill (kind gains); NaN = keep the param
        if (bg[0] == bg[0]) g.kp_pitch = bg[0];
        if (bg[1] == bg[1]) g.ki_pitch = bg[1];
        if (bg[2] == bg[2]) g.kd_pitch = bg[2];
        if (bg[3] == bg[3]) g.kp_speed = bg[3];
        if (bg[4] == bg[4]) g.ki_speed = bg[4];
      }
      if (have_act) g.pitch_trim_deg += act.trim;
      control::Input in;
      in.pitch_deg = pitch;
      in.pitch_rate_dps = pitch_rate;
      in.yaw_rate_dps = yaw_rate;
      in.v_meas_mm_s = 0.5f * (vl_meas + vr_meas);
      in.cmd_v_mm_s = cmd_v;
      in.cmd_w_mrad_s = cmd_w;
      if (have_act && state == fwp1::ST_BALANCING) {  // motion skill drives the setpoint
        in.cmd_v_mm_s = act.cmd_v;
        in.cmd_w_mrad_s = act.cmd_w;
      } else if (have_act) {
        in.cmd_v_mm_s = 0;
        in.cmd_w_mrad_s = act.cmd_w;
      }
      const control::Output o = g_ctrl.step(g, in, dt);
      // Self-trim (direct law): standing calmly with no command for 3 s, what the speed regulation has learned
      // about the balance point moves into pitch_trim_deg (0.5 deg at a time), so the upright point follows the
      // robot instead of having to be set exactly by hand. RAM only; Save keeps it.
      {
        static uint32_t calm_ms = 0;
        const bool calm = g.direct && state == fwp1::ST_BALANCING && !have_act && fabsf(in.cmd_v_mm_s) < 1.0f &&
                          fabsf(in.cmd_w_mrad_s) < 1.0f && fabsf(g_ctrl.duty_estimate()) < 0.10f &&
                          fabsf(pitch - o.target_pitch_deg) < 4.0f;
        if (!calm) calm_ms = now_ms;
        else if ((int32_t)(now_ms - calm_ms) > 3000) {
          calm_ms = now_ms;
          const float c = g_ctrl.take_speed_trim(g, 0.5f);
          if (fabsf(c) > 0.05f) g_params.set(params::PITCH_TRIM_DEG, P(params::PITCH_TRIM_DEG) + c);
        }
      }
      out_l = o.v_left_mm_s;
      out_r = o.v_right_mm_s;
      a_out = o.a_cmd;
#if defined(FLAMY_MOTOR_DC)
      // small commands as pulses above the motors' start duty (motor_math::PulseDuty, param dc_pulse_band)
      if (g.direct && a_out == 0.0f) {
        const float band = P(params::DC_PULSE_BAND);
        out_l = pulse_l.step(out_l / g.v_full_mm_s, band) * g.v_full_mm_s;
        out_r = pulse_r.step(out_r / g.v_full_mm_s, band) * g.v_full_mm_s;
      }
#endif
      on = true;
    } else if (skill_state && have_act &&
               (act.wheels == skills::W_HOLD || act.wheels == skills::W_ACCEL || act.wheels == skills::W_SPEED)) {
      const float vmax = act.speed_limit > 0 ? act.speed_limit : P(params::MAX_SPEED_MM_S);
      if (act.wheels == skills::W_HOLD) direct_v = 0;
      else if (act.wheels == skills::W_ACCEL) direct_v = control::clampf(direct_v + act.accel * 1000.0f * dt, -vmax, vmax);
      else direct_v = control::clampf(act.speed, -vmax, vmax);
      const float dv = act.cmd_w * 0.001f * P(params::TRACK_MM) * 0.5f;
      out_l = direct_v - dv;
      out_r = direct_v + dv;
      a_out = act.wheels == skills::W_ACCEL ? act.accel : 0.0f;
      g_ctrl.reset(0.0f);
      on = true;
    } else if (state == fwp1::ST_WHEELS_TEST) {
      // Open loop on a stand: wheel speeds straight from the (ramped) DRIVE.
      const float dv = cmd_w * 0.001f * P(params::TRACK_MM) * 0.5f;
      out_l = cmd_v - dv;
      out_r = cmd_v + dv;
      g_ctrl.reset(0.0f);
      on = true;
    } else {
      g_ctrl.reset(0.0f);
    }
    if (!(have_act && (act.wheels == skills::W_ACCEL || act.wheels == skills::W_SPEED ||
                       act.wheels == skills::W_HOLD)))
      direct_v = 0;
    g_motors->enable(on);
    if (on) g_motors->set_wheels(mc, out_l, out_r, a_out, dt);
    float thrust_l = 0, thrust_r = 0, duty_l = 0, duty_r = 0;
    if (on) {
      thrust_l = (out_l - prev_l) / dt / 1000.0f;
      thrust_r = (out_r - prev_r) / dt / 1000.0f;
#if defined(FLAMY_MOTOR_DC)
      duty_l = motor_math::dc_duty(a_out, out_l, mc.kp_motor_dc, mc.deadband_dc, DC_V_FULL_MM_S);
      duty_r = motor_math::dc_duty(a_out, out_r, mc.kp_motor_dc, mc.deadband_dc, DC_V_FULL_MM_S);
#else
      const float vmax = P(params::MAX_SPEED_MM_S);
      duty_l = control::clampf(out_l / vmax, -1, 1);
      duty_r = control::clampf(out_r / vmax, -1, 1);
#endif
      prev_l = out_l;
      prev_r = out_r;
    } else {
      prev_l = prev_r = 0;
    }
#if defined(FLAMY_MOTOR_DC)
    last_duty = fabsf(0.5f * (duty_l + duty_r));  // signed mean: a spin on the spot is not a stall
#endif

    sec_mark(S_CTRL);
    // 4b. Kickstand servo
    {
      float tgt, rate;
      if (have_act && act.has_stand) {
        tgt = act.stand;
        rate = act.stand_rate > 0 ? act.stand_rate : P(params::STAND_SPEED_DPS);
      } else {
        tgt = g_stand_mgr.target(state, stand_override, stand_rest_override, obs, g_stand.command_deg());
        rate = state == fwp1::ST_ESTOP ? skills::STAND_FAST_DPS : P(params::STAND_SPEED_DPS);
      }
      g_stand.update(tgt, rate, P(params::STAND_TRIM_DEG), dt);
      // front kickstand (stowed and released when disabled)
      if (has_front && have_act && act.has_front) {
        tgt = act.front;
        rate = act.front_rate > 0 ? act.front_rate : P(params::STAND_SPEED_DPS);
      } else {
        tgt = g_stand_mgr.front_target(state, front_override, front_rest_override, obs, g_front.command_deg());
        rate = state == fwp1::ST_ESTOP ? skills::STAND_FAST_DPS : P(params::STAND_SPEED_DPS);
      }
      if (has_front) g_front.update(tgt, rate, P(params::FRONT_STAND_TRIM_DEG), dt);
      else g_front.release();
    }

    // 4c. Neck: params 35-37 are the command. While the robot is down or on its way down / up the head goes
    // straight, so the guard bars are where the fall tests had them and the phone is not the first thing to land.
    if (g_neck_pan.present() || g_neck_tilt.present()) {
      const bool tuck = state == fwp1::ST_FALLEN || state == fwp1::ST_ESTOP || state == fwp1::ST_GETTING_UP ||
                        state == fwp1::ST_LOWERING;
      const float rate = tuck ? 600.0f : P(params::NECK_SPEED_DPS);
      g_neck_pan.update(90.0f + NECK_PAN_SIGN * (tuck ? 0.0f : P(params::NECK_PAN_DEG)), rate, 0.0f, dt);
      g_neck_tilt.update(90.0f + NECK_TILT_SIGN * (tuck ? 0.0f : P(params::NECK_TILT_DEG)), rate, 0.0f, dt);
    }

    sec_mark(S_SERVO);
    // 5. Odometry: wheel travel for distance, gyro for heading.
    float dl, dr;
    g_motors->get_distances(mc, &dl, &dr);
    if (!odo_init) {
      prev_dl = dl;
      prev_dr = dr;
      odo_init = true;
    }
    const float ds = 0.5f * ((dl - prev_dl) + (dr - prev_dr));
    prev_dl = dl;
    prev_dr = dr;
    heading_deg += yaw_rate * dt;
    if (heading_deg > 180.0f) heading_deg -= 360.0f;
    if (heading_deg < -180.0f) heading_deg += 360.0f;
    const float h = heading_deg * control::DEG2RAD;
    x += ds * cosf(h);
    y += ds * sinf(h);

    // 6. Publish
    Telemetry t;
    t.t_ms = now_ms;
    t.pitch_deg = pitch;
    t.pitch_rate_dps = pitch_rate;
    t.yaw_rate_dps = yaw_rate;
    t.v_left = vl_meas;
    t.v_right = vr_meas;
    t.x_mm = x;
    t.y_mm = y;
    t.heading_deg = heading_deg;
    t.vbat_mv = g_vbat_mv;
    t.state = state;
    t.faults = faults;
    t.owner = owner;
    t.cmd_v = cmd_v;
    t.cmd_w = cmd_w;
    t.loop_us = loop_us;
    t.loop_max_us = loop_max;
    t.tick = ++tick;
    t.ax = body.ax;
    t.ay = body.ay;
    t.az = body.az;
    t.gx = body.gx;
    t.gy = body.gy;
    t.gz = body.gz;
    t.roll_deg = atan2f(body.ay, body.az) * imu_math::RAD2DEG;
    t.accel_trust = g_filter.accel_trust_last();
    t.thrust_l = thrust_l;
    t.thrust_r = thrust_r;
    t.duty_l = duty_l;
    t.duty_r = duty_r;
    t.stand_deg = g_stand.estimate_deg();
    t.stand_cmd_deg = g_stand.command_deg();
    t.has_front = g_front.present();
    t.front_stand_deg = g_front.estimate_deg();
    t.front_stand_cmd_deg = g_front.command_deg();
    t.phase = phase;
    t.skill_id = g_skills.active_id();
    t.skill_t_ms = (uint32_t)(g_skills.t() * 1000.0f);
    telemetry_publish(t);
    sec_mark(S_PUB);
    if (loop_us > 2 * CONTROL_PERIOD_US) ++prof_long;
    if ((int32_t)(now_ms - prof_ms) >= 5000) {
      if (prof_long) {
        log_post(fwp1::LOG_WARN, "loop slow: %u long ticks/5s, max us %s %u %s %u %s %u %s %u %s %u %s %u",
                 (unsigned)prof_long, SEC_NAME[0], (unsigned)g_sec_max[0], SEC_NAME[1], (unsigned)g_sec_max[1],
                 SEC_NAME[2], (unsigned)g_sec_max[2], SEC_NAME[3], (unsigned)g_sec_max[3], SEC_NAME[4],
                 (unsigned)g_sec_max[4], SEC_NAME[5], (unsigned)g_sec_max[5]);
      }
      prof_ms = now_ms;
      prof_long = 0;
      for (auto& m : g_sec_max) m = 0;
    }

    if (wdt) esp_task_wdt_reset();
  }
}
