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

#define GENERATED_POLICIES_PTR (skills::N_GENERATED_POLICIES ? skills::GENERATED_POLICIES : nullptr)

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

bool skill_known(uint8_t id) { return g_skills.known(id); }

inline float P(uint8_t id) { return g_params.get(id); }

control::Gains gains_from_params() {
  control::Gains g;
  g.kp_pitch = P(params::KP_PITCH);
  g.ki_pitch = P(params::KI_PITCH);
  g.kd_pitch = P(params::KD_PITCH);
  g.kp_speed = P(params::KP_SPEED);
  g.ki_speed = P(params::KI_SPEED);
  g.k_yaw = P(params::K_YAW);
  g.kp_yaw = P(params::KP_YAW);
  g.pitch_trim_deg = P(params::PITCH_TRIM_DEG);
  g.max_tilt_deg = P(params::MAX_TILT_DEG);
  g.max_speed_mm_s = P(params::MAX_SPEED_MM_S);
  g.track_mm = P(params::TRACK_MM);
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
    log_post(fwp1::LOG_ERROR, "motor backend init failed");
  }
  g_motors->enable(false);
  g_skills.begin(skills::StandGeometry(), GENERATED_POLICIES_PTR, skills::N_GENERATED_POLICIES);
  g_stand_mgr.set_geometry(&g_skills.geometry());
  if (g_stand.begin(PIN_STAND)) log_post(fwp1::LOG_INFO, "kickstand servo on GPIO %d", PIN_STAND);
  else log_post(fwp1::LOG_WARN, "no kickstand servo (PIN_STAND %d): falls go to FALLEN", PIN_STAND);
  return faults;
}

void control_attach_supervisor() { g_sup.set_skill_known(skill_known); }

bool control_has_encoders() { return g_motors && g_motors->has_encoders(); }

bool control_save_bias() { return imu_bias_save(g_new_bias); }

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

  for (;;) {
    vTaskDelayUntil(&last_wake, period);
    const int64_t t_us = esp_timer_get_time();
    const uint32_t loop_us = (uint32_t)(t_us - prev_us);
    prev_us = t_us;
    if (loop_us > loop_max) loop_max = loop_us;
    float dt = loop_us * 1e-6f;
    if (dt < 0.002f) dt = 0.002f;
    if (dt > 0.02f) dt = 0.02f;
    const uint32_t now_ms = (uint32_t)(t_us / 1000);

    // 1. IMU + filter
    imu_ok = g_imu.read(&body);
    if (imu_ok) g_filter.update(body, P(params::COMP_ALPHA), dt);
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
    uint8_t state, faults, owner, skill_req, stand_override;
    float cmd_v, cmd_w, stand_rest_override;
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
      stand_override = g_sup.stand_override();
      stand_rest_override = g_sup.stand_rest_override_deg();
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
      out_l = o.v_left_mm_s;
      out_r = o.v_right_mm_s;
      a_out = o.a_cmd;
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
    }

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
    t.phase = phase;
    t.skill_id = g_skills.active_id();
    t.skill_t_ms = (uint32_t)(g_skills.t() * 1000.0f);
    telemetry_publish(t);

    if (wdt) esp_task_wdt_reset();
  }
}
