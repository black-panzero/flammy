// Rover control task, 200 Hz: IMU -> tilt filter -> supervisor -> skid steer ->
// 8 TB6612 channels. Mirrors robots/rover/sim/rover_sim.py RoverSim._control.
#include <Arduino.h>
#include <esp_task_wdt.h>
#include <esp_timer.h>
#include <math.h>

#include "board_pins.h"
#include "comp_filter.h"
#include "drive_tb6612.h"
#include "fwp1.h"
#include "imu_mpu6050.h"
#include "links.h"
#include "rover_config.h"
#include "rover_params.h"
#include "rover_skills.h"
#include "shared.h"
#include "skid_steer.h"
#include "comms.h"

namespace {

Mpu6050 g_imu;
imu_math::TiltFilter g_filter;
GyroCalibrator g_calib;
rover::SkidSteer g_skid;
rover_skills::Runner g_skills;
bool g_calib_running = false;
float g_new_bias[3] = {0, 0, 0};

inline float P(uint8_t id) { return g_params.get(id); }

}  // namespace

uint8_t control_begin() {
  uint8_t faults = 0;
  g_imu.set_orientation(ROVER_IMU_ORIENT);
  float bias[3];
  const bool have_bias = imu_bias_load(ROVER_NVS_PREFIX, bias);
  if (have_bias) g_imu.set_bias(bias);
  if (!g_imu.begin(PIN_SDA, PIN_SCL, ROVER_IMU_ADDR)) {
    faults |= fwp1::F_IMU;
    log_post(fwp1::LOG_ERROR, "MPU-6050 not found at 0x%02X (WHO_AM_I=0x%02X)", ROVER_IMU_ADDR,
             g_imu.who_am_i());
  } else {
    log_post(fwp1::LOG_INFO, "MPU-6050 ok (WHO_AM_I=0x%02X)%s", g_imu.who_am_i(),
             have_bias ? "" : ", no stored gyro bias: run CALIBRATE_IMU");
  }
  if (!drive::begin()) {
    faults |= fwp1::F_MOTOR;
    g_motor_ok = false;
    log_post(fwp1::LOG_ERROR, "TB6612 / LEDC init failed");
  }
  return faults;
}

bool control_save_bias() { return imu_bias_save(ROVER_NVS_PREFIX, g_new_bias); }

void control_task(void*) {
  const bool wdt = esp_task_wdt_add(nullptr) == ESP_OK;
  TickType_t last_wake = xTaskGetTickCount();
  const TickType_t period = pdMS_TO_TICKS(1000 / CONTROL_HZ);
  int64_t prev_us = esp_timer_get_time();
  uint32_t tick = 0;
  float x = 0, y = 0, heading = 0;
  imu_math::Body body = {0, 0, 1, 0, 0, 0};

  for (;;) {
    vTaskDelayUntil(&last_wake, period);
    const int64_t t_us = esp_timer_get_time();
    const uint32_t loop_us = (uint32_t)(t_us - prev_us);
    prev_us = t_us;
    float dt = loop_us * 1e-6f;
    if (dt < 0.002f) dt = 0.002f;
    if (dt > 0.02f) dt = 0.02f;
    const uint32_t now_ms = (uint32_t)(t_us / 1000);

    // 1. IMU + tilt filter
    const bool imu_ok = g_imu.read(&body);
    if (imu_ok) g_filter.update(body, COMP_ALPHA, dt);
    const float pitch = g_filter.pitch_deg(), roll = g_filter.roll_deg();
    const float yaw_rate = imu_ok ? body.gz : 0.0f;
    const float vbat = comms::vbat_mv();

    // 2. Supervisor
    safety_core::TickIn tin;
    tin.now_ms = now_ms;
    tin.dt = dt;
    tin.pitch_deg = pitch;
    tin.roll_deg = roll;
    tin.yaw_rate_dps = yaw_rate;
    tin.imu_ok = imu_ok;
    tin.vbat_mv = vbat;
    tin.motor_ok = g_motor_ok;
    uint8_t state, faults, owner;
    float cmd_v, cmd_w;
    bool enabled, reset_req, calibrating;
    uint8_t sk_id = 0, sk_act = 0;
    int16_t sk_arg = 0;
    bool sk_req;
    {
      SupLock l;
      g_sup.set_config(rover::config_from(P(rover_params::MAX_SPEED_MM_S), P(rover_params::MAX_TURN_MRAD_S),
                                          P(rover_params::MAX_ACCEL_MM_S2), P(rover_params::CMD_TIMEOUT_MS),
                                          P(rover_params::FALL_ANGLE_DEG)));
      g_sup.tick(tin);
      state = g_sup.state();
      faults = g_sup.faults();
      owner = g_sup.owner();
      cmd_v = g_sup.cmd_v();
      cmd_w = g_sup.cmd_w();
      enabled = g_sup.motors_enabled();
      reset_req = g_sup.take_reset_request();
      calibrating = g_sup.calibration_requested();
      sk_req = g_sup.take_skill_request(&sk_id, &sk_act, &sk_arg);
    }

    // 2b. Setup skills (robot disarmed; any state change aborts them)
    if (sk_req) {
      if (sk_act) g_skills.start(sk_id, sk_arg, now_ms);
      else if (g_skills.active() && g_skills.id() == sk_id) g_skills.stop("stopped");
    }
    if (g_skills.active() && state != fwp1::ST_IDLE) g_skills.stop("aborted: the robot left IDLE");
    float sk_duty[rover_skills::CHANNELS];
    {
      const setup_skills::ImuSample s = {pitch, roll, body.gx, body.gy, body.gz,
                                         sqrtf(body.ax * body.ax + body.ay * body.ay + body.az * body.az), imu_ok};
      const bool drives = g_skills.tick(now_ms, s, sk_duty) && g_motor_ok;
      if (!g_skills.active()) {
        SupLock l;
        g_sup.skill_finished();
      }
      setup_skills::Line ln;
      if (g_skills.pop_line(&ln)) log_post(ln.level, "%s", ln.text);
      if (drives) enabled = false;  // skid steer stays off; the channels are driven below
      sk_req = drives;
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

    // 4. Skid steer -> 8 channels. Idle: short brake (holds on slopes).
    float dl = 0, dr = 0;
    if (enabled && g_motor_ok) {
      if (reset_req) g_skid.reset();
      rover::SkidConfig sc;
      sc.turn_slip_gain = P(rover_params::TURN_SLIP_GAIN);
      sc.max_speed_mm_s = P(rover_params::MAX_SPEED_MM_S);
      const rover::SkidOut o = g_skid.step(sc, cmd_v, cmd_w, yaw_rate, vbat, dt);
      dl = o.duty_l;
      dr = o.duty_r;
      drive::standby(true);
      drive::set_sides(dl, dr);
    } else if (sk_req) {
      g_skid.reset();
      drive::standby(true);
      drive::set_channels(sk_duty);
    } else {
      g_skid.reset();
      drive::brake_all();
      if (state == fwp1::ST_BOOT || (faults & fwp1::F_MOTOR)) drive::standby(false);
      else drive::standby(true);  // STBY high + IN1 = IN2 = 1: short brake
    }

    // 5. Side speeds from the command model + odometry (heading from the gyro)
    float vl = 0, vr = 0;
    if (enabled) rover::side_speeds(cmd_v, cmd_w, rover::TRACK_MM, &vl, &vr);
    const float ds = 0.5f * (vl + vr) * dt;
    heading += yaw_rate * dt;
    if (heading > 180.0f) heading -= 360.0f;
    if (heading < -180.0f) heading += 360.0f;
    x += ds * cosf(heading * rover::DEG2RAD);
    y += ds * sinf(heading * rover::DEG2RAD);

    // 6. Publish
    Telemetry t;
    t.t_ms = now_ms;
    t.pitch_deg = pitch;
    t.roll_deg = roll;
    t.pitch_rate_dps = imu_ok ? body.gy : 0.0f;
    t.yaw_rate_dps = yaw_rate;
    t.ax = body.ax; t.ay = body.ay; t.az = body.az;
    t.gx = body.gx; t.gy = body.gy; t.gz = body.gz;
    t.accel_trust = g_filter.accel_trust_last();
    t.v_left = vl;
    t.v_right = vr;
    t.x_mm = x;
    t.y_mm = y;
    t.heading_deg = heading;
    t.vbat_mv = vbat;
    t.state = state;
    t.faults = faults;
    t.owner = owner;
    t.cmd_v = cmd_v;
    t.cmd_w = cmd_w;
    t.duty_l = dl;
    t.duty_r = dr;
    t.loop_us = loop_us;
    t.tick = ++tick;
    t.skill_id = g_skills.id();
    t.skill_ms = g_skills.elapsed_ms(now_ms);
    telemetry_publish(t);

    if (wdt) esp_task_wdt_reset();
  }
}
