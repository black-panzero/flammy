// State shared between the rover control task (core 1) and the comms task (core 0).
#pragma once

#include <Arduino.h>

#include "params_core.h"
#include "rover_supervisor.h"

struct Telemetry {
  uint32_t t_ms;
  float pitch_deg, roll_deg, pitch_rate_dps, yaw_rate_dps;
  float ax, ay, az, gx, gy, gz, accel_trust;  // body frame, g / deg/s
  float v_left, v_right;                       // side speeds from the command model (mm/s)
  float x_mm, y_mm, heading_deg;
  float vbat_mv;
  uint8_t state, faults, owner;
  float cmd_v, cmd_w;
  float duty_l, duty_r;
  uint32_t loop_us;
  uint32_t tick;  // increments every control tick (stall detection)
  uint8_t skill_id;   // running setup skill (0 none)
  uint32_t skill_ms;  // time in it
};

extern params_core::Store g_params;
extern rover::Supervisor g_sup;
extern portMUX_TYPE g_sup_mux;
struct SupLock {
  SupLock() { portENTER_CRITICAL(&g_sup_mux); }
  ~SupLock() { portEXIT_CRITICAL(&g_sup_mux); }
};

void telemetry_publish(const Telemetry& t);
Telemetry telemetry_read();

extern volatile bool g_motor_ok;
extern volatile bool g_calib_save_pending;  // control -> comms: write gyro bias to NVS

uint8_t control_begin();     // IMU + drivers; returns boot fault bits
void control_task(void* arg);
bool control_save_bias();
