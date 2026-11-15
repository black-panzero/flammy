// State shared between the control task (core 1) and the comms task (core 0).
#pragma once

#include <Arduino.h>

#include "param_table.h"
#include "safety.h"

// Snapshot published by the control task every tick, read by comms for STATE.
struct Telemetry {
  uint32_t t_ms;
  float pitch_deg, pitch_rate_dps, yaw_rate_dps;
  float v_left, v_right;  // mm/s ground speed (+ forward)
  float x_mm, y_mm, heading_deg;
  float vbat_mv;
  uint8_t state, faults, owner;
  float cmd_v, cmd_w;
  uint32_t loop_us;
  uint32_t loop_max_us;
  uint32_t tick;  // increments every control tick (stall detection)
  // IMU frame (body axes, bias removed)
  float ax, ay, az;  // g
  float gx, gy, gz;  // deg/s
  float roll_deg, accel_trust;
  // ACTUATORS frame
  float thrust_l, thrust_r;  // m/s² wheel accel command
  float duty_l, duty_r;      // -1..1 (stepper: speed cmd / max speed)
  float stand_deg, stand_cmd_deg;
  bool has_front;                       // front kickstand fitted (ACTUATORS 24 bytes, JOINTS 2)
  float front_stand_deg, front_stand_cmd_deg;
  uint8_t phase, skill_id;
  uint32_t skill_t_ms;
};

extern params::Store g_params;

// The supervisor is touched by both tasks; always use SupLock.
extern safety::Supervisor g_sup;
extern portMUX_TYPE g_sup_mux;
struct SupLock {
  SupLock() { portENTER_CRITICAL(&g_sup_mux); }
  ~SupLock() { portEXIT_CRITICAL(&g_sup_mux); }
};

void telemetry_publish(const Telemetry& t);
Telemetry telemetry_read();

extern char g_device_name[17];  // "Flamy-XXXX"
extern volatile float g_vbat_mv;  // written by comms (battery), read by control
extern volatile bool g_motor_ok;
extern volatile bool g_motors_init_ok;  // false = the motor backend failed to start (permanent)
extern volatile uint8_t g_frame_save_pending;  // control -> comms: write the IMU mounting to NVS (1 up, 2 forward)
extern volatile bool g_calib_save_pending;  // control -> comms: write gyro bias to NVS

// Non-blocking logging from any task (drops when the queue is full).
void log_post(uint8_t level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));
