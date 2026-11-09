// Cascaded balance controller, EXACTLY the control law of protocol/PROTOCOL.md:
//
//  1. pitch from the modified complementary filter (lib/imu_math).
//  2. Speed loop, PI, decimated to 50 Hz (every 4th 200 Hz tick):
//       target_pitch = clamp(kp_speed*(cmd_v - v_meas) + ki_speed*I, ±max_tilt) + pitch_trim
//  3. Pitch loop, PD (+ optional ki_pitch, default 0):
//       a_cmd = kp_pitch*(pitch - target_pitch) + kd_pitch*pitch_rate      [m/s²]
//  4. v_wheel += a_cmd * dt                                                  [mm/s]
//  5. dv = (k_yaw*cmd_w + kp_yaw*(cmd_w - yaw_rate)) * track/2
//       left = v_wheel - dv, right = v_wheel + dv
//  6. Clamp to ±max_speed.
//
// Units: pitch deg, rates deg/s, speeds mm/s, cmd_w mrad/s, a_cmd m/s².
// Sign conventions: + pitch = leaning forward -> + a_cmd -> wheels forward;
// + yaw = CCW from above -> right wheel faster.
// Pure C++, deterministic, no heap.
#pragma once

#include <stdint.h>

namespace control {

constexpr int SPEED_LOOP_DECIMATION = 4;  // 200 Hz / 4 = 50 Hz
constexpr float DEG2RAD = 0.017453292519943295f;

struct Gains {
  float kp_pitch = 1.4066f;
  float ki_pitch = 0.0f;
  float kd_pitch = 0.0558f;
  float kp_speed = 0.0183f;
  float ki_speed = 0.0014f;
  float k_yaw = 1.0f;
  float kp_yaw = 0.19f;
  float pitch_trim_deg = 0.0f;
  float max_tilt_deg = 8.0f;
  float max_speed_mm_s = 900.0f;
  float track_mm = 176.0f;
};

struct Input {
  float pitch_deg = 0;
  float pitch_rate_dps = 0;
  float yaw_rate_dps = 0;  // + CCW from above
  float v_meas_mm_s = 0;   // mean wheel ground speed
  float cmd_v_mm_s = 0;    // ramped setpoint
  float cmd_w_mrad_s = 0;  // ramped setpoint
};

struct Output {
  float target_pitch_deg = 0;
  float a_cmd = 0;          // m/s²
  float v_wheel_mm_s = 0;   // common wheel speed
  float v_left_mm_s = 0;
  float v_right_mm_s = 0;
  float dv_mm_s = 0;
};

class BalanceController {
 public:
  void reset();
  // Start from a known wheel speed (e.g. 0 when arming).
  void reset(float v_wheel_mm_s);
  Output step(const Gains& g, const Input& in, float dt);

  float speed_integral() const { return speed_i_; }
  float pitch_integral() const { return pitch_i_; }
  float target_pitch() const { return target_pitch_; }
  float v_wheel() const { return v_wheel_; }

 private:
  float v_wheel_ = 0;
  float speed_i_ = 0;      // ∫(cmd_v - v_meas) dt   [mm]
  float pitch_i_ = 0;      // ∫(pitch - target) dt   [deg·s]
  float target_pitch_ = 0; // held between speed-loop updates
  float speed_dt_acc_ = 0;
  int tick_ = 0;
};

// Yaw differential (step 5), exposed for WHEELS_TEST and tests. Returns dv in mm/s.
float yaw_differential(const Gains& g, float cmd_w_mrad_s, float yaw_rate_dps);

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

}  // namespace control
