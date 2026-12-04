// Cascaded balance controller, EXACTLY the control law of protocol/PROTOCOL.md:
//
//  1. pitch from the modified complementary filter (lib/imu_math).
//  2. Speed loop, PI, decimated to 50 Hz (every 4th 200 Hz tick):
//       target_pitch = clamp(kp_speed*(cmd_v - v_meas) + ki_speed*I, ±max_tilt) + pitch_trim
//  3. Pitch loop, PD (+ optional ki_pitch, default 0):
//       a_cmd = kp_pitch*(pitch - target_pitch) + kd_pitch*pitch_rate      [m/s²]
//  4. v_wheel += a_cmd * dt                                                  [mm/s]
//  5. dv = (k_yaw*cmd_w + kp_yaw*(e + I_yaw/YAW_TI_S)) * track/2,  e = cmd_w - yaw_rate (gyro), I_yaw = ∫e dt
//       (PI on the turn rate: the integral makes wheels that are not speed-servoed, DC motors without
//       encoders, and scrubbing tyres reach the commanded rate; its term is limited to ±YAW_I_MAX_RAD_S)
//       left = v_wheel - dv, right = v_wheel + dv
//  6. Clamp to ±max_speed. Balance comes first: |dv| <= max_speed - |v_wheel|, so the turn never clips one
//     wheel; at speed the reachable turn rate is (max_speed - |v|) / (track/2). The integral holds meanwhile.
//
// DIRECT law (Gains.direct, param bal_mode = 1): for DC gear motors WITHOUT encoders (TT motors), where the
// law above has no speed measurement and runs away (robots/flamy_shell/docs/DIRECT_BALANCE_PLAN.md):
//       v_err  = v_est - cmd_v,  v_est = low-passed duty * v_full (no encoders)
//       target = pitch_trim - clamp(kp_speed*v_est - DIRECT_CMD_LEAN*cmd_v + ki_speed*∫v_err, ±DIRECT_MAX_LEAN_DEG)
//       duty   = bal_kp*(pitch - target) + bal_ki*∫(pitch - target) + bal_kd*pitch_rate + DIRECT_CMD_FF*cmd_ff/v_full
//                (clamped to ±1); cmd_ff = cmd_v low-passed over DIRECT_CMD_FF_TAU_S: the lean leads, the wheels follow
//   The integral is what balances (a geared DC motor is a speed source; see controller.cpp): bal_ki must exceed
//   g / v_full per rad·s, about 0.13 duty/(deg·s) here. Held off its upright point (bench, hand) the integral
//   winds the wheels up: that is inherent. The outputs are still "wheel speeds":
//   v = duty * v_full with a_cmd = 0, which the DC backend turns back into exactly that duty (+ deadband).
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
constexpr float YAW_TI_S = 0.1f;          // integral time of the turn-rate loop (integral gain = kp_yaw / YAW_TI_S)
constexpr float YAW_I_MAX_RAD_S = 3.0f;   // the integral term may add at most this much turn rate
constexpr float DIRECT_MAX_LEAN_DEG = 12.0f;     // authority of the speed regulation over the target
constexpr float DIRECT_CMD_LEAN_MAX_DEG = 6.0f;  // largest lean a drive command asks for
constexpr float DIRECT_CMD_LEAN_DEG_PER_MM_S = 0.015f;  // target lean per mm/s of drive command
constexpr float DIRECT_CMD_FF = 1.0f;            // share of the commanded speed added to the duty...
constexpr float DIRECT_CMD_FF_TAU_S = 0.8f;      // ...through this low-pass: hoverboard order, lean first, wheels after
constexpr float DIRECT_RATE_TAU_S = 0.025f;      // low-pass of the gyro rate in the D term (about 6 Hz)
constexpr float DIRECT_V_EST_TAU_S = 0.3f;       // low-pass of the duty -> speed estimate
constexpr float DIRECT_DRIVE_MIN_MM_S = 20.0f;    // a drive command above this switches to the driving behaviour
constexpr float DIRECT_YAW_I_LEAK_S = 1.0f;      // the turn integral drains at this rate with no turn command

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
  // direct law (see the header comment)
  bool direct = false;
  float bal_kp = 0.08f;     // duty per deg
  float bal_ki = 0.5f;      // duty per deg·s: the balancing term, must be > ~0.13
  float bal_kd = 0.0025f;   // duty per deg/s
  float v_full_mm_s = 1291.0f;  // wheel speed at 100 % duty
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
  float yaw_integral() const { return yaw_i_; }
  float duty_estimate() const { return duty_lp_; }      // direct law: low-passed duty
  float take_speed_trim(const Gains& g, float max_deg);  // direct law: see controller.cpp

 private:
  float v_wheel_ = 0;
  float speed_i_ = 0;      // ∫(cmd_v - v_meas) dt   [mm]
  float pitch_i_ = 0;      // ∫(pitch - target) dt   [deg·s]
  float target_pitch_ = 0; // held between speed-loop updates
  float speed_dt_acc_ = 0;
  float yaw_i_ = 0;        // ∫(cmd_w - yaw_rate) dt [rad]
  int tick_ = 0;
  float duty_lp_ = 0;      // direct law: low-passed duty (speed estimate / v_full)
  float rate_lp_ = 0;      // direct law: low-passed pitch rate for the D term
  float cmd_ff_ = 0;       // direct law: low-passed drive command for the wheel feedforward [mm/s]
  Output step_direct(const Gains& g, const Input& in, float dt);
};

// Yaw differential (step 5), exposed for WHEELS_TEST and tests. Returns dv in mm/s.
// yaw_i_rad = ∫(cmd_w - yaw_rate) dt, kept by BalanceController (0 = feedforward + proportional only).
float yaw_differential(const Gains& g, float cmd_w_mrad_s, float yaw_rate_dps, float yaw_i_rad = 0.0f);

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

}  // namespace control
