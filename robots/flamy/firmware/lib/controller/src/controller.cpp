#include "controller.h"

#include <math.h>

namespace control {

void BalanceController::reset() { reset(0.0f); }

void BalanceController::reset(float v_wheel_mm_s) {
  v_wheel_ = v_wheel_mm_s;
  speed_i_ = 0;
  pitch_i_ = 0;
  target_pitch_ = 0;
  speed_dt_acc_ = 0;
  tick_ = 0;  // first step() runs the speed loop immediately
}

float yaw_differential(const Gains& g, float cmd_w_mrad_s, float yaw_rate_dps) {
  const float w_cmd = cmd_w_mrad_s * 0.001f;     // rad/s
  const float w_meas = yaw_rate_dps * DEG2RAD;  // rad/s
  const float w = g.k_yaw * w_cmd + g.kp_yaw * (w_cmd - w_meas);
  return w * g.track_mm * 0.5f;  // mm/s
}

Output BalanceController::step(const Gains& g, const Input& in, float dt) {
  Output o;
  if (!(dt > 0.0f)) dt = 0.005f;
  const float max_tilt = fabsf(g.max_tilt_deg);
  const float vmax = fabsf(g.max_speed_mm_s);

  // 2. Speed loop (PI) at 50 Hz.
  speed_dt_acc_ += dt;
  if (tick_ == 0) {
    const float sdt = speed_dt_acc_;
    speed_dt_acc_ = 0;
    const float err = in.cmd_v_mm_s - in.v_meas_mm_s;
    speed_i_ += err * sdt;
    // Anti-windup: the integral term alone may not exceed the tilt clamp.
    if (g.ki_speed > 0.0f) {
      const float i_lim = max_tilt / g.ki_speed;
      speed_i_ = clampf(speed_i_, -i_lim, i_lim);
    } else {
      speed_i_ = 0;
    }
    const float tp = g.kp_speed * err + g.ki_speed * speed_i_;
    target_pitch_ = clampf(tp, -max_tilt, max_tilt) + g.pitch_trim_deg;
  }
  tick_ = (tick_ + 1) % SPEED_LOOP_DECIMATION;
  o.target_pitch_deg = target_pitch_;

  // 3. Pitch loop.
  const float e = in.pitch_deg - target_pitch_;
  if (g.ki_pitch > 0.0f) {
    pitch_i_ += e * dt;
    const float i_lim = 10.0f / g.ki_pitch;  // integral term limited to 10 m/s²
    pitch_i_ = clampf(pitch_i_, -i_lim, i_lim);
  } else {
    pitch_i_ = 0;
  }
  o.a_cmd = g.kp_pitch * e + g.ki_pitch * pitch_i_ + g.kd_pitch * in.pitch_rate_dps;

  // 4. Integrate into the common wheel speed (m/s² -> mm/s), 6. clamp.
  v_wheel_ += o.a_cmd * 1000.0f * dt;
  v_wheel_ = clampf(v_wheel_, -vmax, vmax);
  o.v_wheel_mm_s = v_wheel_;

  // 5. Yaw split.
  o.dv_mm_s = yaw_differential(g, in.cmd_w_mrad_s, in.yaw_rate_dps);
  o.v_left_mm_s = clampf(v_wheel_ - o.dv_mm_s, -vmax, vmax);
  o.v_right_mm_s = clampf(v_wheel_ + o.dv_mm_s, -vmax, vmax);
  return o;
}

}  // namespace control
