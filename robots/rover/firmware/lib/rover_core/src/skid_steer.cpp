#include "skid_steer.h"

#include <math.h>

namespace rover {

static inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }

float no_load_mm_s(const SkidConfig& c, float vbat_mv) {
  const float v = vbat_mv >= 3000.0f ? vbat_mv : VBAT_NOMINAL_MV;
  const float w0 = c.no_load_rpm * 2.0f * PI_F / 60.0f;  // rad/s at the rated voltage
  return w0 * (v / 1000.0f / MOTOR_RATED_V) * c.wheel_radius_mm;
}

float side_duty(float vs, float v0) {
  if (fabsf(vs) <= FF_DEADZONE_MM_S || v0 <= 0) return 0.0f;
  const float d = FF_GAIN * vs / v0 + (vs > 0 ? FF_STATIC_DUTY : -FF_STATIC_DUTY);
  return clampf(d, -1.0f, 1.0f);
}

SkidOut SkidSteer::step(const SkidConfig& c, float v, float w_mrad_s, float yaw_rate_dps, float vbat_mv,
                        float dt) {
  SkidOut o;
  const float w = w_mrad_s * 1e-3f;
  const float e = w - yaw_rate_dps * DEG2RAD;
  yaw_i_ = clampf(yaw_i_ + e * dt, -YAW_I_MAX, YAW_I_MAX);
  o.w_eff = w * c.turn_slip_gain + YAW_KP * e + YAW_KI * yaw_i_;
  const float dv = o.w_eff * c.track_mm * 0.5f;  // mm/s
  const float lim = c.max_speed_mm_s * SIDE_SPEED_LIMIT;
  o.v_l = clampf(v - dv, -lim, lim);
  o.v_r = clampf(v + dv, -lim, lim);
  const float v0 = no_load_mm_s(c, vbat_mv);
  o.duty_l = side_duty(o.v_l, v0);
  o.duty_r = side_duty(o.v_r, v0);
  return o;
}

}  // namespace rover
