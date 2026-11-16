// Wheel kinematics and DC duty law shared by the motor backends. Pure C++.
#pragma once

#include <math.h>

namespace motor_math {

constexpr float PI_F = 3.14159265358979f;

// Ground speed (mm/s) -> steps (or encoder counts) per second.
inline float mm_s_to_steps_s(float v_mm_s, float wheel_diameter_mm, float steps_per_rev) {
  const float circ = PI_F * wheel_diameter_mm;
  return circ > 0.0f ? v_mm_s / circ * steps_per_rev : 0.0f;
}

inline float steps_to_mm(float steps, float wheel_diameter_mm, float steps_per_rev) {
  return steps_per_rev > 0.0f ? steps / steps_per_rev * PI_F * wheel_diameter_mm : 0.0f;
}

// DC duty (PROTOCOL.md step 4): duty = kp_motor_dc*a_cmd + feedforward + deadband.
//   feedforward = v_target / v_full  (v_full: wheel speed at 100 % duty, no load)
//   deadband    = sign(duty) * deadband_dc, added only when |duty| > eps so a
//                 zero command really is zero.
// Result clamped to [-1, 1].
inline float dc_duty(float a_cmd_m_s2, float v_target_mm_s, float kp_motor_dc,
                     float deadband_dc, float v_full_mm_s) {
  float d = kp_motor_dc * a_cmd_m_s2;
  if (v_full_mm_s > 0.0f) d += v_target_mm_s / v_full_mm_s;
  // The deadband offset fades in over the first DEADBAND_RAMP of command. Added in full at any nonzero command,
  // every sign change jumped the duty by 2 x deadband (0.3 on the L298N build): a kick through the gearbox
  // backlash at each reversal while balancing.
  // 0.04 was still close to a step: with both wheels gripping, the 2 x 0.28 jump at each sign change kept a
  // 5-6 Hz chatter going (recordings 20261116-1416.. -1418: duty swinging +-0.9, 11 reversals a second).
  const float DEADBAND_RAMP = 0.15f;
  const float m = d < 0.0f ? -d : d;
  const float k = m >= DEADBAND_RAMP ? 1.0f : m / DEADBAND_RAMP;
  d += (d < 0.0f ? -deadband_dc : deadband_dc) * k;
  if (d > 1.0f) d = 1.0f;
  if (d < -1.0f) d = -1.0f;
  return d;
}

}  // namespace motor_math
