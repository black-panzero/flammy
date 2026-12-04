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

// DC duty (PROTOCOL.md step 4): command = kp_motor_dc*a_cmd + v_target / v_full, then the dead zone is taken out.
//   v_full      = wheel speed at 100 % duty
//   deadband_dc = the duty at which the motors start to turn (measured: Studio > Live > Motor start test).
//   duty        = sign * (deadband_dc + (1 - deadband_dc) * |command|)
// so the whole command range lands on the part of the duty range where the motors do something, and a full command
// is full duty. (Until 0.9.3 the deadband was added on top: with the 0.6 these TT motors need on an L298N every
// command above 0.4 was already full duty.) A zero command is zero duty.
// The offset fades in over the first DEADBAND_RAMP of command, so a sign change is a steep ramp, not a step. Keep
// deadband_dc a little UNDER the measured start duty: the steep part then lies where the motors do not move yet.
// History: added in full at any nonzero command, every reversal jumped the duty by 2 x deadband and kicked the
// gearbox backlash (recordings 20261116-1416.. -1418).
constexpr float DEADBAND_RAMP = 0.06f;
inline float dc_duty(float a_cmd_m_s2, float v_target_mm_s, float kp_motor_dc,
                     float deadband_dc, float v_full_mm_s) {
  float c = kp_motor_dc * a_cmd_m_s2;
  if (v_full_mm_s > 0.0f) c += v_target_mm_s / v_full_mm_s;
  float m = c < 0.0f ? -c : c;
  if (m > 1.0f) m = 1.0f;
  if (deadband_dc < 0.0f) deadband_dc = 0.0f;
  if (deadband_dc > 0.95f) deadband_dc = 0.95f;
  const float k = m >= DEADBAND_RAMP ? 1.0f : m / DEADBAND_RAMP;
  const float d = deadband_dc * k + (1.0f - deadband_dc) * m;
  return c < 0.0f ? -d : d;
}

}  // namespace motor_math
