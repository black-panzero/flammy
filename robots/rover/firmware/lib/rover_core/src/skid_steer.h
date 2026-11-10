// Skid-steer mixer for the 16-wheel rover, ported 1:1 from
// robots/rover/sim/rover_sim.py RoverSim._control (step 4):
//
//   e      = w - yaw_rate                       (rad/s, gyro)
//   yaw_i  = clamp(yaw_i + e dt, +-YAW_I_MAX)
//   w_eff  = w * turn_slip_gain + YAW_KP e + YAW_KI yaw_i
//   dv     = w_eff * track / 2                  (mm/s)
//   v_l,r  = clamp(v -+ dv, +-1.6 max_speed)
//   v0     = no-load wheel speed at the battery voltage (N20 100 rpm @ 6 V, r 28 mm)
//   duty   = FF_GAIN v_side / v0 + sign * FF_STATIC_DUTY   (0 when |v_side| <= 5 mm/s)
//
// No encoders: speed is feed-forward only. All 4 channels of a side share one
// duty. Pure C++, deterministic.
#pragma once

#include <stdint.h>

namespace rover {

// RoverSim constants (keep identical).
constexpr float YAW_KP = 1.5f;
constexpr float YAW_KI = 3.0f;
constexpr float YAW_I_MAX = 1.0f;
constexpr float FF_GAIN = 0.99f;
constexpr float FF_STATIC_DUTY = 0.020f;
constexpr float FF_DEADZONE_MM_S = 5.0f;
constexpr float SIDE_SPEED_LIMIT = 1.6f;   // x max_speed_mm_s, headroom for the yaw loop
constexpr float MOTOR_RATED_V = 6.0f;
constexpr float MOTOR_NO_LOAD_RPM = 100.0f; // robot.yaml physical.motor_model no_load_rad_s 10.47
constexpr float WHEEL_RADIUS_MM = 28.0f;    // wheel_diameter 56
constexpr float TRACK_MM = 284.0f;          // dual-set centre to centre (RoverSim track from the model)
constexpr float VBAT_NOMINAL_MV = 7400.0f;  // used when no battery is sensed (USB bench)
constexpr float PI_F = 3.14159265358979f;
constexpr float DEG2RAD = PI_F / 180.0f;

struct SkidConfig {
  float track_mm = TRACK_MM;
  float turn_slip_gain = 1.6f;
  float max_speed_mm_s = 350.0f;
  float wheel_radius_mm = WHEEL_RADIUS_MM;
  float no_load_rpm = MOTOR_NO_LOAD_RPM;
};

struct SkidOut {
  float duty_l = 0, duty_r = 0;  // -1..1, + = forward (before per-channel inversion)
  float v_l = 0, v_r = 0;        // side speed targets after yaw loop (mm/s)
  float w_eff = 0;               // rad/s
};

// No-load wheel ground speed (mm/s) at vbat_mv (N20 speed scales with voltage).
float no_load_mm_s(const SkidConfig& c, float vbat_mv);
// Open-loop duty for a side speed (feed-forward + static friction).
float side_duty(float v_side_mm_s, float v0_mm_s);

class SkidSteer {
 public:
  void reset() { yaw_i_ = 0; }
  // v mm/s, w mrad/s (ramped setpoint), yaw_rate deg/s (gyro, + CCW), dt s.
  SkidOut step(const SkidConfig& c, float v_mm_s, float w_mrad_s, float yaw_rate_dps, float vbat_mv,
               float dt);
  float yaw_integral() const { return yaw_i_; }

 private:
  float yaw_i_ = 0;
};

// Side ground speeds from the command model (STATE v_left / v_right): the
// kinematic left/right speeds of the ramped setpoint, no slip compensation.
inline void side_speeds(float v_mm_s, float w_mrad_s, float track_mm, float* vl, float* vr) {
  const float dv = w_mrad_s * 1e-3f * track_mm * 0.5f;
  *vl = v_mm_s - dv;
  *vr = v_mm_s + dv;
}

}  // namespace rover
