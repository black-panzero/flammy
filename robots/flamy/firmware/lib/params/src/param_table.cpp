#include "param_table.h"

#include <math.h>

namespace params {

// Keep in lock-step with protocol.py PARAMS.
const Def TABLE[COUNT] = {
    {1, "kp_pitch", 1.4066f, 0.0f, 5.0f},
    {2, "ki_pitch", 0.0f, 0.0f, 5.0f},
    {3, "kd_pitch", 0.0558f, 0.0f, 1.0f},
    {4, "kp_speed", 0.0183f, 0.0f, 1.0f},
    {5, "ki_speed", 0.0014f, 0.0f, 1.0f},
    {6, "k_yaw", 1.0f, 0.0f, 5.0f},
    {7, "kp_yaw", 0.19f, 0.0f, 1.0f},
    {8, "pitch_trim_deg", 0.0f, -10.0f, 10.0f},
    {9, "max_tilt_deg", 8.0f, 1.0f, 20.0f},
    {10, "fall_angle_deg", 40.0f, 15.0f, 70.0f},
    {11, "max_speed_mm_s", 900.0f, 50.0f, 2000.0f},
    {12, "max_accel_mm_s2", 1500.0f, 100.0f, 10000.0f},
    {13, "cmd_timeout_ms", 500.0f, 100.0f, 5000.0f},
    {14, "comp_alpha", 0.9938f, 0.5f, 0.999f},
    {15, "wheel_diameter_mm", 90.0f, 30.0f, 300.0f},
    {16, "track_mm", 176.0f, 50.0f, 500.0f},
    {17, "steps_per_rev", 3200.0f, 200.0f, 51200.0f},
    {18, "vbat_scale", 4.03f, 1.0f, 20.0f},
    {19, "vbat_low_mv", 10500.0f, 3000.0f, 30000.0f},
    {20, "telem_hz", 50.0f, 5.0f, 100.0f},
    {21, "invert_left", 0.0f, 0.0f, 1.0f},
    {22, "invert_right", 1.0f, 0.0f, 1.0f},
    {23, "max_turn_mrad_s", 3000.0f, 100.0f, 10000.0f},
    {24, "kp_motor_dc", 0.8f, 0.0f, 10.0f},
    {25, "deadband_dc", 0.06f, 0.0f, 0.5f},
    {26, "stand_rest_deg", 45.0f, 1.0f, 60.0f},
    {27, "stand_auto", 1.0f, 0.0f, 1.0f},
    {28, "getup_enable", 1.0f, 0.0f, 1.0f},
    {29, "stand_speed_dps", 120.0f, 10.0f, 600.0f},
    {30, "getup_max_tries", 3.0f, 1.0f, 10.0f},
    {31, "stand_trim_deg", 0.0f, -20.0f, 20.0f},
};

const Def* find(uint8_t id) {
  if (id < 1 || id > COUNT) return nullptr;
  return &TABLE[id - 1];
}

float clamp(const Def& d, float v) {
  if (v < d.min) return d.min;
  if (v > d.max) return d.max;
  return v;
}

void Store::reset_defaults() {
  v_[0] = 0.0f;
  for (uint8_t i = 0; i < COUNT; ++i) v_[TABLE[i].id] = TABLE[i].def;
}

bool Store::set(uint8_t id, float v, float* applied) {
  const Def* d = find(id);
  if (!d) return false;
  if (isfinite(v)) v_[id] = clamp(*d, v);
  if (applied) *applied = v_[id];
  return true;
}

float Store::get(uint8_t id) const {
  if (id < 1 || id > COUNT) return 0.0f;
  return v_[id];
}

}  // namespace params
