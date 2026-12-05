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
    {10, "fall_angle_deg", 40.0f, 15.0f, 180.0f},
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
    {25, "deadband_dc", 0.06f, 0.0f, 0.9f},
    {26, "stand_rest_deg", 45.0f, 1.0f, 60.0f},
    {27, "stand_auto", 1.0f, 0.0f, 1.0f},
    {28, "getup_enable", 1.0f, 0.0f, 1.0f},
    {29, "stand_speed_dps", 120.0f, 10.0f, 600.0f},
    {30, "getup_max_tries", 3.0f, 1.0f, 10.0f},
    {31, "stand_trim_deg", 0.0f, -20.0f, 20.0f},
    {32, "front_stand_enable", 1.0f, 0.0f, 1.0f},
    {33, "front_rest_deg", 50.0f, 30.0f, 60.0f},
    {34, "front_stand_trim_deg", 0.0f, -20.0f, 20.0f},
    {35, "neck_pan_deg", 0.0f, -90.0f, 90.0f},
    {36, "neck_tilt_deg", 0.0f, -30.0f, 60.0f},
    {37, "neck_speed_dps", 180.0f, 10.0f, 600.0f},
    {38, "bal_mode", 0.0f, 0.0f, 1.0f},  // 1 = direct law (PID on tilt -> duty); default_of() makes it 1 on the TT DC robots
    {39, "bal_kp", 0.08f, 0.0f, 1.0f},
    {40, "bal_ki", 0.5f, 0.0f, 5.0f},
    {41, "bal_kd", 0.0025f, 0.0f, 0.1f},
    {42, "imu_cal", 0.0f, 0.0f, 2.0f},
    {43, "dc_pulse_band", 0.0f, 0.0f, 0.5f},
    {44, "k_accel_lean", 0.0f, 0.0f, 0.1f},  // direct law: deg of lean per mm/s2 of commanded acceleration (0 = off)
};

namespace {
struct Override {
  uint8_t id;
  float value;
};
#if defined(FLAMY_ROBOT_DC)
// Flamy 1 (TT DC gear motors, 66 mm wheels, 2S battery, no front kickstand). Gains: LQR on its MuJoCo model.
// PROFILE-BEGIN (studio/tests/test_flamy_dc.py checks this block against flamy_dc_defaults.json)
const Override PROFILE[] = {
    {1, 1.62517f},   // kp_pitch
    {3, 0.20559f},   // kd_pitch
    {4, 0.02172f},   // kp_speed
    {5, 0.00115f},   // ki_speed
    {11, 500.0f},    // max_speed_mm_s
    {12, 300.0f},    // max_accel_mm_s2
    {15, 66.0f},     // wheel_diameter_mm
    {16, 155.5f},    // track_mm
    {19, 6600.0f},   // vbat_low_mv
    {24, 0.3f},      // kp_motor_dc: duty per m/s2 of wheel acceleration (about m r / 2 T_stall for this robot)
    {32, 0.0f},      // front_stand_enable
};
// PROFILE-END
constexpr uint8_t N_PROFILE = sizeof(PROFILE) / sizeof(PROFILE[0]);
#elif defined(FLAMY_ROBOT_SHELL)
// Shell Flamy (robots/flamy_shell, robots/flamy_shell_mag): TT DC gear motors in the two-half printed body, 100 mm
// wheels, 2S battery, parking tail on an MG90S (no get-up from the back), no front kickstand. Gains: LQR on its MuJoCo
// model, checked in its simulator. pitch_trim_deg: the body's centre of mass is 5 to 6 mm ahead of the axle.
// SHELL-BEGIN (studio/tests/test_flamy_shell.py checks this block against flamy_shell_defaults.json)
const Override PROFILE[] = {
    {1, 1.709f},   // kp_pitch
    {3, 0.2428f},   // kd_pitch
    {4, 0.0258f},   // kp_speed
    {5, 0.0011f},   // ki_speed
    {8, -3.5f},      // pitch_trim_deg
    {11, 500.0f},    // max_speed_mm_s
    {12, 300.0f},    // max_accel_mm_s2: what a lean of about 10 deg can follow with the weight at the axle (0.9.4)
    {15, 100.0f},    // wheel_diameter_mm
    {16, 149.0f},    // track_mm
    {19, 6600.0f},   // vbat_low_mv
    {24, 0.3f},      // kp_motor_dc: duty per m/s2 of wheel acceleration (about m r / 2 T_stall for this robot)
    {32, 0.0f},      // front_stand_enable
    {39, 0.04f},     // bal_kp: with the pulses the motors follow small commands; 0.06 was tuned against the kick (0.9.5)
    {43, 0.25f},     // dc_pulse_band: commands under 25 % as pulses (0.9.5, BRINGUP_LOG 2026-12-05)
    {44, 0.02f},     // k_accel_lean: 6 deg of lean on the 300 mm/s2 ramp, at once (0.9.6, BRINGUP_LOG 2026-12-06)
};
// SHELL-END
constexpr uint8_t N_PROFILE = sizeof(PROFILE) / sizeof(PROFILE[0]);
#else
const Override PROFILE[] = {{0, 0.0f}};
constexpr uint8_t N_PROFILE = 0;
#endif
}  // namespace

float default_of(const Def& d) {
  for (uint8_t i = 0; i < N_PROFILE; ++i) {
    if (PROFILE[i].id == d.id) return clamp(d, PROFILE[i].value);
  }
#if defined(FLAMY_ROBOT_DC) || defined(FLAMY_ROBOT_SHELL)
  if (d.id == BAL_MODE) return 1.0f;  // TT DC motors without encoders: the direct balance law
#endif
  return d.def;
}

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
  for (uint8_t i = 0; i < COUNT; ++i) v_[TABLE[i].id] = default_of(TABLE[i]);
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
