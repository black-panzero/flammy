// Parameter table. ids / names / defaults / min / max MUST be identical to
// PARAMS in studio/perceptx_studio/protocol.py (checked by test/test_controller).
// Pure C++; NVS persistence lives in src/params_nvs.cpp.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace params {

enum Id : uint8_t {
  KP_PITCH = 1,
  KI_PITCH = 2,
  KD_PITCH = 3,
  KP_SPEED = 4,
  KI_SPEED = 5,
  K_YAW = 6,
  KP_YAW = 7,
  PITCH_TRIM_DEG = 8,
  MAX_TILT_DEG = 9,
  FALL_ANGLE_DEG = 10,
  MAX_SPEED_MM_S = 11,
  MAX_ACCEL_MM_S2 = 12,
  CMD_TIMEOUT_MS = 13,
  COMP_ALPHA = 14,
  WHEEL_DIAMETER_MM = 15,
  TRACK_MM = 16,
  STEPS_PER_REV = 17,
  VBAT_SCALE = 18,
  VBAT_LOW_MV = 19,
  TELEM_HZ = 20,
  INVERT_LEFT = 21,
  INVERT_RIGHT = 22,
  MAX_TURN_MRAD_S = 23,
  KP_MOTOR_DC = 24,
  DEADBAND_DC = 25,
  STAND_REST_DEG = 26,
  STAND_AUTO = 27,
  GETUP_ENABLE = 28,
  STAND_SPEED_DPS = 29,
  GETUP_MAX_TRIES = 30,
  STAND_TRIM_DEG = 31,
  // front kickstand (a build without PIN_FRONT_STAND ignores them)
  FRONT_STAND_ENABLE = 32,
  FRONT_REST_DEG = 33,
  FRONT_STAND_TRIM_DEG = 34,
  // neck (phone head): targets + slew rate; PARAM_SET is the command (a build without neck pins ignores them)
  NECK_PAN_DEG = 35,
  NECK_TILT_DEG = 36,
  NECK_SPEED_DPS = 37,
  // direct balance law for DC motors without encoders (controller.h, DIRECT_BALANCE_PLAN.md)
  BAL_MODE = 38,
  BAL_KP = 39,
  BAL_KI = 40,
  BAL_KD = 41,
  // command (like the neck params): 1 = "this pose is upright", 2 = "it now leans forward"; the firmware learns
  // the IMU mounting from gravity and sets it back to 0 (imu_math frame_set_up / frame_set_forward)
  IMU_CAL = 42,
  // DC motors: commands under this fraction of full speed are sent as pulses (motor_math::PulseDuty); 0 = off
  DC_PULSE_BAND = 43,
  // direct law: lean put on the target per mm/s2 of commanded acceleration (controller.cpp step_direct); 0 = off
  K_ACCEL_LEAN = 44,
};

constexpr uint8_t COUNT = 44;
constexpr uint8_t ALL = 0xFF;

struct Def {
  uint8_t id;
  const char* name;
  float def;
  float min;
  float max;
};

extern const Def TABLE[COUNT];

// Default of a parameter for the robot this firmware is built for. TABLE holds Flamy 2's (stepper) defaults;
// a build with -DFLAMY_ROBOT_DC (Flamy 1, robots/flamy_dc) overrides some of them (param_table.cpp PROFILE,
// kept equal to robots/flamy_dc/params/flamy_dc_defaults.json). Use this, not Def::def, for "the default".
float default_of(const Def& d);

// Definition for id, or nullptr if unknown.
const Def* find(uint8_t id);

// Live parameter values. Reads of individual 32-bit floats are atomic on
// ESP32 (Xtensa / RISC-V), so the control task may read while the comms task
// writes; a parameter set is applied whole on the next control tick.
class Store {
 public:
  Store() { reset_defaults(); }
  void reset_defaults();
  // Clamp to [min,max] and apply. NaN/inf are rejected (value unchanged).
  // Returns false for unknown ids. *applied receives the stored value.
  bool set(uint8_t id, float v, float* applied = nullptr);
  float get(uint8_t id) const;
  // Convenience for 0/1 flags.
  bool flag(uint8_t id) const { return get(id) >= 0.5f; }

 private:
  volatile float v_[COUNT + 1];
};

float clamp(const Def& d, float v);

}  // namespace params
