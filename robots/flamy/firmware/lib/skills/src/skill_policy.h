// Learned / package skill policy as compiled into the firmware. Instances are
// generated from robots/flamy/skills/<name>/policy.json into policy.h by
// robots/flamy/sim/skill_runtime.py policy_header() (scripts/gen_skills.py).
// Pure C++, no heap.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace skills {

enum PolicyKind : uint8_t { POLICY_MLP = 0, POLICY_SEQUENCE = 1, POLICY_GAINS = 2 };
enum Activation : uint8_t { ACT_LINEAR = 0, ACT_TANH = 1, ACT_RELU = 2 };

// Observation / action indices (skill_runtime.py OBS_NAMES / ACT_NAMES, same order).
enum ObsIndex : uint8_t {
  OBS_PITCH = 0, OBS_PITCH_RATE, OBS_YAW_RATE, OBS_V_WHEEL, OBS_STAND, OBS_STAND_CMD, OBS_T,
  OBS_REST_PITCH, OBS_SIN_PITCH, OBS_COS_PITCH, OBS_TARGET, OBS_PROGRESS, OBS_ACCEL_X, OBS_ACCEL_Z,
  OBS_COUNT
};
enum ActIndex : uint8_t {
  ACTN_WHEEL_ACCEL = 0, ACTN_WHEEL_SPEED, ACTN_BALANCE_TRIM, ACTN_YAW_RATE, ACTN_STAND, ACTN_STAND_RATE,
  ACTN_DONE, ACTN_CMD_V, ACTN_COUNT
};

struct Layer {
  const float* W;  // [n_out][n_in], row major
  const float* b;  // [n_out]
  uint16_t n_in, n_out;
  uint8_t act;     // Activation
};

constexpr int MAX_WIDTH = 64;  // hidden width limit (ESP32 stack buffers)

struct Policy {
  uint8_t id;
  const char* name;
  uint8_t kind;  // PolicyKind
  float timeout_s;
  uint8_t n_obs;
  const uint8_t* obs;  // ObsIndex per input
  uint8_t n_act;
  const uint8_t* act;  // ActIndex per output
  // mlp
  const Layer* layers;
  uint8_t n_layers;
  const float* obs_mean;
  const float* obs_std;
  const float* act_scale;
  const float* act_offset;
  // sequence
  const float* kf_t;  // [n_frames]
  const float* kf_v;  // [n_frames][n_act]
  uint16_t n_frames;
  uint8_t step_interp;
  // gains: kp_pitch, ki_pitch, kd_pitch, kp_speed, ki_speed (NaN = keep the param)
  const float* gains;
  // kind gains on any skill but balance: tuning-constant overrides for the built-in with this id
  // (names = skills::Tuning members = skill_runtime.py TUNABLE)
  const char* const* tune_names;
  const float* tune_values;
  uint8_t n_tune;
};

}  // namespace skills
