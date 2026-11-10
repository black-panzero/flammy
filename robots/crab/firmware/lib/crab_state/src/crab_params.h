// Crab parameter table, ids 32..39, for firmware/common params_core::Store. ids / names /
// defaults / min / max MUST match the `params:` list in robots/crab/robot.yaml (checked by
// test/test_state). NVS persistence: params_nvs (prefix "crab").
#pragma once

#include <stdint.h>

#include "params_core.h"

namespace crab_params {

enum Id : uint8_t {
  GAIT = 32,
  STEP_HEIGHT_MM = 33,
  STRIDE_MM = 34,
  BODY_HEIGHT_MM = 35,
  CYCLE_S = 36,
  MAX_SPEED_MM_S = 37,
  MAX_TURN_MRAD_S = 38,
  CMD_TIMEOUT_MS = 39,
};

constexpr uint8_t COUNT = 8;
extern const params_core::Def TABLE[COUNT];

// The sim rounds integer params on set (gait: Python round, half to even). Call after every
// Store::set (comms on_param_changed, NVS load); returns true if the value was changed.
bool normalize(params_core::Store& s, uint8_t id);

}  // namespace crab_params
