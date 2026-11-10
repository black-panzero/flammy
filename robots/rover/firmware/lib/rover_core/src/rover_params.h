// Rover parameter table: robots/rover/robot.yaml `params:` (ids 32-37).
// ids / names / defaults / min / max MUST match the manifest (checked by
// test/test_rover). Unknown ids (incl. Flamy's 1-31) get ACK 2 from comms.
#pragma once

#include <stdint.h>

#include "params_core.h"

namespace rover_params {

enum Id : uint8_t {
  MAX_SPEED_MM_S = 32,
  MAX_TURN_MRAD_S = 33,
  MAX_ACCEL_MM_S2 = 34,
  CMD_TIMEOUT_MS = 35,
  TURN_SLIP_GAIN = 36,
  FALL_ANGLE_DEG = 37,
};

constexpr uint8_t COUNT = 6;
extern const params_core::Def TABLE[COUNT];

}  // namespace rover_params
