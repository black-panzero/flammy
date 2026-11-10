#include "crab_params.h"

#include <math.h>

namespace crab_params {

// Keep in lock-step with robots/crab/robot.yaml `params:` (and crab_sim._PARAMS_FALLBACK).
const params_core::Def TABLE[COUNT] = {
    {32, "gait", 0.0f, 0.0f, 2.0f},
    {33, "step_height_mm", 35.0f, 10.0f, 70.0f},
    {34, "stride_mm", 60.0f, 10.0f, 110.0f},
    {35, "body_height_mm", 110.0f, 60.0f, 160.0f},
    {36, "cycle_s", 0.9f, 0.4f, 3.0f},
    {37, "max_speed_mm_s", 150.0f, 20.0f, 300.0f},
    {38, "max_turn_mrad_s", 800.0f, 100.0f, 2000.0f},
    {39, "cmd_timeout_ms", 500.0f, 100.0f, 5000.0f},
};

bool normalize(params_core::Store& s, uint8_t id) {
  if (id != GAIT) return false;
  const float v = s.get(id);
  const float r = nearbyintf(v);  // default rounding mode: half to even, like Python round()
  if (r == v) return false;
  s.set(id, r);
  return true;
}

}  // namespace crab_params
