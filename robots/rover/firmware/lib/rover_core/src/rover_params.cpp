#include "rover_params.h"

namespace rover_params {

// Keep in lock-step with robots/rover/robot.yaml `params:`.
const params_core::Def TABLE[COUNT] = {
    {32, "max_speed_mm_s", 350.0f, 50.0f, 600.0f},
    {33, "max_turn_mrad_s", 700.0f, 100.0f, 4000.0f},
    {34, "max_accel_mm_s2", 600.0f, 100.0f, 3000.0f},
    {35, "cmd_timeout_ms", 500.0f, 100.0f, 5000.0f},
    {36, "turn_slip_gain", 1.6f, 1.0f, 3.0f},
    {37, "fall_angle_deg", 50.0f, 20.0f, 80.0f},
};

}  // namespace rover_params
