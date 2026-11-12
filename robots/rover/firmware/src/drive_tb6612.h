// 8 drive channels on 4x TB6612FNG (one channel per dual-wheel carrier, its one
// dual-shaft TT gear motor). The ESP32-S3 has 8 LEDC channels for 16 IN pins, so each
// drive channel owns ONE LEDC channel and the GPIO matrix routes it to IN1
// (forward) or IN2 (reverse); the other IN pin is driven low (drive / coast,
// like Flamy's DC backend). duty 0 = short brake (IN1 = IN2 = 1), which holds
// the rover on slopes. STBY low = every motor off (high-Z).
#pragma once

#include <stdint.h>

namespace drive {

bool begin();                 // LEDC + GPIO init, STBY low (off)
void standby(bool on);        // true = drivers active (STBY high)
bool active();
// Side duties -1..1 (+ = forward); per-channel polarity from ROVER_CH_INVERT.
void set_sides(float duty_l, float duty_r);
// Per-channel duties -1..1 in pin order (lff lfr lrf lrr rff rfr rrf rrr), ROVER_CH_INVERT applied
// (setup skill channel_test).
void set_channels(const float duty[8]);
void brake_all();             // short brake every channel (STBY unchanged)
void hard_off();              // STBY low immediately (stall watchdog / faults)

}  // namespace drive
