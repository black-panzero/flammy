// Comms task (core 0): links, FWP1 dispatch, telemetry, logs, battery, LED,
// control-loop stall watchdog.
#pragma once

#include <stdint.h>

void comms_begin();
void comms_task(void* arg);
uint8_t comms_caps();
void comms_set_encoders(bool on);  // call before comms_task starts
