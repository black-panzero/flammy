// 200 Hz control task: IMU -> filter -> supervisor -> controller -> motors.
#pragma once

#include <stdint.h>

// Initialise IMU and motors (call from setup, before tasks start).
// Returns boot fault bits (fwp1::F_IMU / F_MOTOR).
uint8_t control_begin();
void control_task(void* arg);
bool control_save_bias();   // comms task, after a calibration (motors off)
bool control_has_encoders();
