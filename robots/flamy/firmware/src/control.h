// 200 Hz control task: IMU -> filter -> supervisor -> controller -> motors.
#pragma once

#include <stdint.h>

// Initialise IMU and motors (call from setup, before tasks start).
// Returns boot fault bits (fwp1::F_IMU / F_MOTOR).
uint8_t control_begin();
// After g_sup.begin(): lets the supervisor ACK 4 skills the runtime does not know.
void control_attach_supervisor();
void control_task(void* arg);
bool control_save_bias();
bool control_save_frame();  // the learned IMU mounting -> NVS   // comms task, after a calibration (motors off)
bool control_has_encoders();
