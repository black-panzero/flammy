// Build-wide configuration for the crab firmware (constants from robots/crab/sim/crab_sim.py
// and robots/crab/robot.yaml). Every #ifndef value can be overridden with -D in platformio.ini.
#pragma once

#define CRAB_FW_VERSION "crab-0.1.0"  // <= 16 chars (INFO)

// --- control loop (core 1): 100 Hz, servo SYNC WRITE every 2nd tick (50 Hz), feedback 20 Hz
#define CRAB_CONTROL_HZ 100
#define SERVO_WRITE_DIV 2         // 100 / 2 = 50 Hz goal-position SYNC WRITE
// feedback: SYNC READ on ticks 1 and 6 (mod 10) = 20 Hz, never on a write tick (control.cpp)
#define TELEM_HZ 50.0f            // the crab has no telem_hz param (robot.yaml params 32-39)
#define JOINTS_HZ 20              // JOINTS telemetry (PROTOCOL.md: <= 20 Hz)
#define COMP_ALPHA 0.98f          // tilt filter (accel weight 2 %)

#ifndef CRAB_IMU_ORIENT
#define CRAB_IMU_ORIENT 0         // x forward, z up (comp_filter.h remap codes)
#endif
#ifndef CRAB_IMU_ADDR
#define CRAB_IMU_ADDR 0x68
#endif
#define IMU_LOST_TICKS 50         // 0.5 s of failed reads while standing -> F_IMU, sit down
#define IMU_CAL_MIN_SAMPLES 150   // of the 200 taken during CALIBRATING (2 s at 100 Hz)
#define IMU_CAL_MAX_SPREAD_DPS 3.0f

// --- battery: 3S pack through 39k / 10k (docs/WIRING.md) -> ratio 4.9 (12.6 V = 2.57 V at the pin)
#ifndef CRAB_VBAT_SCALE
#define CRAB_VBAT_SCALE 4.9f
#endif
#define VBAT_PRESENT_MV 3000.0f   // below: no divider fitted -> use the servos' own voltage reading

// --- servo bus (Feetech STS3215, half-duplex UART, docs/WIRING.md)
#ifndef SERVO_BAUD
#define SERVO_BAUD 1000000
#endif
#ifndef CRAB_SERVO_ECHO
#define CRAB_SERVO_ECHO 0         // 1 if the adapter loops TX back onto RX (single-wire + diode)
#endif
#define SERVO_REPLY_TIMEOUT_US 1500
#define SERVO_SPEED_MARGIN 1.25   // goal speed = |dq| / 20 ms x margin, so a step ends in time
#define SERVO_SPEED_MIN 40        // step/s
#define SERVO_ACC 0               // 0 = no servo-side ramp (the gait already shapes motion)
#define SERVO_LOST_MS 1000        // no feedback for this long while torque is on -> F_MOTOR
#define SERVO_MAX_TEMP_C 70
#define SERVO_TORQUE_REFRESH_MS 500  // re-broadcast the torque state (a lost packet is not fatal)
#ifndef CRAB_ALLOW_MISSING_SERVOS
#define CRAB_ALLOW_MISSING_SERVOS 0  // 1: bench bring-up with a partial bus (no boot F_MOTOR)
#endif

// Joint -> servo mapping: id = leg * 3 + joint + 1 (robot.yaml servo_ids), steps =
// 2048 + dir * q * 4096 / 2pi + offset. Direction per joint type (coxa, femur, tibia) and a
// per-servo offset table in steps (manifest joint order). Verify at bring-up step 2 (BRINGUP.md);
// prefer re-seating the horn / the servo's own centre calibration over large offsets.
#ifndef CRAB_DIR_COXA
#define CRAB_DIR_COXA 1
#endif
#ifndef CRAB_DIR_FEMUR
#define CRAB_DIR_FEMUR 1
#endif
#ifndef CRAB_DIR_TIBIA
#define CRAB_DIR_TIBIA 1
#endif
#ifndef CRAB_SERVO_OFFSETS
#define CRAB_SERVO_OFFSETS {0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0}
#endif

// --- links
#define CRAB_NAME_PREFIX "Crab"
#define CRAB_NVS_PREFIX "crab"
#define CRAB_SOFTAP_PASSWORD "crab1234"
#define CRAB_MDNS_HOST "crab"
#define CRAB_UDP_PORT 4210
#define SERIAL_BAUD 115200

// Comms task broadcasts torque-off if the control loop stops ticking while the servos hold.
#define CONTROL_STALL_MS 100
