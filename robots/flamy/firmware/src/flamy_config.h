// Build-wide configuration for the Flamy firmware.
#pragma once

#define FLAMY_FW_VERSION "0.1.0"

#if defined(FLAMY_MOTOR_STEPPER) && defined(FLAMY_MOTOR_DC)
#error "Define only one of FLAMY_MOTOR_STEPPER / FLAMY_MOTOR_DC"
#endif
#if !defined(FLAMY_MOTOR_STEPPER) && !defined(FLAMY_MOTOR_DC)
#define FLAMY_MOTOR_STEPPER 1
#endif

#if defined(FLAMY_MOTOR_DC)
#define FLAMY_MOTOR_ID 1  // fwp1::MOTOR_DC
#else
#define FLAMY_MOTOR_ID 0  // fwp1::MOTOR_STEPPER
#endif

// Set FLAMY_NO_BLE to compile BLE out on any target (S2 never has it).
#include "board_pins.h"
#if defined(FLAMY_NO_BLE)
#define FLAMY_BLE 0
#else
#define FLAMY_BLE FLAMY_HAS_BLE
#endif

// --- control loop
#define CONTROL_HZ 200
#define CONTROL_PERIOD_US (1000000 / CONTROL_HZ)

// --- IMU orientation code (see lib/imu_math/src/comp_filter.h remap()).
#ifndef FLAMY_IMU_ORIENT
#define FLAMY_IMU_ORIENT 0  // robot.yaml: x forward, z up
#endif
#ifndef FLAMY_IMU_ADDR
#define FLAMY_IMU_ADDR 0x68  // AD0 low; 0x69 if AD0 is tied high
#endif

// --- robot profile. -DFLAMY_ROBOT_DC = Flamy 1 (robots/flamy_dc): TT DC gear motors without encoders on 66 mm
// wheels, an 81 mm rear kickstand leg, no learned skill packages. Parameter defaults: lib/params PROFILE.
#if defined(FLAMY_ROBOT_DC)
#ifndef DC_USE_ENCODERS
#define DC_USE_ENCODERS 0
#endif
#ifndef DC_V_FULL_MM_S
#define DC_V_FULL_MM_S 853.0f  // no-load wheel speed at full duty on a 2S pack: 200 rpm x 7.4/6 x pi x 66 mm
#endif
#ifndef FLAMY_SKILLS_NONE
#define FLAMY_SKILLS_NONE 1
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.040f   // the stand servo hangs under the electronics deck (small wheels: floor clearance at a lean)
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.130269f   // pivot (-33, 40) -> stowed foot (-62, 167) mm, robots/flamy_dc/cad/mass_properties.json
#endif
#ifndef STAND_PHI0_RAD
#define STAND_PHI0_RAD 0.224497f
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.033f
#endif
#endif

// -DFLAMY_ROBOT_SHELL = the shell Flamys (robots/flamy_shell, robots/flamy_shell_mag): the same TT DC drive without
// encoders in the two-half printed body, 100 mm wheels, and a PARKING TAIL instead of the kickstand: an MG90S on the
// back face turns a short leg about the body x axis, 0 = stowed (up), 180 deg = straight down (lib/skills TAIL).
// Numbers: robots/flamy_dc/cad/body/body_report_*.json `frames` (tail pivot, reach) and mjcf/flamy.xml.
#if defined(FLAMY_ROBOT_SHELL)
#ifndef DC_USE_ENCODERS
#define DC_USE_ENCODERS 0
#endif
#ifndef DC_V_FULL_MM_S
#define DC_V_FULL_MM_S 1291.0f  // no-load wheel speed at full duty on a 2S pack: 200 rpm x 7.4/6 x pi x 100 mm
#endif
#ifndef FLAMY_SKILLS_NONE
#define FLAMY_SKILLS_NONE 1
#endif
#define STAND_TAIL 1
#ifndef STAND_TAIL_DOWN_RAD
#define STAND_TAIL_DOWN_RAD 3.14159265f
#endif
#ifndef STAND_PIVOT_X_M
#define STAND_PIVOT_X_M -0.04405f  // the foot's x (TAIL: it does not change)
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.016f     // servo axis above the axle
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.0584f        // servo axis -> foot centre (reach 61.4 mm - foot radius)
#endif
#ifndef STAND_FOOT_R_M
#define STAND_FOOT_R_M 0.003f
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.050f
#endif
// MG90S on the tail: 500..2500 us over its 180 deg, no horn offset
#define STAND_PULSE_MIN_US 500.0f
#define STAND_MAX_TRAVEL_DEG 180.0f
#define STAND_HORN_MAX_DEG 180.0f
#endif

// --- rear kickstand geometry (lib/skills StandGeometry; defaults = Flamy 2's CAD)
#ifndef STAND_PIVOT_X_M
#define STAND_PIVOT_X_M -0.033f
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.020f
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.160611f
#endif
#ifndef STAND_PHI0_RAD
#define STAND_PHI0_RAD 0.0872777f
#endif
#ifndef STAND_FOOT_R_M
#define STAND_FOOT_R_M 0.006f
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.045f
#endif

// --- front kickstand geometry (lib/skills StandGeometry, metres / radians; side +1 = swings forward).
// Defaults: the rear leg mirrored about the axle. Override per drive model from the CAD
// (robots/flamy/cad/mass_properties*.json -> front_stand pivot / leg / phi0), e.g. -DFRONT_STAND_PIVOT_X_M=0.035f.
#ifndef FRONT_STAND_PIVOT_X_M
#define FRONT_STAND_PIVOT_X_M 0.033f
#endif
#ifndef FRONT_STAND_PIVOT_Z_M
#define FRONT_STAND_PIVOT_Z_M 0.020f
#endif
#ifndef FRONT_STAND_LEG_M
#define FRONT_STAND_LEG_M 0.160611f
#endif
#ifndef FRONT_STAND_PHI0_RAD
#define FRONT_STAND_PHI0_RAD 0.0872777f
#endif
#ifndef FRONT_STAND_FOOT_R_M
#define FRONT_STAND_FOOT_R_M 0.006f
#endif

// --- stepper backend
// FastAccelStepper ramp acceleration used to track the controller's integrated
// wheel speed. High on purpose: the control law already shapes the profile.
#ifndef STEPPER_TRACK_ACCEL_STEPS_S2
#define STEPPER_TRACK_ACCEL_STEPS_S2 120000
#endif
#ifndef STEPPER_MIN_SPEED_STEPS_S
#define STEPPER_MIN_SPEED_STEPS_S 2.0f  // below this the motor is stopped
#endif
#ifndef STEPPER_MAX_SPEED_STEPS_S
#define STEPPER_MAX_SPEED_STEPS_S 40000.0f
#endif

// --- DC backend
#ifndef DC_PWM_HZ
#define DC_PWM_HZ 20000
#endif
#ifndef DC_PWM_BITS
#define DC_PWM_BITS 10  // 80 MHz / 20 kHz allows up to 11 bits
#endif
#ifndef DC_V_FULL_MM_S
#define DC_V_FULL_MM_S 1500.0f  // wheel speed at 100 % duty (JGB37-520 12 V ~330 rpm, 90 mm)
#endif
#ifndef DC_USE_ENCODERS
#define DC_USE_ENCODERS FLAMY_HAS_PCNT
#endif

// --- links
#define UDP_PORT 4210
#define UDP_MAX_SUBSCRIBERS 3
#define UDP_SUBSCRIBER_TIMEOUT_MS 5000
#define WIFI_JOIN_TIMEOUT_MS 20000
#define SOFTAP_PASSWORD "flamy1234"
#define MDNS_HOSTNAME "flamy"
#define SERIAL_BAUD 115200
#define BLE_MTU 247
#define LOG_TEXT_MAX 120  // keeps LOG frames <= 129 B (fits a 185 B iOS MTU)

// --- safety watchdog: comms task kills EN if the control loop stalls
#define CONTROL_STALL_MS 50
