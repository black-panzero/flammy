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
