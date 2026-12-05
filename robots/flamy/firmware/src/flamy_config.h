// Build-wide configuration for the Flamy firmware.
#pragma once

// Firmware version: the robot reports it in INFO (16 chars max) and the Studio shows it. Bump it for every build
// that goes onto a robot: robots/flamy_shell/firmware/release.py archives each version once (binaries, source
// patch, manifest) under releases/<version>/ and refuses to overwrite one, so any flashed build can be put back.
#ifndef FLAMY_FW_VERSION
#define FLAMY_FW_VERSION "0.9.6"
#endif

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

// --- kickstand of Flamy 1 and Flamy 2: a PARKING LEG on an MG90S micro servo (0.216 N m stall at 6 V). The servo
// cannot lift the body (up to 0.8 N m lying flat), so the leg is only ever stowed (0) or down on the hard stop of its
// bracket (lib/skills StandGeometry TAIL): the wheels lean the body onto it and stand it up again, there is no stand
// push, no catch of a fast fall and no get-up from the back (the skill fails and the supervisor asks for help).
// The TAIL model wants the foot's position with the leg on the stop: STAND_PIVOT_X_M is the foot's x there and
// STAND_PIVOT_Z_M - STAND_LEG_M its z. Numbers: <robot>/cad/mass_properties.json `stand.tail`, `stand.servo`
// (robots/flamy/cad/build_flamy.py). Servo angle = stand q + horn offset, 2000 us over 180 deg.

// --- robot profile. -DFLAMY_ROBOT_DC = Flamy 1 (robots/flamy_dc): TT DC gear motors without encoders on 66 mm
// wheels, a 49 mm parking leg (servo axis at x -52, z 30 mm; parked lean 9 deg), no learned skill packages.
// Parameter defaults: lib/params PROFILE.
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
#define STAND_TAIL 1
#ifndef STAND_TAIL_DOWN_RAD
#define STAND_TAIL_DOWN_RAD 2.897247f  // joint angle on the hard stop, 166 deg
#endif
#ifndef STAND_PIVOT_X_M
#define STAND_PIVOT_X_M -0.054552f  // the foot's x with the leg on the stop
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.030067f   // the foot's z there (-18.70 mm) + STAND_LEG_M
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.048763f       // servo axis -> foot centre
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.033f
#endif
#ifndef STAND_MAX_TRAVEL_DEG
#define STAND_MAX_TRAVEL_DEG 166.0f  // stand_joint range (mjcf/flamy.xml): 0 = stowed .. on the stop
#endif
#ifndef STAND_PULSE_MIN_US
#define STAND_PULSE_MIN_US 577.8f    // pulse at q = 0: 500 us + horn offset 7 deg (the travel sits mid-range)
#endif
#ifndef STAND_HORN_MAX_DEG
#define STAND_HORN_MAX_DEG 173.0f
#endif
#ifndef STAND_SERVO_SPEED_DPS
#define STAND_SERVO_SPEED_DPS 600.0f  // MG90S no-load, 0.10 s/60 deg (estimate model)
#endif
#endif

// --- robot profile, no -DFLAMY_ROBOT_*: Flamy 2 (robots/flamy): NEMA17 steppers on 90 mm wheels, a 47 mm parking
// leg (servo axis at x -52, z 20 mm; parked lean 13 deg).
#if !defined(FLAMY_ROBOT_DC) && !defined(FLAMY_ROBOT_SHELL)
#define STAND_TAIL 1
#ifndef STAND_TAIL_DOWN_RAD
#define STAND_TAIL_DOWN_RAD 2.879793f  // joint angle on the hard stop, 165 deg
#endif
#ifndef STAND_PIVOT_X_M
#define STAND_PIVOT_X_M -0.057734f  // the foot's x with the leg on the stop
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.020351f   // the foot's z there (-26.70 mm) + STAND_LEG_M
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.047048f       // servo axis -> foot centre
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.045f
#endif
#ifndef STAND_MAX_TRAVEL_DEG
#define STAND_MAX_TRAVEL_DEG 165.0f  // stand_joint range (mjcf/flamy.xml): 0 = stowed .. on the stop
#endif
#ifndef STAND_PULSE_MIN_US
#define STAND_PULSE_MIN_US 583.3f    // pulse at q = 0: 500 us + horn offset 7.5 deg (the travel sits mid-range)
#endif
#ifndef STAND_HORN_MAX_DEG
#define STAND_HORN_MAX_DEG 172.5f
#endif
#ifndef STAND_SERVO_SPEED_DPS
#define STAND_SERVO_SPEED_DPS 600.0f  // MG90S no-load, 0.10 s/60 deg (estimate model)
#endif
#endif

// -DFLAMY_ROBOT_SHELL = the shell Flamys (robots/flamy_shell, robots/flamy_shell_mag): the same TT DC drive without
// encoders in the two-half printed body, 100 mm wheels, and a PARKING TAIL instead of the kickstand: a leg in a centre
// slot on the back on an MG90S whose axis is parallel to the wheel axle. An MG90S (0.18 N m at 5 V) cannot lift the
// body (0.95 N m from flat), so the leg is only ever stowed (0) or fully down (lib/skills StandGeometry TAIL): the
// wheels lean the body onto it and stand it up again, and there is no get-up from the back.
// Numbers: robots/flamy_dc/cad/body/body_report_*.json `tail` (foot_down_xz_mm, leg_mm, q_down_deg, q_stop_deg) and
// mjcf/flamy.xml. The TAIL model wants the foot's position with the leg down: STAND_PIVOT_X_M is the foot's x there
// and STAND_PIVOT_Z_M - STAND_LEG_M its z (the servo axis itself is at x -33, z 18 mm).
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
#define STAND_TAIL_DOWN_RAD 2.94036f  // joint angle with the leg down, 168.47 deg (the hard stop is at 171.47)
#endif
#ifndef STAND_PIVOT_X_M
#define STAND_PIVOT_X_M -0.03896f  // the foot's x with the leg down
#endif
#ifndef STAND_PIVOT_Z_M
#define STAND_PIVOT_Z_M 0.01832f   // the foot's z with the leg down + STAND_LEG_M
#endif
#ifndef STAND_LEG_M
#define STAND_LEG_M 0.05704f       // servo axis -> foot centre
#endif
#ifndef STAND_FOOT_R_M
#define STAND_FOOT_R_M 0.0051f
#endif
#ifndef STAND_WHEEL_R_M
#define STAND_WHEEL_R_M 0.050f
#endif
// MG90S on the tail: 500..2500 us over its 180 deg; servo angle = joint angle + 2 deg, commands end at the leg-down
// angle + 3 deg (the hard stop in the body), so the servo is never driven into the stop or past its own travel
#define STAND_PULSE_MIN_US 522.2f
#define STAND_MAX_TRAVEL_DEG 171.47f
#define STAND_HORN_MAX_DEG 178.0f
#ifndef STAND_SERVO_SPEED_DPS
#define STAND_SERVO_SPEED_DPS 600.0f  // MG90S no-load, 0.10 s/60 deg (estimate model)
#endif
#endif

// --- rear kickstand geometry (lib/skills StandGeometry). Every robot profile above sets its own numbers; these
// fallbacks (a 161 mm swing leg on a strong servo, Flamy 2 before its MG90S parking leg) only fill what a profile leaves out.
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
#define SERIAL_BAUD 921600  // USB link (Studio): 115200 is too slow for telemetry at telem_hz; the boot ROM still
                             // prints at 115200, so its first lines look garbled in a 921600 monitor
#define BLE_MTU 247
#define LOG_TEXT_MAX 120  // keeps LOG frames <= 129 B (fits a 185 B iOS MTU)

// --- safety watchdog: comms task kills EN if the control loop stalls
#define CONTROL_STALL_MS 50
