// Build-wide configuration for the rover firmware (constants from
// robots/rover/sim/rover_sim.py and robots/rover/robot.yaml).
#pragma once

#define ROVER_FW_VERSION "rover-0.1.0"

#define CONTROL_HZ 200
#define TELEM_HZ 50.0f          // the rover has no telem_hz param (robot.yaml params 32-37)
#define COMP_ALPHA 0.98f        // RoverSim TiltFilter

#ifndef ROVER_IMU_ORIENT
#define ROVER_IMU_ORIENT 0      // x forward, z up (comp_filter.h remap codes)
#endif
#ifndef ROVER_IMU_ADDR
#define ROVER_IMU_ADDR 0x68
#endif

// Battery: 2S pack through 100k / 47k (docs/WIRING.md) -> ratio 3.128.
#ifndef ROVER_VBAT_SCALE
#define ROVER_VBAT_SCALE 3.128f
#endif

// TB6612: IN pins carry the PWM (PWMA/PWMB tied high), LEDC 20 kHz.
#ifndef DRIVE_PWM_HZ
#define DRIVE_PWM_HZ 20000
#endif
#ifndef DRIVE_PWM_BITS
#define DRIVE_PWM_BITS 10
#endif
// Per-channel polarity, bit i = channel i in board_pins.h order (lff lfr lrf lrr rff rfr rrf rrr).
// Default: the right side is mirrored (WIRING.md: wire every channel with the same polarity).
#ifndef ROVER_CH_INVERT
#define ROVER_CH_INVERT 0xF0
#endif

// links
#define ROVER_NAME_PREFIX "Rover"
#define ROVER_NVS_PREFIX "rover"
#define ROVER_SOFTAP_PASSWORD "rover1234"
#define ROVER_MDNS_HOST "rover"
#define ROVER_UDP_PORT 4210
#define SERIAL_BAUD 115200

// Comms task cuts STBY if the control loop stops ticking while driving.
#define CONTROL_STALL_MS 50
