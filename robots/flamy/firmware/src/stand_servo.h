// Kickstand servo (hobby servo on PIN_STAND / PIN_FRONT_STAND; an MG90S on every Flamy):
// LEDC 50 Hz PWM, slew-limited angle command. A hobby servo has no position
// feedback, so the reported angle is an estimate: the command followed at the
// servo's own speed. Angle convention = MJCF stand_joint / front_stand_joint:
// 0 = stowed, + = leg swings out and down (rear: back, front: forward).
// robot.yaml components.stand_servo: servo angle = stand q + horn_offset_deg.
// Each robot profile in flamy_config.h sets its own travel, horn offset and
// speed; the values below are fallbacks for a build without a profile.
// The front servo has its own pulse calibration (FRONT_STAND_*): a mirrored
// mount turns the other way, i.e. a negative pulse-per-degree.
#pragma once

#include <stdint.h>

#include "flamy_config.h"

#ifndef STAND_PULSE_MIN_US
#define STAND_PULSE_MIN_US 722.2f     // pulse at q = 0 (stowed): 500 us + horn offset 20 deg
#endif
#ifndef STAND_PULSE_PER_DEG_US
#define STAND_PULSE_PER_DEG_US 11.111f  // 180 deg servo: 2000 us over 180 deg (robot.yaml)
#endif
#ifndef STAND_SERVO_SPEED_DPS
#define STAND_SERVO_SPEED_DPS 400.0f  // servo's own no-load speed at 6 V (estimate model)
#endif
#ifndef STAND_MAX_TRAVEL_DEG
#define STAND_MAX_TRAVEL_DEG 135.0f   // stand_joint range (mjcf/flamy.xml)
#endif
#ifndef STAND_HORN_MAX_DEG
#define STAND_HORN_MAX_DEG 160.0f     // servo travel left after the horn offset (180 - 20); the shell tail uses all 180
#endif
#ifndef FRONT_STAND_PULSE_MIN_US
#define FRONT_STAND_PULSE_MIN_US STAND_PULSE_MIN_US  // until the front mount is measured (cad/build_flamy.py)
#endif
#ifndef FRONT_STAND_PULSE_PER_DEG_US
#define FRONT_STAND_PULSE_PER_DEG_US STAND_PULSE_PER_DEG_US
#endif
#ifndef FRONT_STAND_MAX_TRAVEL_DEG
#define FRONT_STAND_MAX_TRAVEL_DEG STAND_MAX_TRAVEL_DEG  // front_stand_joint range
#endif

class StandServo {
 public:
  explicit StandServo(float pulse_min_us = STAND_PULSE_MIN_US, float pulse_per_deg_us = STAND_PULSE_PER_DEG_US,
                      float max_travel_deg = STAND_MAX_TRAVEL_DEG, float horn_max_deg = STAND_HORN_MAX_DEG)
      : pulse_min_(pulse_min_us), pulse_per_deg_(pulse_per_deg_us), travel_(max_travel_deg), horn_max_(horn_max_deg) {}
  bool begin(int pin);  // false if no stand is fitted (pin < 0) or LEDC attach failed
  bool present() const { return pin_ >= 0; }
  // Every control tick: target deg, slew limit deg/s, horn trim deg (param 31).
  void update(float target_deg, float rate_dps, float trim_deg, float dt);
  void set_now(float deg);  // jump (boot): assume the servo is already there
  float command_deg() const { return cmd_; }      // slewed command (ACTUATORS stand_cmd)
  float estimate_deg() const { return est_; }     // estimated horn position (ACTUATORS stand)
  void release();                                 // stop pulses (servo goes limp)
  // The PWM write itself. update()/release() only compute the duty: on the ESP32 an LEDC duty update on a
  // 50 Hz channel can block for up to a PWM period (20 ms), which stalled the 200 Hz control loop to 25 Hz.
  // servo_writer_start() runs flush() for every servo from a low-priority task.
  void flush();

 private:
  float pulse_min_, pulse_per_deg_, travel_, horn_max_;
  int pin_ = -1;
  float cmd_ = 0, est_ = 0;
  bool driving_ = false;
  volatile uint32_t duty_ = 0;     // wanted (control task)
  uint32_t written_ = 0xFFFFFFFFu; // last written (writer task)
};

// Start the task that writes the servos' PWM (core 0, low priority, 50 Hz; only changed values are written).
void servo_writer_start(StandServo* const* servos, int n);
