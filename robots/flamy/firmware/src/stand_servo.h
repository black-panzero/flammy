// Kickstand servo (DS3218MG-class hobby servo on PIN_STAND): LEDC 50 Hz PWM,
// slew-limited angle command. A hobby servo has no position feedback, so the
// reported angle is an estimate: the command followed at the servo's own speed.
// Angle convention = MJCF stand_joint: 0 = stowed, + = leg swings back/down.
// robot.yaml components.stand_servo: servo angle = stand q + horn_offset_deg (20).
#pragma once

#include <stdint.h>

#ifndef STAND_PULSE_MIN_US
#define STAND_PULSE_MIN_US 722.2f     // pulse at q = 0 (stowed): 500 us + horn offset 20 deg
#endif
#ifndef STAND_PULSE_PER_DEG_US
#define STAND_PULSE_PER_DEG_US 11.111f  // DS3218MG 180 deg version: 2000 us over 180 deg (robot.yaml)
#endif
#ifndef STAND_SERVO_SPEED_DPS
#define STAND_SERVO_SPEED_DPS 400.0f  // servo's own no-load speed at 6 V (estimate model)
#endif
#ifndef STAND_MAX_TRAVEL_DEG
#define STAND_MAX_TRAVEL_DEG 135.0f   // stand_joint range (mjcf/flamy.xml)
#endif

class StandServo {
 public:
  bool begin(int pin);  // false if no stand is fitted (pin < 0) or LEDC attach failed
  bool present() const { return pin_ >= 0; }
  // Every control tick: target deg, slew limit deg/s, horn trim deg (param 31).
  void update(float target_deg, float rate_dps, float trim_deg, float dt);
  void set_now(float deg);  // jump (boot): assume the servo is already there
  float command_deg() const { return cmd_; }      // slewed command (ACTUATORS stand_cmd)
  float estimate_deg() const { return est_; }     // estimated horn position (ACTUATORS stand)
  void release();                                 // stop pulses (servo goes limp)

 private:
  int pin_ = -1;
  float cmd_ = 0, est_ = 0;
  bool driving_ = false;
};
