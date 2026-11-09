// One interface for both drive backends (selected at compile time with
// -DFLAMY_MOTOR_STEPPER or -DFLAMY_MOTOR_DC). All speeds are wheel ground
// speeds in mm/s, + = robot forward; invert_left/right are applied inside.
#pragma once

#include <stdint.h>

struct MotorConfig {
  float wheel_diameter_mm = 90;
  float steps_per_rev = 3200;  // stepper: full steps x microsteps; DC: encoder counts/rev
  bool invert_left = false;
  bool invert_right = true;
  float kp_motor_dc = 0.8f;
  float deadband_dc = 0.06f;
};

class Motors {
 public:
  virtual ~Motors() {}
  virtual bool begin() = 0;
  // Drives the EN / sleep / standby pin. Disabling also stops the wheels.
  virtual void enable(bool on) = 0;
  virtual bool enabled() const = 0;
  // Called every control tick. a_cmd (m/s², common wheel acceleration from the
  // pitch loop) is used by the DC duty law; steppers only need the speeds.
  virtual void set_wheels(const MotorConfig& c, float v_left, float v_right, float a_cmd,
                          float dt) = 0;
  // Measured (stepper: generated; DC: encoder or estimated) ground speeds.
  virtual void get_speeds(const MotorConfig& c, float* v_left, float* v_right) = 0;
  // Cumulative wheel travel in mm since boot (odometry).
  virtual void get_distances(const MotorConfig& c, float* d_left, float* d_right) = 0;
  virtual bool has_encoders() const = 0;
};

Motors* motors_create();
