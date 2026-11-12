#include "stand_servo.h"

#include <Arduino.h>

#include "skills.h"

namespace {
constexpr uint32_t PWM_HZ = 50;
constexpr uint8_t PWM_BITS = 14;  // 20 ms / 16384 = 1.22 us resolution
constexpr float PERIOD_US = 1e6f / PWM_HZ;
}  // namespace

bool StandServo::begin(int pin) {
  if (pin < 0) return false;
  if (!ledcAttach(pin, PWM_HZ, PWM_BITS)) return false;
  pin_ = pin;
  ledcWrite(pin_, 0);  // no pulse until the first update (servo holds where it is)
  return true;
}

void StandServo::set_now(float deg) { cmd_ = est_ = deg; }

void StandServo::update(float target_deg, float rate_dps, float trim_deg, float dt) {
  if (target_deg < 0) target_deg = 0;
  if (target_deg > travel_) target_deg = travel_;
  cmd_ = skills::approach(cmd_, target_deg, rate_dps * dt);
  est_ = skills::approach(est_, cmd_, STAND_SERVO_SPEED_DPS * dt);
  if (pin_ < 0) return;
  float horn = cmd_ + trim_deg;
  if (horn < 0) horn = 0;
  if (horn > horn_max_) horn = horn_max_;  // servo travel left after the horn offset (STAND_HORN_MAX_DEG)
  const float us = pulse_min_ + horn * pulse_per_deg_;
  ledcWrite(pin_, (uint32_t)(us / PERIOD_US * ((1u << PWM_BITS) - 1)));
  driving_ = true;
}

void StandServo::release() {
  if (pin_ >= 0 && driving_) ledcWrite(pin_, 0);
  driving_ = false;
}
