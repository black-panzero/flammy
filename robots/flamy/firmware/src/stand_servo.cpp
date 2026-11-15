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
  written_ = duty_ = 0;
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
  duty_ = (uint32_t)(us / PERIOD_US * ((1u << PWM_BITS) - 1));
  driving_ = true;
}

void StandServo::release() {
  if (pin_ >= 0) duty_ = 0;
  driving_ = false;
}

void StandServo::flush() {
  if (pin_ < 0) return;
  const uint32_t d = duty_;
  if (d == written_) return;
  ledcWrite(pin_, d);
  written_ = d;
}

namespace {
StandServo* g_servos[6];
int g_n_servos = 0;
void servo_task(void*) {
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));  // one write per PWM period at most
    for (int i = 0; i < g_n_servos; ++i) g_servos[i]->flush();
  }
}
}  // namespace

void servo_writer_start(StandServo* const* servos, int n) {
  if (g_n_servos) return;
  for (int i = 0; i < n && i < 6; ++i) g_servos[g_n_servos++] = servos[i];
  xTaskCreatePinnedToCore(servo_task, "servo", 3072, nullptr, 2, nullptr, 0);
}
