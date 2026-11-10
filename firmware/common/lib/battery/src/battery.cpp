#include "battery.h"

#if defined(ARDUINO)

#include <Arduino.h>

void Battery::begin(int pin) {
  pin_ = pin;
  if (pin_ < 0) return;
  pinMode(pin_, INPUT);
  analogSetPinAttenuation(pin_, ADC_11db);
}

float Battery::update(float vbat_scale) {
  if (pin_ < 0) return 0;
  // 4-sample average, then a ~1 s IIR at 10 Hz.
  uint32_t acc = 0;
  for (int i = 0; i < 4; ++i) acc += analogReadMilliVolts(pin_);
  const float v = (acc / 4.0f) * vbat_scale;
  if (!init_) {
    mv_ = v;
    init_ = true;
  } else {
    mv_ += 0.1f * (v - mv_);
  }
  return mv_;
}

#endif  // ARDUINO
