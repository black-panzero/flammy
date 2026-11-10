#include "status_led.h"

#if defined(ARDUINO)

#include <Arduino.h>
#include <math.h>

#include "fwp1.h"

void StatusLed::begin(int pin, bool rgb) {
  pin_ = pin;
  rgb_ = rgb;
  if (pin_ < 0) return;
  if (!rgb_) {
    pinMode(pin_, OUTPUT);
    digitalWrite(pin_, LOW);
  }
  write(0, 0, 0);
}

void StatusLed::emote(uint8_t r, uint8_t g, uint8_t b, uint8_t pattern, uint32_t now_ms) {
  er_ = r;
  eg_ = g;
  eb_ = b;
  ep_ = pattern;
  emote_on_ = true;
  emote_until_ = now_ms + 10000;
}

void StatusLed::write(uint8_t r, uint8_t g, uint8_t b) {
  if (pin_ < 0) return;
  const uint32_t key = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
  if (key == last_rgb_) return;  // avoid needless RMT transactions
  last_rgb_ = key;
  if (rgb_) {
    rgbLedWrite(pin_, r, g, b);
  } else {
    digitalWrite(pin_, (r | g | b) ? HIGH : LOW);
  }
}

static float wave(uint32_t now, uint32_t period_ms) {  // 0..1 breathing
  return 0.5f - 0.5f * cosf(6.2831853f * (now % period_ms) / (float)period_ms);
}

void StatusLed::update(uint8_t state, uint8_t faults, uint32_t now) {
  if (pin_ < 0) return;
  using namespace fwp1;
  const bool safety_state = state == ST_ESTOP || state == ST_FALLEN || (faults & (F_IMU | F_MOTOR));
  if (emote_on_ && ((int32_t)(now - emote_until_) > 0 || safety_state)) emote_on_ = false;

  uint8_t r = 0, g = 0, b = 0, pat = 0;
  if (emote_on_) {
    r = er_; g = eg_; b = eb_; pat = ep_;
  } else {
    switch (state) {
      case ST_BOOT:        r = 40; g = 40; b = 40; pat = 2; break;
      case ST_IDLE:        r = 40; g = 20; b = 0;  pat = 1; break;  // warm, breathing
      case ST_ARMED_WAIT:  r = 80; g = 30; b = 0;  pat = 2; break;  // ember blink
      case ST_BALANCING:   r = 0;  g = 60; b = 20; pat = 0; break;  // ok green
      case ST_FALLEN:      r = 90; g = 0;  b = 0;  pat = 2; break;
      case ST_ESTOP:       r = 120; g = 0; b = 0;  pat = 0; break;
      case ST_WHEELS_TEST: r = 0;  g = 0;  b = 80; pat = 1; break;
      case ST_CALIBRATING: r = 60; g = 0;  b = 60; pat = 2; break;
      case ST_ACTIVE:      r = 0;  g = 60; b = 20; pat = 0; break;  // driving: ok green
      case ST_GETTING_UP:  r = 0;  g = 40; b = 60; pat = 2; break;
      case ST_RESTING:     r = 0;  g = 20; b = 40; pat = 1; break;
      case ST_LOWERING:    r = 0;  g = 40; b = 60; pat = 2; break;
    }
    if ((faults & F_LOW_BATT) && state != ST_ESTOP) { r = 90; g = 60; b = 0; pat = 2; }
  }
  float k = 1.0f;
  if (pat == 1) k = 0.15f + 0.85f * wave(now, 2000);
  else if (pat == 2) k = ((now / 250) & 1) ? 1.0f : 0.0f;
  if (!rgb_ && pat == 1) k = ((now / 1000) & 1) ? 1.0f : 0.0f;  // plain LED: slow blink
  write((uint8_t)(r * k), (uint8_t)(g * k), (uint8_t)(b * k));
}

#endif  // ARDUINO
