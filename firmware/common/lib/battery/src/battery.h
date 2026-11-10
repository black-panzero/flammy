// Battery voltage through a resistor divider (robot.yaml vbat_divider; scale =
// divider ratio, Flamy param vbat_scale, rover constant). analogReadMilliVolts()
// uses the eFuse ADC calibration; 11 dB attenuation reads up to ~3.1 V at the
// pin. ESP32/Arduino only (the .cpp is compiled out elsewhere).
#pragma once

#include <stdint.h>

class Battery {
 public:
  void begin(int pin);
  // Call at ~10 Hz. Returns filtered pack voltage in mV (0 if no pin).
  float update(float vbat_scale);
  float mv() const { return mv_; }
  bool present() const { return pin_ >= 0; }

 private:
  int pin_ = -1;
  float mv_ = 0;
  bool init_ = false;
};
