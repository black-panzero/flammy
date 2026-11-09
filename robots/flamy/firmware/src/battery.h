// Battery voltage through the 30k/10k divider (robot.yaml vbat_divider).
// analogReadMilliVolts() uses the eFuse ADC calibration; 11 dB attenuation
// (Arduino default) reads up to ~3.1 V at the pin = ~12.5 V at the pack with
// vbat_scale 4.03. A full 3S pack (12.6 V) sits at the top of that range, see
// docs/WIRING.md for a 39k/10k option.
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
