// Status LED (shared by every robot): WS2812 (ESP32-S3-DevKitC-1, GPIO48 / 38 on v1.1) via the core's
// rgbLedWrite(), or a plain on/off LED elsewhere. Robot state drives the
// colour; an EMOTE_LED frame overrides it until a safety state (ESTOP, FALLEN,
// fault) needs the LED or 10 s pass.
#pragma once

#include <stdint.h>

class StatusLed {
 public:
  void begin(int pin, bool rgb);
  void emote(uint8_t r, uint8_t g, uint8_t b, uint8_t pattern, uint32_t now_ms);
  // Call at ~25-50 Hz from the comms task.
  void update(uint8_t state, uint8_t faults, uint32_t now_ms);
  bool present() const { return pin_ >= 0; }

 private:
  void write(uint8_t r, uint8_t g, uint8_t b);
  int pin_ = -1;
  bool rgb_ = false;
  uint8_t er_ = 0, eg_ = 0, eb_ = 0, ep_ = 0;
  uint32_t emote_until_ = 0;
  bool emote_on_ = false;
  uint32_t last_rgb_ = 0xFFFFFFFF;
};
