// Crab pin map, transcribed from robots/crab/robot.yaml firmware.boards.esp32s3.
// If you change robot.yaml, change this file too (and docs/WIRING.md).
// Every pin can be overridden from platformio.ini (-DPIN_LED=38 ...). -1 = not connected.
#pragma once

#include "board_pins_common.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(NATIVE_TEST)
#error "The crab firmware targets the ESP32-S3-DevKitC-1 N16R8 (env crab_esp32s3)"
#endif

#define CRAB_LED_IS_RGB 1  // WS2812 on the DevKitC-1 (GPIO 48; 38 on board v1.1)

#ifndef PIN_SDA
#define PIN_SDA 8
#endif
#ifndef PIN_SCL
#define PIN_SCL 9
#endif
#ifndef PIN_SERVO_TX
#define PIN_SERVO_TX 17  // -> bus servo adapter RX / TX-in
#endif
#ifndef PIN_SERVO_RX
#define PIN_SERVO_RX 18  // <- bus servo adapter TX / RX-out
#endif
#ifndef PIN_VBAT
#define PIN_VBAT 1       // battery divider (ADC1_CH0)
#endif
#ifndef PIN_LED
#define PIN_LED 48
#endif

namespace crab_pins {

constexpr int kOut[] = {PIN_SERVO_TX, PIN_LED};
constexpr int kAll[] = {PIN_SDA, PIN_SCL, PIN_SERVO_TX, PIN_SERVO_RX, PIN_VBAT, PIN_LED};

static_assert(px_pins::no_duplicates(kAll), "crab board_pins.h: two functions share one GPIO");
static_assert(px_pins::all_allowed(kAll), "crab board_pins.h: pin is flash/PSRAM/USB or does not exist");
static_assert(px_pins::outputs_ok(kOut), "crab board_pins.h: an output is mapped to an input-only GPIO");
static_assert(px_pins::no_strapping(kOut), "crab board_pins.h: the servo TX sits on a strapping pin");
static_assert(PIN_SDA >= 0 && PIN_SCL >= 0 && PIN_SERVO_TX >= 0 && PIN_SERVO_RX >= 0,
              "I2C and the servo bus pins are mandatory");

}  // namespace crab_pins
