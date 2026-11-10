// Rover pin map, transcribed from robots/rover/robot.yaml firmware.boards.esp32s3.
// If you change robot.yaml, change this file too (and docs/WIRING.md).
// Every pin can be overridden from platformio.ini (-DPIN_STBY=11 ...). -1 = not connected.
#pragma once

#include "board_pins_common.h"

#if !defined(CONFIG_IDF_TARGET_ESP32S3) && !defined(NATIVE_TEST)
#error "The rover firmware targets the ESP32-S3-DevKitC-1 N16R8 (env rover_esp32s3)"
#endif

#define ROVER_LED_IS_RGB 1  // WS2812 on the DevKitC-1

#ifndef PIN_SDA
#define PIN_SDA 8
#endif
#ifndef PIN_SCL
#define PIN_SCL 9
#endif
#ifndef PIN_STBY
#define PIN_STBY 10
#endif
#ifndef PIN_VBAT
#define PIN_VBAT 1
#endif
#ifndef PIN_LED
#define PIN_LED 48
#endif

// 8 drive channels, one per dual-wheel carrier: {IN1, IN2}.
// Order: left side (front bogie front/rear pair, rear bogie front/rear pair), then right side.
#ifndef PIN_LFF_1
#define PIN_LFF_1 4
#define PIN_LFF_2 5
#endif
#ifndef PIN_LFR_1
#define PIN_LFR_1 6
#define PIN_LFR_2 7
#endif
#ifndef PIN_LRF_1
#define PIN_LRF_1 15
#define PIN_LRF_2 16
#endif
#ifndef PIN_LRR_1
#define PIN_LRR_1 17
#define PIN_LRR_2 18
#endif
#ifndef PIN_RFF_1
#define PIN_RFF_1 38
#define PIN_RFF_2 39
#endif
#ifndef PIN_RFR_1
#define PIN_RFR_1 40
#define PIN_RFR_2 41
#endif
#ifndef PIN_RRF_1
#define PIN_RRF_1 42
#define PIN_RRF_2 2
#endif
#ifndef PIN_RRR_1
#define PIN_RRR_1 12
#define PIN_RRR_2 13
#endif

namespace rover_pins {

constexpr int N_CH = 8;
constexpr int CH_IN1[N_CH] = {PIN_LFF_1, PIN_LFR_1, PIN_LRF_1, PIN_LRR_1, PIN_RFF_1, PIN_RFR_1, PIN_RRF_1, PIN_RRR_1};
constexpr int CH_IN2[N_CH] = {PIN_LFF_2, PIN_LFR_2, PIN_LRF_2, PIN_LRR_2, PIN_RFF_2, PIN_RFR_2, PIN_RRF_2, PIN_RRR_2};
constexpr bool CH_LEFT[N_CH] = {true, true, true, true, false, false, false, false};
constexpr const char* CH_NAME[N_CH] = {"lff", "lfr", "lrf", "lrr", "rff", "rfr", "rrf", "rrr"};

constexpr int kOut[] = {PIN_LFF_1, PIN_LFF_2, PIN_LFR_1, PIN_LFR_2, PIN_LRF_1, PIN_LRF_2, PIN_LRR_1, PIN_LRR_2,
                        PIN_RFF_1, PIN_RFF_2, PIN_RFR_1, PIN_RFR_2, PIN_RRF_1, PIN_RRF_2, PIN_RRR_1, PIN_RRR_2,
                        PIN_STBY, PIN_LED};
constexpr int kAll[] = {PIN_LFF_1, PIN_LFF_2, PIN_LFR_1, PIN_LFR_2, PIN_LRF_1, PIN_LRF_2, PIN_LRR_1, PIN_LRR_2,
                        PIN_RFF_1, PIN_RFF_2, PIN_RFR_1, PIN_RFR_2, PIN_RRF_1, PIN_RRF_2, PIN_RRR_1, PIN_RRR_2,
                        PIN_STBY, PIN_LED, PIN_SDA, PIN_SCL, PIN_VBAT};

static_assert(px_pins::no_duplicates(kAll), "rover board_pins.h: two functions share one GPIO");
static_assert(px_pins::all_allowed(kAll), "rover board_pins.h: pin is flash/PSRAM/USB or does not exist");
static_assert(px_pins::outputs_ok(kOut), "rover board_pins.h: an output is mapped to an input-only GPIO");
static_assert(px_pins::no_strapping(kOut), "rover board_pins.h: a motor output sits on a strapping pin");
static_assert(PIN_SDA >= 0 && PIN_SCL >= 0 && PIN_STBY >= 0, "I2C and STBY pins are mandatory");

}  // namespace rover_pins
