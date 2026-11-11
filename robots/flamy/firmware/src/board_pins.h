// Per-target pin map, transcribed from robots/flamy/robot.yaml (firmware.boards).
// If you change robot.yaml, change this file too (and docs/WIRING.md).
//
// Every pin can be overridden from platformio.ini, e.g. -DPIN_LED=38 for an
// ESP32-S3-DevKitC-1 v1.1 (RGB LED moved from GPIO48 to GPIO38).
// -1 = not connected.
#pragma once

#include <stdint.h>

#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define FLAMY_BOARD_ID 2          // fwp1::BOARD_ESP32S3
  #define FLAMY_BOARD_NAME "ESP32-S3"
  #define FLAMY_HAS_BLE 1
  #define FLAMY_HAS_PCNT 1
  #define FLAMY_LED_IS_RGB 1        // WS2812 on DevKitC-1
  #define D_SDA 8
  #define D_SCL 9
  #define D_STEP_L 4
  #define D_DIR_L 5
  #define D_STEP_R 6
  #define D_DIR_R 7
  #define D_EN 15
  #define D_VBAT 1
  #define D_LED 48
  #define D_DC_L_IN1 4
  #define D_DC_L_IN2 5
  #define D_DC_R_IN1 6
  #define D_DC_R_IN2 7
  #define D_ENC_LA 10
  #define D_ENC_LB 11
  #define D_ENC_RA 12
  #define D_ENC_RB 13
  #define D_STAND 14                // kickstand servo signal (LEDC 50 Hz)
  #define D_FRONT_STAND 18          // front kickstand servo signal
  #define D_NECK_PAN 16             // neck servos (MG90S), LEDC 50 Hz
  #define D_NECK_TILT 17
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  #define FLAMY_BOARD_ID 3          // fwp1::BOARD_ESP32C3 (experimental)
  #define FLAMY_BOARD_NAME "ESP32-C3"
  #define FLAMY_HAS_BLE 1
  #define FLAMY_HAS_PCNT 0          // C3 has no pulse counter
  #define FLAMY_LED_IS_RGB 0
  #define D_SDA 8                   // strapping pin: needs the I2C pull-up (high at boot)
  #define D_SCL 9                   // BOOT button pin: do not press while running
  #define D_STEP_L 4
  #define D_DIR_L 5
  #define D_STEP_R 6
  #define D_DIR_R 7
  #define D_EN 10
  #define D_VBAT 0
  #define D_LED -1
  #define D_STAND 3                 // kickstand servo signal
  #define D_FRONT_STAND 1           // front kickstand servo signal
  // DC backend on C3 is not mapped in robot.yaml; reuse the stepper pins.
  #define D_DC_L_IN1 4
  #define D_DC_L_IN2 5
  #define D_DC_R_IN1 6
  #define D_DC_R_IN2 7
  #define D_ENC_LA -1
  #define D_ENC_LB -1
  #define D_ENC_RA -1
  #define D_ENC_RB -1
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
  #define FLAMY_BOARD_ID 1          // fwp1::BOARD_ESP32S2 (Wi-Fi only)
  #define FLAMY_BOARD_NAME "ESP32-S2"
  #define FLAMY_HAS_BLE 0           // S2 has no Bluetooth
  #define FLAMY_HAS_PCNT 1
  #define FLAMY_LED_IS_RGB 1
  #define D_SDA 8
  #define D_SCL 9
  #define D_STEP_L 4
  #define D_DIR_L 5
  #define D_STEP_R 6
  #define D_DIR_R 7
  #define D_EN 15
  #define D_VBAT 1
  // ESP32-S2-Saola-1: on-board WS2812 on GPIO18 (EN keeps GPIO15).
  #define D_LED 18
  #define D_STAND 16                // kickstand servo signal
  #define D_FRONT_STAND 17          // front kickstand servo signal
  #define D_DC_L_IN1 4
  #define D_DC_L_IN2 5
  #define D_DC_R_IN1 6
  #define D_DC_R_IN2 7
  #define D_ENC_LA -1
  #define D_ENC_LB -1
  #define D_ENC_RA -1
  #define D_ENC_RB -1
#elif defined(CONFIG_IDF_TARGET_ESP32) || defined(ARDUINO_ARCH_ESP32)
  #define FLAMY_BOARD_ID 0          // fwp1::BOARD_ESP32 (DevKit V1, WROOM-32)
  #define FLAMY_BOARD_NAME "ESP32"
  #define FLAMY_HAS_BLE 1
  #define FLAMY_HAS_PCNT 1
  #define FLAMY_LED_IS_RGB 0
  #define D_SDA 21
  #define D_SCL 22
  #define D_STEP_L 25
  #define D_DIR_L 26
  #define D_STEP_R 32
  #define D_DIR_R 33
  #define D_EN 27
  #define D_VBAT 34                 // ADC1_CH6, input-only: fine for sensing
  #define D_LED 2                   // on-board blue LED (strapping pin, OK as output)
  #define D_DC_L_IN1 25
  #define D_DC_L_IN2 26
  #define D_DC_R_IN1 32
  #define D_DC_R_IN2 33
  #define D_ENC_LA 18
  #define D_ENC_LB 19
  #define D_ENC_RA 16               // WROOM only: on WROVER modules 16/17 are PSRAM
  #define D_ENC_RB 17
  #define D_STAND 13                // kickstand servo signal (LEDC 50 Hz), robot.yaml stand_servo.pins
  #define D_FRONT_STAND 23          // front kickstand servo signal
  #define D_NECK_PAN 14             // neck servos (MG90S), LEDC 50 Hz. 12 is a boot strapping pin: not used
  #define D_NECK_TILT 4
#else
  #error "Unsupported target: build with one of the PlatformIO envs in platformio.ini"
#endif

#ifndef PIN_SDA
#define PIN_SDA D_SDA
#endif
#ifndef PIN_SCL
#define PIN_SCL D_SCL
#endif
#ifndef PIN_STEP_L
#define PIN_STEP_L D_STEP_L
#endif
#ifndef PIN_DIR_L
#define PIN_DIR_L D_DIR_L
#endif
#ifndef PIN_STEP_R
#define PIN_STEP_R D_STEP_R
#endif
#ifndef PIN_DIR_R
#define PIN_DIR_R D_DIR_R
#endif
#ifndef PIN_EN
#define PIN_EN D_EN
#endif
#ifndef PIN_VBAT
#define PIN_VBAT D_VBAT
#endif
#ifndef PIN_LED
#define PIN_LED D_LED
#endif
#ifndef PIN_DC_L_IN1
#define PIN_DC_L_IN1 D_DC_L_IN1
#endif
#ifndef PIN_DC_L_IN2
#define PIN_DC_L_IN2 D_DC_L_IN2
#endif
#ifndef PIN_DC_R_IN1
#define PIN_DC_R_IN1 D_DC_R_IN1
#endif
#ifndef PIN_DC_R_IN2
#define PIN_DC_R_IN2 D_DC_R_IN2
#endif
#ifndef PIN_ENC_LA
#define PIN_ENC_LA D_ENC_LA
#endif
#ifndef PIN_ENC_LB
#define PIN_ENC_LB D_ENC_LB
#endif
#ifndef PIN_ENC_RA
#define PIN_ENC_RA D_ENC_RA
#endif
#ifndef PIN_ENC_RB
#define PIN_ENC_RB D_ENC_RB
#endif
#ifndef PIN_STAND
#define PIN_STAND D_STAND  // -1 = no kickstand fitted
#endif
#ifndef PIN_FRONT_STAND
#define PIN_FRONT_STAND D_FRONT_STAND  // -1 = no front kickstand fitted
#endif
#ifndef D_NECK_PAN
#define D_NECK_PAN -1   // boards without spare LEDC pins: no neck servos
#define D_NECK_TILT -1
#endif
#ifndef PIN_NECK_PAN
#define PIN_NECK_PAN D_NECK_PAN    // -1 = no neck servo fitted
#endif
#ifndef PIN_NECK_TILT
#define PIN_NECK_TILT D_NECK_TILT
#endif

// ------------------------------------------------------------------ compile-time checks
namespace board_check {

#if defined(FLAMY_MOTOR_DC)
constexpr int kOutPins[] = {PIN_DC_L_IN1, PIN_DC_L_IN2, PIN_DC_R_IN1, PIN_DC_R_IN2, PIN_EN, PIN_LED, PIN_STAND,
                            PIN_FRONT_STAND, PIN_NECK_PAN, PIN_NECK_TILT};
constexpr int kAllPins[] = {PIN_SDA,    PIN_SCL,    PIN_DC_L_IN1, PIN_DC_L_IN2, PIN_DC_R_IN1,
                            PIN_DC_R_IN2, PIN_EN,   PIN_VBAT,     PIN_LED,      PIN_ENC_LA,
                            PIN_ENC_LB, PIN_ENC_RA, PIN_ENC_RB, PIN_STAND, PIN_FRONT_STAND, PIN_NECK_PAN, PIN_NECK_TILT};
#else
constexpr int kOutPins[] = {PIN_STEP_L, PIN_DIR_L, PIN_STEP_R, PIN_DIR_R, PIN_EN, PIN_LED, PIN_STAND, PIN_FRONT_STAND,
                            PIN_NECK_PAN, PIN_NECK_TILT};
constexpr int kAllPins[] = {PIN_SDA, PIN_SCL, PIN_STEP_L, PIN_DIR_L, PIN_STEP_R,
                            PIN_DIR_R, PIN_EN, PIN_VBAT, PIN_LED, PIN_STAND, PIN_FRONT_STAND, PIN_NECK_PAN, PIN_NECK_TILT};
#endif
constexpr int kN = sizeof(kAllPins) / sizeof(kAllPins[0]);
constexpr int kNOut = sizeof(kOutPins) / sizeof(kOutPins[0]);

constexpr bool no_duplicates(int i = 0, int j = 1) {
  return i >= kN - 1 ? true
         : j >= kN   ? no_duplicates(i + 1, i + 2)
         : (kAllPins[i] >= 0 && kAllPins[i] == kAllPins[j]) ? false
                                                            : no_duplicates(i, j + 1);
}

// Pins that must never be used: flash/PSRAM, USB, input-only (for outputs).
constexpr bool forbidden(int p) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  return (p >= 26 && p <= 32) ||  // SPI flash
         (p >= 33 && p <= 37) ||  // octal PSRAM on N16R8 (and N8R8)
         p == 19 || p == 20 ||    // USB D-/D+
         p > 48;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  return (p >= 11 && p <= 17) || p == 18 || p == 19 || p > 21;  // flash, USB
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
  return (p >= 26 && p <= 32) || p == 19 || p == 20 || p > 46;
#else
  return (p >= 6 && p <= 11) || p == 20 || p == 24 || (p >= 28 && p <= 31) || p > 39;
#endif
}

constexpr bool output_capable(int p) {
#if defined(CONFIG_IDF_TARGET_ESP32S2)
  return p != 46;
#elif defined(CONFIG_IDF_TARGET_ESP32S3) || defined(CONFIG_IDF_TARGET_ESP32C3)
  return p >= 0 || p < 0;  // every GPIO can drive an output
#else
  return !(p >= 34 && p <= 39);  // ESP32 classic: 34..39 are input-only
#endif
}

constexpr bool all_allowed(int i = 0) {
  return i >= kN ? true : ((kAllPins[i] < 0 || !forbidden(kAllPins[i])) && all_allowed(i + 1));
}
constexpr bool outputs_ok(int i = 0) {
  return i >= kNOut ? true
                    : ((kOutPins[i] < 0 || output_capable(kOutPins[i])) && outputs_ok(i + 1));
}

static_assert(no_duplicates(), "board_pins.h: two functions share one GPIO");
static_assert(all_allowed(), "board_pins.h: pin is flash/PSRAM/USB or does not exist on this target");
static_assert(outputs_ok(), "board_pins.h: an output is mapped to an input-only GPIO");
static_assert(PIN_SDA >= 0 && PIN_SCL >= 0 && PIN_EN >= 0, "I2C and EN pins are mandatory");

}  // namespace board_check
