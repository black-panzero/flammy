// Target identity and compile-time GPIO checks shared by every robot's
// board_pins.h. Header-only, no Arduino dependency (also used by the native
// pin-map syntax checks).
//
// A robot's board_pins.h lists its pins in two constexpr arrays and asserts:
//   constexpr int kAll[] = {PIN_SDA, PIN_SCL, ...};   // every used GPIO (-1 = none)
//   constexpr int kOut[] = {PIN_STBY, ...};           // GPIOs driven as outputs
//   static_assert(px_pins::no_duplicates(kAll), "...");
//   static_assert(px_pins::all_allowed(kAll), "...");
//   static_assert(px_pins::outputs_ok(kOut), "...");
#pragma once

#include <stddef.h>

// ------------------------------------------------------------------ target identity
// PX_BOARD_ID = fwp1::Board, PX_HAS_BLE = target has Bluetooth LE,
// PX_HAS_PCNT = pulse counter (quadrature encoders).
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  #define PX_BOARD_ID 2
  #define PX_BOARD_NAME "ESP32-S3"
  #define PX_HAS_BLE 1
  #define PX_HAS_PCNT 1
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  #define PX_BOARD_ID 3
  #define PX_BOARD_NAME "ESP32-C3"
  #define PX_HAS_BLE 1
  #define PX_HAS_PCNT 0
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
  #define PX_BOARD_ID 1
  #define PX_BOARD_NAME "ESP32-S2"
  #define PX_HAS_BLE 0
  #define PX_HAS_PCNT 1
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
  #define PX_BOARD_ID 4
  #define PX_BOARD_NAME "ESP32-C6"
  #define PX_HAS_BLE 1
  #define PX_HAS_PCNT 1
#elif defined(CONFIG_IDF_TARGET_ESP32) || defined(ARDUINO_ARCH_ESP32)
  #define PX_BOARD_ID 0
  #define PX_BOARD_NAME "ESP32"
  #define PX_HAS_BLE 1
  #define PX_HAS_PCNT 1
#else
  #define PX_BOARD_ID 255
  #define PX_BOARD_NAME "host"
  #define PX_HAS_BLE 0
  #define PX_HAS_PCNT 0
#endif

// BLE compiled in? -DPX_NO_BLE turns it off on any target.
#if defined(PX_NO_BLE)
  #define PX_BLE 0
#else
  #define PX_BLE PX_HAS_BLE
#endif

namespace px_pins {

// Pins that must never be used: flash / PSRAM, USB, non-existent.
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

// Strapping pins (usable with care; robots should avoid them for outputs that
// must be low/high at boot).
constexpr bool strapping(int p) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
  return p == 0 || p == 3 || p == 45 || p == 46;
#elif defined(CONFIG_IDF_TARGET_ESP32C3)
  return p == 2 || p == 8 || p == 9;
#elif defined(CONFIG_IDF_TARGET_ESP32S2)
  return p == 0 || p == 45 || p == 46;
#else
  return p == 0 || p == 2 || p == 5 || p == 12 || p == 15;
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

template <size_t N>
constexpr bool no_duplicates(const int (&a)[N], size_t i = 0, size_t j = 1) {
  return i + 1 >= N ? true
         : j >= N   ? no_duplicates(a, i + 1, i + 2)
         : (a[i] >= 0 && a[i] == a[j]) ? false
                                       : no_duplicates(a, i, j + 1);
}

template <size_t N>
constexpr bool all_allowed(const int (&a)[N], size_t i = 0) {
  return i >= N ? true : ((a[i] < 0 || !forbidden(a[i])) && all_allowed(a, i + 1));
}

template <size_t N>
constexpr bool outputs_ok(const int (&a)[N], size_t i = 0) {
  return i >= N ? true : ((a[i] < 0 || output_capable(a[i])) && outputs_ok(a, i + 1));
}

template <size_t N>
constexpr bool no_strapping(const int (&a)[N], size_t i = 0) {
  return i >= N ? true : ((a[i] < 0 || !strapping(a[i])) && no_strapping(a, i + 1));
}

}  // namespace px_pins
