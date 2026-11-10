// NVS persistence (Arduino Preferences) for a params_core::Store and the Wi-Fi
// credentials. Namespaces are per robot so robots never read each other's
// values: "<prefix>_p" (keys "p<id>" float, "ver" u8), "<prefix>_wifi"
// (ssid, pass). Flamy uses prefix "flamy" (its pre-common-core namespaces).
// ESP32 only (compiled out elsewhere).
#pragma once

#include <stddef.h>

#include "params_core.h"

namespace params_nvs {

constexpr unsigned char SCHEMA = 1;

// Load stored values (clamped) over the defaults. Returns number loaded.
int load(const char* prefix, params_core::Store& s);
// Persist all values. Flash writes stall both cores for a few ms: the caller
// refuses this while the motors run.
bool save(const char* prefix, const params_core::Store& s);
// Wipe stored params (back to defaults on next boot).
void erase(const char* prefix);

bool wifi_load(const char* prefix, char* ssid, size_t ssid_cap, char* pass, size_t pass_cap);
bool wifi_save(const char* prefix, const char* ssid, const char* pass);

}  // namespace params_nvs
