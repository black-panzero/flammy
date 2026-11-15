// NVS persistence for the parameter table (Arduino Preferences).
// Namespace "flamy_p", keys "p1".."p25" (float), "ver" (u8 schema version).
#pragma once

#include "param_table.h"

// Load stored values (clamped) over the defaults. Returns number loaded.
int params_load(params::Store& s);
// Persist all values. Flash writes stall both cores for a few ms: the caller
// refuses this while balancing.
bool params_save(const params::Store& s);
// Wipe stored params (back to defaults on next boot).
void params_erase();

// Wi-Fi credentials, namespace "flamy_wifi".
bool wifi_creds_load(char* ssid, size_t ssid_cap, char* pass, size_t pass_cap);
bool wifi_creds_save(const char* ssid, const char* pass);
bool wifi_creds_clear();  // forget the network: next boot (and now) soft-AP
