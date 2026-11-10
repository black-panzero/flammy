#include "params_nvs.h"

#if defined(ARDUINO)

#include <Arduino.h>
#include <Preferences.h>

namespace {
void ns(char* buf, size_t n, const char* prefix, const char* suffix) {
  snprintf(buf, n, "%s_%s", prefix, suffix);  // NVS namespace names are <= 15 chars
}
void key(char* buf, uint8_t id) { snprintf(buf, 6, "p%u", (unsigned)id); }
}  // namespace

namespace params_nvs {

int load(const char* prefix, params_core::Store& s) {
  char n[16];
  ns(n, sizeof n, prefix, "p");
  Preferences p;
  if (!p.begin(n, true)) return 0;  // namespace absent on first boot
  int loaded = 0;
  if (p.getUChar("ver", 0) == SCHEMA) {
    char k[6];
    for (uint8_t i = 0; i < s.count(); ++i) {
      const params_core::Def& d = s.def(i);
      key(k, d.id);
      if (p.isKey(k)) {
        s.set(d.id, p.getFloat(k, d.def));
        ++loaded;
      }
    }
  }
  p.end();
  return loaded;
}

bool save(const char* prefix, const params_core::Store& s) {
  char n[16];
  ns(n, sizeof n, prefix, "p");
  Preferences p;
  if (!p.begin(n, false)) return false;
  bool ok = true;
  char k[6];
  for (uint8_t i = 0; i < s.count(); ++i) {
    const params_core::Def& d = s.def(i);
    key(k, d.id);
    ok &= p.putFloat(k, s.get(d.id)) == sizeof(float);
  }
  ok &= p.putUChar("ver", SCHEMA) == 1;
  p.end();
  return ok;
}

void erase(const char* prefix) {
  char n[16];
  ns(n, sizeof n, prefix, "p");
  Preferences p;
  if (p.begin(n, false)) {
    p.clear();
    p.end();
  }
}

bool wifi_load(const char* prefix, char* ssid, size_t ssid_cap, char* pass, size_t pass_cap) {
  char n[16];
  ns(n, sizeof n, prefix, "wifi");
  Preferences p;
  if (!p.begin(n, true)) return false;
  if (p.getString("ssid", ssid, ssid_cap) == 0) ssid[0] = 0;
  if (p.getString("pass", pass, pass_cap) == 0) pass[0] = 0;
  p.end();
  return ssid[0] != 0;
}

bool wifi_save(const char* prefix, const char* ssid, const char* pass) {
  char n[16];
  ns(n, sizeof n, prefix, "wifi");
  Preferences p;
  if (!p.begin(n, false)) return false;
  bool ok = p.putString("ssid", ssid) > 0;
  p.putString("pass", pass);  // may be empty (open network)
  p.end();
  return ok;
}

}  // namespace params_nvs

#endif  // ARDUINO
