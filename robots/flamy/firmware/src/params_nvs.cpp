#include "params_nvs.h"

#include <Arduino.h>
#include <Preferences.h>

namespace {
constexpr const char* NS = "flamy_p";
constexpr uint8_t SCHEMA = 1;
void key(char* buf, uint8_t id) { snprintf(buf, 6, "p%u", (unsigned)id); }
}  // namespace

int params_load(params::Store& s) {
  Preferences p;
  if (!p.begin(NS, true)) return 0;  // namespace absent on first boot
  int n = 0;
  if (p.getUChar("ver", 0) == SCHEMA) {
    char k[6];
    for (uint8_t i = 0; i < params::COUNT; ++i) {
      const params::Def& d = params::TABLE[i];
      key(k, d.id);
      if (p.isKey(k)) {
        s.set(d.id, p.getFloat(k, params::default_of(d)));
        ++n;
      }
    }
  }
  p.end();
  return n;
}

bool params_save(const params::Store& s) {
  Preferences p;
  if (!p.begin(NS, false)) return false;
  bool ok = true;
  char k[6];
  for (uint8_t i = 0; i < params::COUNT; ++i) {
    const params::Def& d = params::TABLE[i];
    key(k, d.id);
    ok &= p.putFloat(k, s.get(d.id)) == sizeof(float);
  }
  ok &= p.putUChar("ver", SCHEMA) == 1;
  p.end();
  return ok;
}

void params_erase() {
  Preferences p;
  if (p.begin(NS, false)) {
    p.clear();
    p.end();
  }
}

bool wifi_creds_load(char* ssid, size_t ssid_cap, char* pass, size_t pass_cap) {
  Preferences p;
  if (!p.begin("flamy_wifi", true)) return false;
  size_t n = p.getString("ssid", ssid, ssid_cap);
  if (n == 0) ssid[0] = 0;
  if (p.getString("pass", pass, pass_cap) == 0) pass[0] = 0;
  p.end();
  return ssid[0] != 0;
}

bool wifi_creds_save(const char* ssid, const char* pass) {
  Preferences p;
  if (!p.begin("flamy_wifi", false)) return false;
  bool ok = p.putString("ssid", ssid) > 0;
  p.putString("pass", pass);  // may be empty (open network)
  p.end();
  return ok;
}

bool wifi_creds_clear() {
  Preferences p;
  if (!p.begin("flamy_wifi", false)) return false;
  const bool ok = p.clear();
  p.end();
  return ok;
}
