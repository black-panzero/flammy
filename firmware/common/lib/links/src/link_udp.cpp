// Wi-Fi + UDP link (shared by every robot; names / port / password from links::Config).
//  - STA with credentials from NVS (WIFI_SET). No credentials, or no IP after
//    20 s -> soft-AP "<name>" / ap_password at 192.168.4.1.
//  - UDP port (4210): one FWP1 frame per datagram. HELLO/HEARTBEAT subscribe
//    the sender for telemetry (max 3, expire after 5 s silence). Clients
//    discover the robot by broadcasting HELLO to 255.255.255.255:4210; the INFO
//    reply goes back unicast to the sender.
//  - mDNS <mdns_host>.local, service _<mdns_service>._udp.
#include "links.h"

#if defined(ARDUINO)

#include <Arduino.h>
#include <ESPmDNS.h>
#include <WiFi.h>
#include <WiFiUdp.h>

#include "params_nvs.h"

using links::UDP_MAX_SUBSCRIBERS;
using links::UDP_SUBSCRIBER_TIMEOUT_MS;
using links::WIFI_JOIN_TIMEOUT_MS;

namespace {

enum class WifiState : uint8_t { OFF, JOINING, STA, AP };

struct Peer {
  IPAddress ip;
  uint16_t port = 0;
  uint32_t last_ms = 0;
  bool used = false;
  bool subscribed = false;
};

// Slots 0..UDP_MAX_SUBSCRIBERS-1 hold subscribers; the last slot is the
// transient "last sender" used for replies to non-subscribed peers.
constexpr int N_PEERS = UDP_MAX_SUBSCRIBERS + 1;
Peer g_peers[N_PEERS];
WiFiUDP g_udp;
WifiState g_state = WifiState::OFF;
uint32_t g_join_start = 0;
bool g_udp_open = false;
bool g_mdns = false;
char g_name[17];
char g_ssid[33];
char g_pass[65];
char g_status[40] = "Wi-Fi off";
links::Config g_cfg;

void open_services() {
  if (!g_udp_open) g_udp_open = g_udp.begin(g_cfg.udp_port);
  if (!g_mdns) {
    g_mdns = MDNS.begin(g_cfg.mdns_host);
    if (g_mdns) {
      MDNS.addService(g_cfg.mdns_service, "udp", g_cfg.udp_port);
      MDNS.addServiceTxt(g_cfg.mdns_service, "udp", "name", static_cast<const char*>(g_name));
    }
  }
}

void close_services() {
  if (g_udp_open) g_udp.stop();
  g_udp_open = false;
  if (g_mdns) MDNS.end();
  g_mdns = false;
  for (auto& p : g_peers) p = Peer();
}

void start_ap() {
  close_services();
  WiFi.disconnect(true);
  WiFi.mode(WIFI_AP);
  WiFi.softAP(g_name, g_cfg.ap_password);
  g_state = WifiState::AP;
  open_services();
  snprintf(g_status, sizeof g_status, "AP %s %s", g_name, WiFi.softAPIP().toString().c_str());
  log_post(1, "Wi-Fi soft-AP %s (pass %s) at %s", g_name, g_cfg.ap_password,
           WiFi.softAPIP().toString().c_str());
}

void start_sta() {
  close_services();
  WiFi.setHostname(g_name);  // must precede mode()/begin() on core 3.x
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);  // modem sleep adds 100+ ms latency spikes
  WiFi.begin(g_ssid, g_pass);
  g_state = WifiState::JOINING;
  g_join_start = millis();
  snprintf(g_status, sizeof g_status, "joining %s", g_ssid);
  log_post(1, "Wi-Fi joining '%s'", g_ssid);
}

int find_peer(const IPAddress& ip, uint16_t port) {
  for (int i = 0; i < N_PEERS; ++i)
    if (g_peers[i].used && g_peers[i].ip == ip && g_peers[i].port == port) return i;
  return -1;
}

bool live(const Peer& p, uint32_t now) {
  return p.used && p.subscribed && (int32_t)(now - p.last_ms) < (int32_t)UDP_SUBSCRIBER_TIMEOUT_MS;
}

}  // namespace

namespace link_udp {

void begin(const links::Config& cfg) {
  g_cfg = cfg;
  strncpy(g_name, cfg.name, sizeof g_name - 1);
  g_name[sizeof g_name - 1] = 0;
  WiFi.persistent(false);  // we store credentials ourselves (NVS "<prefix>_wifi")
  if (params_nvs::wifi_load(cfg.nvs_prefix, g_ssid, sizeof g_ssid, g_pass, sizeof g_pass)) start_sta();
  else start_ap();
}

void loop(uint32_t now) {
  switch (g_state) {
    case WifiState::JOINING:
      if (WiFi.status() == WL_CONNECTED) {
        g_state = WifiState::STA;
        open_services();
        snprintf(g_status, sizeof g_status, "STA %s", WiFi.localIP().toString().c_str());
        log_post(1, "Wi-Fi connected: %s (%s.local), UDP %u", WiFi.localIP().toString().c_str(),
                 g_cfg.mdns_host, (unsigned)g_cfg.udp_port);
      } else if ((int32_t)(now - g_join_start) > (int32_t)WIFI_JOIN_TIMEOUT_MS) {
        log_post(2, "Wi-Fi join failed after %u s: falling back to soft-AP",
                 (unsigned)(WIFI_JOIN_TIMEOUT_MS / 1000));
        start_ap();
      }
      break;
    case WifiState::STA:
      if (WiFi.status() != WL_CONNECTED) {
        // Lost the AP: the core auto-reconnects; fall back to AP if it takes too long.
        log_post(2, "Wi-Fi lost, reconnecting");
        close_services();
        WiFi.reconnect();
        g_state = WifiState::JOINING;
        g_join_start = now;
      }
      break;
    default:
      break;
  }
}

size_t poll(uint8_t* buf, size_t cap, uint8_t* peer, uint32_t now) {
  if (!g_udp_open) return 0;
  int n = g_udp.parsePacket();
  if (n <= 0) return 0;
  if ((size_t)n > cap) {
    g_udp.clear();  // oversize: not FWP1, drop
    return 0;
  }
  int got = g_udp.read(buf, n);
  if (got <= 0) return 0;
  IPAddress ip = g_udp.remoteIP();
  uint16_t port = g_udp.remotePort();
  int slot = find_peer(ip, port);
  if (slot < 0) {
    slot = N_PEERS - 1;  // transient slot
    g_peers[slot] = Peer();
    g_peers[slot].ip = ip;
    g_peers[slot].port = port;
    g_peers[slot].used = true;
  }
  g_peers[slot].last_ms = now;
  *peer = (uint8_t)slot;
  return (size_t)got;
}

uint8_t subscribe(uint8_t peer, uint32_t now) {
  if (peer >= N_PEERS || !g_peers[peer].used) return peer;
  if (peer < UDP_MAX_SUBSCRIBERS) {  // already a subscriber slot
    g_peers[peer].subscribed = true;
    g_peers[peer].last_ms = now;
    return peer;
  }
  // Promote the transient sender into a free (or expired, or oldest) slot.
  int best = -1;
  uint32_t oldest = 0;
  for (int i = 0; i < UDP_MAX_SUBSCRIBERS; ++i) {
    if (!live(g_peers[i], now)) { best = i; break; }
    uint32_t age = now - g_peers[i].last_ms;
    if (best < 0 || age > oldest) { best = i; oldest = age; }
  }
  g_peers[best] = g_peers[peer];
  g_peers[best].subscribed = true;
  g_peers[best].last_ms = now;
  g_peers[peer].used = false;
  return (uint8_t)best;  // caller must use the new slot for replies
}

bool send_to(uint8_t peer, const uint8_t* frame, size_t n) {
  if (!g_udp_open || peer >= N_PEERS || !g_peers[peer].used) return false;
  if (!g_udp.beginPacket(g_peers[peer].ip, g_peers[peer].port)) return false;
  g_udp.write(frame, n);
  return g_udp.endPacket() == 1;
}

int broadcast(const uint8_t* frame, size_t n, uint32_t now) {
  int sent = 0;
  for (int i = 0; i < UDP_MAX_SUBSCRIBERS; ++i)
    if (live(g_peers[i], now) && send_to((uint8_t)i, frame, n)) ++sent;
  return sent;
}

bool has_subscribers(uint32_t now) {
  for (int i = 0; i < UDP_MAX_SUBSCRIBERS; ++i)
    if (live(g_peers[i], now)) return true;
  return false;
}

void reconfigure(const char* ssid, const char* pass) {
  strncpy(g_ssid, ssid, sizeof g_ssid - 1);
  g_ssid[sizeof g_ssid - 1] = 0;
  strncpy(g_pass, pass, sizeof g_pass - 1);
  g_pass[sizeof g_pass - 1] = 0;
  WiFi.disconnect(true);
  start_sta();
}

const char* status_text() { return g_status; }
bool ready() { return g_udp_open; }

}  // namespace link_udp

#endif  // ARDUINO
