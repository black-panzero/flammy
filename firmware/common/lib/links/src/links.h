// Transport links shared by every robot (firmware/common/lib/links). All FWP1
// frame handling happens in the comms task (comms.h): BLE writes arrive in the
// NimBLE host task and are queued; UDP and serial are polled. Replies go back
// on the link (and UDP peer) the request came from. ESP32/Arduino only.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "board_pins_common.h"  // PX_BLE

namespace links {

constexpr int UDP_MAX_SUBSCRIBERS = 3;
constexpr uint32_t UDP_SUBSCRIBER_TIMEOUT_MS = 5000;
constexpr uint32_t WIFI_JOIN_TIMEOUT_MS = 20000;
constexpr uint16_t BLE_MTU = 247;
constexpr size_t LOG_TEXT_MAX = 120;  // keeps LOG frames <= 129 B (fits a 185 B iOS MTU)

// Per-robot link settings (PROTOCOL.md "Transports").
struct Config {
  const char* name = "Robot";          // BLE name / soft-AP SSID / mDNS TXT, e.g. "Flamy-A1B2"
  const char* nvs_prefix = "robot";    // NVS namespace prefix: "<prefix>_wifi"
  const char* ap_password = "perceptx";
  const char* mdns_host = "robot";     // <host>.local
  const char* mdns_service = "robot";  // _<service>._udp
  uint16_t udp_port = 4210;
  uint32_t serial_baud = 115200;
};

}  // namespace links

enum LinkId : uint8_t { LINK_SERIAL = 0, LINK_BLE = 1, LINK_UDP = 2 };

// Where a reply goes: the link plus, for UDP, the peer slot.
struct ReplyTo {
  LinkId link;
  uint8_t peer;  // UDP peer slot (0..UDP_MAX_SUBSCRIBERS), else 0
};

// Non-blocking logging from any task (drops when the queue is full). Defined in comms.cpp.
void log_post(uint8_t level, const char* fmt, ...) __attribute__((format(printf, 2, 3)));

// --- BLE (NimBLE-Arduino 2.x, Nordic-UART-style service per PROTOCOL.md).
// Compiled to stubs when PX_BLE is 0 (ESP32-S2, -DPX_NO_BLE).
namespace link_ble {
bool begin(const char* name);
bool connected();   // a central is connected AND subscribed to TX
uint16_t mtu();     // negotiated ATT MTU (23 until exchanged)
bool send(const uint8_t* frame, size_t n);
// Pop one received frame (raw bytes). Returns length, 0 if none.
size_t poll(uint8_t* buf, size_t cap);
}  // namespace link_ble

// --- Wi-Fi + UDP (STA from NVS, soft-AP fallback, mDNS)
namespace link_udp {
void begin(const links::Config& cfg);
void loop(uint32_t now_ms);  // Wi-Fi state machine
// Poll one datagram. Returns length, 0 if none; *peer = slot of the sender.
size_t poll(uint8_t* buf, size_t cap, uint8_t* peer, uint32_t now_ms);
// Register the sender in `peer` as a telemetry subscriber (HELLO / HEARTBEAT).
// Returns the (possibly new) slot to use for replies to that sender.
uint8_t subscribe(uint8_t peer, uint32_t now_ms);
bool send_to(uint8_t peer, const uint8_t* frame, size_t n);
// Send to all live subscribers. Returns number sent.
int broadcast(const uint8_t* frame, size_t n, uint32_t now_ms);
bool has_subscribers(uint32_t now_ms);
// New credentials (already stored in NVS): reconnect as STA.
void reconfigure(const char* ssid, const char* pass);
const char* status_text();  // for logs: "STA 192.168.1.23" / "AP 192.168.4.1"
bool ready();
}  // namespace link_udp

// --- USB serial, COBS framed, 0x00 delimited
namespace link_serial {
void begin(uint32_t baud);
size_t poll(uint8_t* buf, size_t cap);  // one decoded frame or 0
bool send(const uint8_t* frame, size_t n);
// Binary client present (sent a valid frame within 5 s): text logs off.
bool client_active(uint32_t now_ms);
void mark_client(uint32_t now_ms);
// Human-readable log line when no binary client is attached.
void text(const char* line);
}  // namespace link_serial
