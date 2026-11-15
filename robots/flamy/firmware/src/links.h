// Transport links. All FWP1 frame handling happens in the comms task (core 0):
// BLE writes arrive in the NimBLE host task and are queued; UDP and serial are
// polled. Replies go back on the link (and UDP peer) the request came from.
#pragma once

#include <stddef.h>
#include <stdint.h>

enum LinkId : uint8_t { LINK_SERIAL = 0, LINK_BLE = 1, LINK_UDP = 2 };

// Where a reply goes: the link plus, for UDP, the peer slot.
struct ReplyTo {
  LinkId link;
  uint8_t peer;  // UDP peer slot (0..UDP_MAX_SUBSCRIBERS), else 0
};

// --- BLE (NimBLE-Arduino 2.x, Nordic-UART-style service per PROTOCOL.md)
namespace link_ble {
bool begin(const char* name);
bool connected();   // a central is connected AND subscribed to TX
uint16_t mtu();     // negotiated ATT MTU (23 until exchanged)
bool send(const uint8_t* frame, size_t n);
// Pop one received frame (raw bytes). Returns length, 0 if none.
size_t poll(uint8_t* buf, size_t cap);
}  // namespace link_ble

// --- Wi-Fi + UDP 4210 (STA from NVS, soft-AP fallback, mDNS flamy.local)
namespace link_udp {
void begin(const char* name);
// Wi-Fi state machine. `motors_on`: no mode switch now (starting the soft-AP or a reconnect stalls the
// control loop for tens of ms); it happens once the motors are off.
void loop(uint32_t now_ms, bool motors_on = false);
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
// Credentials cleared: drop the STA and go to the soft-AP.
void forget();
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
