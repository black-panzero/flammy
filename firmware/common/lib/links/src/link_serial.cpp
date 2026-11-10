// USB serial link: each FWP1 frame COBS-encoded and terminated by 0x00.
// Until a binary client sends a valid frame, human-readable log lines are
// printed instead (each followed by a 0x00 so a COBS host parser discards
// them as junk frames). Writes never block: a frame that does not fit the TX
// buffer is dropped.
#include "links.h"

#if defined(ARDUINO)

#include <Arduino.h>

#include "fwp1.h"

namespace {
fwp1::CobsReceiver g_rx;
uint32_t g_client_ms = 0;
bool g_client = false;
}  // namespace

namespace link_serial {

void begin(uint32_t baud) {
  Serial.setTxBufferSize(1024);  // must precede begin()
  Serial.begin(baud);
}

size_t poll(uint8_t* buf, size_t cap) {
  int budget = 512;  // bound the work per call
  while (budget-- > 0 && Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0) break;
    size_t n = g_rx.push((uint8_t)c);
    if (n > 0 && n <= cap) {
      memcpy(buf, g_rx.frame(), n);
      return n;
    }
  }
  return 0;
}

bool send(const uint8_t* frame, size_t n) {
  uint8_t enc[fwp1::MAX_COBS];
  size_t m = fwp1::cobs_encode(frame, n, enc, sizeof enc);
  if (m == 0) return false;
  if ((size_t)Serial.availableForWrite() < m) return false;
  return Serial.write(enc, m) == m;
}

bool client_active(uint32_t now) {
  return g_client && (int32_t)(now - g_client_ms) < 5000;
}

void mark_client(uint32_t now) {
  g_client = true;
  g_client_ms = now;
}

void text(const char* line) {
  size_t n = strlen(line);
  if ((size_t)Serial.availableForWrite() < n + 2) return;
  Serial.write((const uint8_t*)line, n);
  const uint8_t tail[2] = {'\n', 0x00};
  Serial.write(tail, 2);
}

}  // namespace link_serial

#endif  // ARDUINO
