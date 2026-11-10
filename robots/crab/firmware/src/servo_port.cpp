#include "servo_port.h"

#include <Arduino.h>
#include <esp_timer.h>

#include "crab_config.h"

bool UartServoPort::begin(int rx_pin, int tx_pin, uint32_t baud) {
  Serial1.setRxBufferSize(512);  // a full 18-servo SYNC READ reply is 252 bytes
  Serial1.setTxBufferSize(256);  // one 152-byte SYNC WRITE
  Serial1.begin(baud, SERIAL_8N1, rx_pin, tx_pin);
  Serial1.setTimeout(2);
  return (bool)Serial1;
}

void UartServoPort::write(const uint8_t* p, size_t n) {
  Serial1.write(p, n);
  Serial1.flush();  // wait until the last stop bit left: the servo answers right after
#if CRAB_SERVO_ECHO
  const int64_t t_end = esp_timer_get_time() + 200 + (int64_t)n * 12;
  size_t got = 0;
  while (got < n && esp_timer_get_time() < t_end) {
    if (Serial1.available()) {
      Serial1.read();
      ++got;
    }
  }
#endif
}

int UartServoPort::read_byte(uint32_t timeout_us) {
  if (Serial1.available()) return Serial1.read();
  const int64_t t_end = esp_timer_get_time() + timeout_us;
  while (esp_timer_get_time() < t_end) {
    if (Serial1.available()) return Serial1.read();
  }
  return -1;
}

void UartServoPort::flush_rx() {
  while (Serial1.available()) Serial1.read();
}
