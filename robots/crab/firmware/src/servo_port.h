// sts::Port on the ESP32-S3 UART1 (GPIO 17 TX / 18 RX, 1 Mbaud) to the half-duplex bus servo
// adapter. The adapter does the direction switching; with CRAB_SERVO_ECHO the echoed TX bytes
// are dropped after each write.
#pragma once

#include "sts3215.h"

class UartServoPort : public sts::Port {
 public:
  bool begin(int rx_pin, int tx_pin, uint32_t baud);
  void write(const uint8_t* p, size_t n) override;
  int read_byte(uint32_t timeout_us) override;
  void flush_rx() override;
};
