// Register-level MPU-6050 driver (no library). Wake, PLL clock, ±500 dps,
// ±4 g, DLPF 42 Hz, 1 kHz sample rate, 14-byte burst read, gyro bias
// calibration (persisted to NVS by imu_bias_save / imu_bias_load).
// The driver (.cpp) is ESP32/Arduino only; comp_filter.h is pure C++.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "comp_filter.h"

class Mpu6050 {
 public:
  bool begin(int sda, int scl, uint8_t addr = 0x68, uint32_t i2c_hz = 400000);
  // Burst-read and convert to body frame (orientation remap, bias removed).
  bool read(imu_math::Body* out);
  // Raw sensor-frame gyro in deg/s (no bias, no remap) for calibration.
  bool read_raw_gyro(float g[3]);
  uint8_t who_am_i() const { return who_; }
  bool ok() const { return ok_; }

  void set_bias(const float b[3]) { for (int i = 0; i < 3; ++i) bias_[i] = b[i]; }
  void get_bias(float b[3]) const { for (int i = 0; i < 3; ++i) b[i] = bias_[i]; }
  void set_orientation(int o) { orient_ = o; }

  static constexpr float ACC_LSB_PER_G = 8192.0f;   // ±4 g
  static constexpr float GYRO_LSB_PER_DPS = 65.5f;  // ±500 dps

 private:
  bool write_reg(uint8_t reg, uint8_t val);
  bool read_regs(uint8_t reg, uint8_t* buf, size_t n);
  uint8_t addr_ = 0x68;
  uint8_t who_ = 0;
  bool ok_ = false;
  int orient_ = 0;
  float bias_[3] = {0, 0, 0};
};

// Incremental gyro-bias calibration run from the 200 Hz control loop (no
// blocking). Collects N samples; restarts if the robot moves.
class GyroCalibrator {
 public:
  static constexpr int SAMPLES = 400;            // 2 s at 200 Hz
  static constexpr float MAX_RATE_DPS = 3.0f;    // |g - first| above this = moving
  static constexpr int MAX_RESTARTS = 5;
  void start() { n_ = 0; restarts_ = 0; for (int i = 0; i < 3; ++i) sum_[i] = 0; done_ = failed_ = false; }
  // Returns true when finished (check failed()).
  bool add(const float g[3]);
  bool failed() const { return failed_; }
  void result(float b[3]) const { for (int i = 0; i < 3; ++i) b[i] = n_ ? (float)(sum_[i] / n_) : 0.0f; }

 private:
  double sum_[3] = {0, 0, 0};
  float ref_[3] = {0, 0, 0};
  int n_ = 0, restarts_ = 0;
  bool done_ = false, failed_ = false;
};

// NVS namespace "<prefix>_imu" (Flamy: "flamy_imu"): gx, gy, gz sensor-frame deg/s.
bool imu_bias_load(const char* prefix, float b[3]);
bool imu_bias_save(const char* prefix, const float b[3]);
