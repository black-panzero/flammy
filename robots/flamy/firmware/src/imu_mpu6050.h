// Register-level MPU-6050 driver (no library). Wake, PLL clock, ±500 dps,
// ±4 g, DLPF 42 Hz, 1 kHz sample rate, 14-byte burst read, gyro bias
// calibration (persisted to NVS by imu_bias_save / imu_bias_load).
#pragma once

#include <Arduino.h>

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
  // Mounting: sensor -> body rotation (imu_math frame_*). set_orientation() loads one of the fixed codes.
  void set_orientation(int o) { imu_math::frame_from_orient(o, R_); }
  void set_frame(const float R[9]) { for (int i = 0; i < 9; ++i) R_[i] = R[i]; }
  void get_frame(float R[9]) const { for (int i = 0; i < 9; ++i) R[i] = R_[i]; }
  void last_raw_accel(float a[3]) const { for (int i = 0; i < 3; ++i) a[i] = raw_a_[i]; }  // g, sensor frame
  // Accelerometer gain so a still robot reads 1 g (learned with the mounting; uncalibrated chips read 0.8-1.2).
  void set_accel_scale(float k) { if (k > 0.7f && k < 1.4f) ascale_ = k; }
  float accel_scale() const { return ascale_; }

  static constexpr float ACC_LSB_PER_G = 8192.0f;   // ±4 g
  static constexpr float GYRO_LSB_PER_DPS = 65.5f;  // ±500 dps

 private:
  bool write_reg(uint8_t reg, uint8_t val);
  bool read_regs(uint8_t reg, uint8_t* buf, size_t n);
  uint8_t addr_ = 0x68;
  uint8_t who_ = 0;
  bool ok_ = false;
  float R_[9] = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  float raw_a_[3] = {0, 0, 1};
  float ascale_ = 1.0f;
  float bias_[3] = {0, 0, 0};
};

// The learned mounting, NVS namespace "flamy_imu" key "frame".
bool imu_frame_load(float R[9], float* accel_scale);
bool imu_frame_save(const float R[9], float accel_scale);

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

bool imu_bias_load(float b[3]);
bool imu_bias_save(const float b[3]);
