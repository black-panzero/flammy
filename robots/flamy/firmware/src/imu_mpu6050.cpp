#include "imu_mpu6050.h"

#include <Preferences.h>
#include <Wire.h>

namespace {
constexpr uint8_t REG_SMPLRT_DIV = 0x19;
constexpr uint8_t REG_CONFIG = 0x1A;
constexpr uint8_t REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t REG_INT_ENABLE = 0x38;
constexpr uint8_t REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t REG_USER_CTRL = 0x6A;
constexpr uint8_t REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t REG_PWR_MGMT_2 = 0x6C;
constexpr uint8_t REG_WHO_AM_I = 0x75;

inline int16_t be16(const uint8_t* p) { return (int16_t)((p[0] << 8) | p[1]); }
}  // namespace

bool Mpu6050::write_reg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission(true) == 0;
}

bool Mpu6050::read_regs(uint8_t reg, uint8_t* buf, size_t n) {
  Wire.beginTransmission(addr_);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;  // repeated start
  size_t got = Wire.requestFrom(addr_, (size_t)n, true);
  if (got != n) {
    while (Wire.available()) Wire.read();
    return false;
  }
  for (size_t i = 0; i < n; ++i) buf[i] = (uint8_t)Wire.read();
  return true;
}

bool Mpu6050::begin(int sda, int scl, uint8_t addr, uint32_t i2c_hz) {
  addr_ = addr;
  ok_ = false;
  if (!Wire.begin(sda, scl, i2c_hz)) return false;
  Wire.setTimeOut(5);  // ms: never block the control loop for long

  if (!read_regs(REG_WHO_AM_I, &who_, 1)) return false;
  // Genuine MPU-6050 answers 0x68. Common clones/variants: 0x70 (MPU-6500
  // family), 0x72, 0x98. Register map below is compatible for these.
  if (who_ != 0x68 && who_ != 0x70 && who_ != 0x72 && who_ != 0x98) return false;

  if (!write_reg(REG_PWR_MGMT_1, 0x80)) return false;  // device reset
  delay(100);
  if (!write_reg(REG_PWR_MGMT_1, 0x01)) return false;  // wake, PLL with X gyro
  delay(10);
  bool w = true;
  w &= write_reg(REG_PWR_MGMT_2, 0x00);    // all axes on
  w &= write_reg(REG_CONFIG, 0x03);        // DLPF_CFG=3: accel 44 Hz, gyro 42 Hz, Fs 1 kHz
  w &= write_reg(REG_SMPLRT_DIV, 0x00);    // 1 kHz / (1 + 0) = 1 kHz
  w &= write_reg(REG_GYRO_CONFIG, 0x08);   // FS_SEL=1: ±500 dps (65.5 LSB/dps)
  w &= write_reg(REG_ACCEL_CONFIG, 0x08);  // AFS_SEL=1: ±4 g (8192 LSB/g)
  w &= write_reg(REG_INT_ENABLE, 0x00);    // polled, INT unused
  w &= write_reg(REG_USER_CTRL, 0x00);     // no FIFO, no aux master
  if (!w) return false;
  delay(50);  // let the DLPF settle
  imu_math::Body b;
  ok_ = read(&b);
  return ok_;
}

bool Mpu6050::read(imu_math::Body* out) {
  uint8_t buf[14];
  if (!read_regs(REG_ACCEL_XOUT_H, buf, sizeof buf)) return false;
  // All-0xFF / all-0x00 bursts mean a dead bus or a reset sensor.
  bool all_ff = true, all_00 = true;
  for (uint8_t b : buf) { all_ff &= (b == 0xFF); all_00 &= (b == 0x00); }
  if (all_ff || all_00) return false;
  const float sa[3] = {be16(buf + 0) / ACC_LSB_PER_G, be16(buf + 2) / ACC_LSB_PER_G,
                       be16(buf + 4) / ACC_LSB_PER_G};
  // buf[6..7] = temperature (unused)
  const float sg[3] = {be16(buf + 8) / GYRO_LSB_PER_DPS - bias_[0],
                       be16(buf + 10) / GYRO_LSB_PER_DPS - bias_[1],
                       be16(buf + 12) / GYRO_LSB_PER_DPS - bias_[2]};
  float a[3], g[3];
  for (int i = 0; i < 3; ++i) raw_a_[i] = sa[i];
  imu_math::frame_apply(R_, sa, a);
  for (int i = 0; i < 3; ++i) a[i] *= ascale_;
  imu_math::frame_apply(R_, sg, g);
  out->ax = a[0]; out->ay = a[1]; out->az = a[2];
  out->gx = g[0]; out->gy = g[1]; out->gz = g[2];
  return true;
}

bool Mpu6050::read_raw_gyro(float g[3]) {
  uint8_t buf[6];
  if (!read_regs(0x43, buf, sizeof buf)) return false;  // GYRO_XOUT_H
  for (int i = 0; i < 3; ++i) g[i] = be16(buf + 2 * i) / GYRO_LSB_PER_DPS;
  return true;
}

bool GyroCalibrator::add(const float g[3]) {
  if (done_) return true;
  if (n_ == 0) {
    for (int i = 0; i < 3; ++i) ref_[i] = g[i];
  } else {
    for (int i = 0; i < 3; ++i) {
      if (fabsf(g[i] - ref_[i]) > MAX_RATE_DPS) {  // moved: restart
        n_ = 0;
        for (int k = 0; k < 3; ++k) sum_[k] = 0;
        if (++restarts_ > MAX_RESTARTS) { done_ = failed_ = true; }
        return done_;
      }
    }
  }
  for (int i = 0; i < 3; ++i) sum_[i] += g[i];
  if (++n_ >= SAMPLES) done_ = true;
  return done_;
}

// NVS namespace "flamy_imu": gx, gy, gz (sensor-frame deg/s), "ok" flag.
bool imu_bias_load(float b[3]) {
  Preferences p;
  if (!p.begin("flamy_imu", true)) return false;
  bool ok = p.getBool("ok", false);
  if (ok) {
    b[0] = p.getFloat("gx", 0.0f);
    b[1] = p.getFloat("gy", 0.0f);
    b[2] = p.getFloat("gz", 0.0f);
  }
  p.end();
  return ok;
}

bool imu_bias_save(const float b[3]) {
  Preferences p;
  if (!p.begin("flamy_imu", false)) return false;
  bool ok = p.putFloat("gx", b[0]) == 4 && p.putFloat("gy", b[1]) == 4 &&
            p.putFloat("gz", b[2]) == 4;
  p.putBool("ok", ok);
  p.end();
  return ok;
}

bool imu_frame_load(float R[9], float* accel_scale) {
  Preferences p;
  if (!p.begin("flamy_imu", true)) return false;
  const bool ok = p.getBytesLength("frame") == 9 * sizeof(float) &&
                  p.getBytes("frame", R, 9 * sizeof(float)) == 9 * sizeof(float);
  *accel_scale = p.getFloat("ascale", 1.0f);
  p.end();
  return ok;
}

bool imu_frame_save(const float R[9], float accel_scale) {
  Preferences p;
  if (!p.begin("flamy_imu", false)) return false;
  const bool ok = p.putBytes("frame", R, 9 * sizeof(float)) == 9 * sizeof(float);
  p.putFloat("ascale", accel_scale);
  p.end();
  return ok;
}
