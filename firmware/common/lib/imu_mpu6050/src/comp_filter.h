// Modified complementary filter (Eric Wang's reference deck): the accelerometer
// weight is scaled down when |a| deviates from 1 g, so linear accelerations
// (bumps, wheel kicks) do not corrupt the pitch estimate.
//
// Body frame: x forward, y left, z up (right-handed). Pitch is the rotation
// about +y; leaning forward (top toward +x) is positive. With the IMU on the
// axle plane:
//   pitch_rate = +gyro_y
//   pitch_acc  = atan2(-acc_x, acc_z)
// Pure C++, header-only, no heap.
#pragma once

#include <math.h>

namespace imu_math {

constexpr float RAD2DEG = 57.29577951308232f;

struct Body {
  float ax, ay, az;  // g
  float gx, gy, gz;  // deg/s (bias removed)
};

// Accelerometer trust in [0,1]: 1 at exactly 1 g, falling linearly to 0 at
// |‖a‖ - 1 g| >= dev_max_g.
inline float accel_trust(float ax, float ay, float az, float dev_max_g = 0.5f) {
  const float n = sqrtf(ax * ax + ay * ay + az * az);
  float dev = fabsf(n - 1.0f);
  float w = 1.0f - dev / dev_max_g;
  if (w < 0.0f) w = 0.0f;
  if (w > 1.0f) w = 1.0f;
  return w;
}

inline float accel_pitch_deg(float ax, float az) { return atan2f(-ax, az) * RAD2DEG; }

// Angle difference wrapped to (-180, 180] (pitch stays valid lying down / upside down).
inline float wrap180(float d) {
  while (d > 180.0f) d -= 360.0f;
  while (d <= -180.0f) d += 360.0f;
  return d;
}

class ComplementaryFilter {
 public:
  // Initialise straight from the accelerometer (call once at start / after a
  // long gap).
  void reset(const Body& b) {
    pitch_ = accel_pitch_deg(b.ax, b.az);
    rate_ = b.gy;
    initialised_ = true;
  }

  // alpha = comp_alpha param (gyro weight), dt in seconds.
  float update(const Body& b, float alpha, float dt) {
    if (!initialised_) {
      reset(b);
      return pitch_;
    }
    rate_ = b.gy;
    const float gyro_pitch = pitch_ + rate_ * dt;
    const float acc_pitch = accel_pitch_deg(b.ax, b.az);
    trust_ = accel_trust(b.ax, b.ay, b.az);
    const float k = (1.0f - alpha) * trust_;
    pitch_ = wrap180(gyro_pitch + k * wrap180(acc_pitch - gyro_pitch));
    last_k_ = k;
    return pitch_;
  }

  float pitch_deg() const { return pitch_; }
  float pitch_rate_dps() const { return rate_; }
  float last_accel_weight() const { return last_k_; }
  float accel_trust_last() const { return trust_; }  // 0..1, IMU frame accel_trust
  bool initialised() const { return initialised_; }
  void invalidate() { initialised_ = false; }

 private:
  float pitch_ = 0.0f;
  float rate_ = 0.0f;
  float last_k_ = 0.0f;
  float trust_ = 0.0f;
  bool initialised_ = false;
};

// Pitch + roll complementary filter for robots that do not balance (rover,
// crab): RoverSim.TiltFilter. pitch + = nose down / top forward (FWP1 sign),
// roll + = right side down. accel in g, gyro deg/s (body frame).
class TiltFilter {
 public:
  void update(const Body& b, float alpha, float dt) {
    const float ap = atan2f(-b.ax, sqrtf(b.ay * b.ay + b.az * b.az)) * RAD2DEG;
    const float ar = atan2f(b.ay, b.az) * RAD2DEG;
    if (!ok_) {
      pitch_ = ap;
      roll_ = ar;
      ok_ = true;
      return;
    }
    trust_ = accel_trust(b.ax, b.ay, b.az);
    const float k = (1.0f - alpha) * trust_;
    pitch_ = (1.0f - k) * (pitch_ + b.gy * dt) + k * ap;
    roll_ = (1.0f - k) * (roll_ + b.gx * dt) + k * ar;
  }
  float pitch_deg() const { return pitch_; }
  float roll_deg() const { return roll_; }
  float accel_trust_last() const { return trust_; }
  bool initialised() const { return ok_; }
  void invalidate() { ok_ = false; }

 private:
  float pitch_ = 0.0f, roll_ = 0.0f, trust_ = 0.0f;
  bool ok_ = false;
};

// Roll from the accelerometer only (IMU frame roll field), deg.
inline float accel_roll_deg(float ay, float az) { return atan2f(ay, az) * RAD2DEG; }

// Sensor -> body axis remap. Orientation codes (all with chip z up):
//   0: sensor +x forward (robot.yaml default: x forward, z up)
//   1: sensor -x forward (chip rotated 180 deg about z)
//   2: sensor +y forward (chip rotated -90 deg about z)
//   3: sensor -y forward (chip rotated +90 deg about z)
inline void remap(int orient, const float s[3], float b[3]) {
  switch (orient) {
    default:
    case 0: b[0] = s[0];  b[1] = s[1];  b[2] = s[2]; break;
    case 1: b[0] = -s[0]; b[1] = -s[1]; b[2] = s[2]; break;
    case 2: b[0] = s[1];  b[1] = -s[0]; b[2] = s[2]; break;
    case 3: b[0] = -s[1]; b[1] = s[0];  b[2] = s[2]; break;
  }
}

}  // namespace imu_math
