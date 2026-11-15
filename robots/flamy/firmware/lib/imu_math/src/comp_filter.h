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

// --- Mounting learned from gravity ("Set upright here"), for an IMU fitted in ANY orientation.
// R is the sensor -> body rotation, row-major: body = R * sensor; its rows are the body x (forward), y (left)
// and z (up) axes written in the sensor frame. A still accelerometer reads +1 g along body z.
inline void frame_from_orient(int orient, float R[9]) {
  const float e[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int c = 0; c < 3; ++c) {
    float b[3];
    remap(orient, e[c], b);
    for (int r = 0; r < 3; ++r) R[3 * r + c] = b[r];
  }
}

inline void frame_apply(const float R[9], const float s[3], float b[3]) {
  for (int r = 0; r < 3; ++r) b[r] = R[3 * r] * s[0] + R[3 * r + 1] * s[1] + R[3 * r + 2] * s[2];
}

inline bool frame_norm3(float v[3]) {
  const float n = sqrtf(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
  if (n < 1e-3f) return false;
  for (int i = 0; i < 3; ++i) v[i] /= n;
  return true;
}

// Build y = z × x and store the rows. x must be unit and perpendicular to z.
inline void frame_store(const float x[3], const float z[3], float R[9]) {
  const float y[3] = {z[1] * x[2] - z[2] * x[1], z[2] * x[0] - z[0] * x[2], z[0] * x[1] - z[1] * x[0]};
  for (int i = 0; i < 3; ++i) { R[i] = x[i]; R[3 + i] = y[i]; R[6 + i] = z[i]; }
}

// "This pose is upright": `acc` = the still accelerometer reading (sensor frame). The new up axis is its
// direction; forward keeps the old forward as far as it can (its part perpendicular to the new up), or the
// old up axis when the old forward now points along gravity. False if `acc` is not about 1 g.
inline bool frame_set_up(const float acc[3], float R[9]) {
  const float n = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
  if (n < 0.7f || n > 1.3f) return false;
  float z[3] = {acc[0] / n, acc[1] / n, acc[2] / n};
  for (int pick = 0; pick < 3; ++pick) {  // old x, then old z, then old y
    const float* h = pick == 0 ? &R[0] : (pick == 1 ? &R[6] : &R[3]);
    const float d = h[0] * z[0] + h[1] * z[1] + h[2] * z[2];
    float x[3] = {h[0] - d * z[0], h[1] - d * z[1], h[2] - d * z[2]};
    if (sqrtf(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]) < 0.3f) continue;
    frame_norm3(x);
    frame_store(x, z, R);
    return true;
  }
  return false;
}

// "Now it leans forward": `acc` read while the robot is tilted forward by at least `min_deg` from the
// upright pose. Leaning forward moves the reading towards -x, which fixes the forward axis (up is kept).
inline bool frame_set_forward(const float acc[3], float R[9], float min_deg = 8.0f) {
  float a[3] = {acc[0], acc[1], acc[2]};
  if (!frame_norm3(a)) return false;
  const float* z = &R[6];
  const float d = a[0] * z[0] + a[1] * z[1] + a[2] * z[2];
  float x[3] = {-(a[0] - d * z[0]), -(a[1] - d * z[1]), -(a[2] - d * z[2])};
  const float s = sqrtf(x[0] * x[0] + x[1] * x[1] + x[2] * x[2]);  // sin(lean)
  if (s < sinf(min_deg / RAD2DEG)) return false;
  frame_norm3(x);
  const float zz[3] = {z[0], z[1], z[2]};
  frame_store(x, zz, R);
  return true;
}

}  // namespace imu_math
