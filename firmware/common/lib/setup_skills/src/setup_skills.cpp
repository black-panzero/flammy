#include "setup_skills.h"

#include <math.h>
#include <stdarg.h>
#include <stdio.h>

namespace setup_skills {

bool LineQueue::push(uint8_t level, const char* fmt, ...) {
  if (count_ >= N) return false;
  Line& l = q_[tail_];
  l.level = level;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(l.text, sizeof l.text, fmt, ap);
  va_end(ap);
  tail_ = (tail_ + 1) % N;
  ++count_;
  return true;
}

bool LineQueue::pop(Line* out) {
  if (count_ == 0) return false;
  *out = q_[head_];
  head_ = (head_ + 1) % N;
  --count_;
  return true;
}

void done(LineQueue& q, const char* name, bool pass, const char* summary) {
  q.push(pass ? 1 : 2, "skill %s done %s %s", name, pass ? "PASS" : "FAIL", summary ? summary : "");
}

void ImuCheck::start(uint32_t now_ms) {
  t0_ = now_ms;
  n_ = bad_ = acc_n_ = 0;
  for (double& v : sum_) v = 0;
  for (double& v : sq_) v = 0;
  pass_ = false;
}

bool ImuCheck::add(uint32_t now_ms, const ImuSample& s, LineQueue& q) {
  if (!s.ok) {
    ++bad_;
  } else {
    const float g[3] = {s.gx, s.gy, s.gz};
    sum_[0] += s.pitch_deg;
    sum_[1] += s.roll_deg;
    for (int i = 0; i < 3; ++i) {
      sum_[2 + i] += g[i];
      sq_[i] += (double)g[i] * g[i];
    }
    if (s.accel_g > 0) {
      sum_[5] += s.accel_g;
      ++acc_n_;
    }
    ++n_;
  }
  if ((int32_t)(now_ms - t0_) < (int32_t)DURATION_MS) return false;
  if (n_ < 10) {
    q.push(3, "imu reads=%d failed=%d FAIL - the IMU is not answering", n_, bad_);
    done(q, "imu_check", false, "IMU not reading (check the I2C wiring)");
    return true;
  }
  double bias[3], noise = 0;
  for (int i = 0; i < 3; ++i) {
    bias[i] = sum_[2 + i] / n_;
    const double var = sq_[i] / n_ - bias[i] * bias[i];
    const double sd = var > 0 ? sqrt(var) : 0;
    if (sd > noise) noise = sd;
  }
  const double acc = acc_n_ ? sum_[5] / acc_n_ : 1.0;
  double bmax = 0;
  for (double b : bias) bmax = fabs(b) > bmax ? fabs(b) : bmax;
  pass_ = bmax < BIAS_MAX_DPS && noise < NOISE_MAX_DPS && fabs(acc - 1.0) < 0.1 && bad_ * 10 < n_;
  q.push(pass_ ? 1 : 2, "imu pitch_deg=%+.2f roll_deg=%+.2f gyro_bias_x=%+.3f gyro_bias_y=%+.3f gyro_bias_z=%+.3f noise_dps=%.3f accel_g=%.3f %s",
         sum_[0] / n_, sum_[1] / n_, bias[0], bias[1], bias[2], noise, acc,
         pass_ ? "ok" : "FAIL - not still or not calibrated");
  char sum[96];
  if (pass_)
    snprintf(sum, sizeof sum, "still (bias %.2f deg/s, noise %.2f deg/s)", bmax, noise);
  else
    snprintf(sum, sizeof sum, "not still or not calibrated (bias %.2f deg/s, noise %.2f deg/s, |a| %.2f g)", bmax,
             noise, acc);
  done(q, "imu_check", pass_, sum);
  return true;
}

}  // namespace setup_skills
