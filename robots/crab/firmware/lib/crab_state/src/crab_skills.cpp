#include "crab_skills.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace crab {

namespace {
const char* const JOINT_KIND[3] = {"coxa", "femur", "tibia"};
double smooth(double s) {
  s = s < 0 ? 0 : (s > 1 ? 1 : s);
  return s * s * (3 - 2 * s);
}
double tilt_deg(const setup_skills::ImuSample& s) {
  const double a = fabs(s.pitch_deg), b = fabs(s.roll_deg);
  return a > b ? a : b;
}
}  // namespace

const char* skill_name(uint8_t id) {
  switch (id) {
    case SK_IMU_CHECK: return "imu_check";
    case SK_SERVO_SCAN: return "servo_scan";
    case SK_ZERO_POSE: return "zero_pose";
    case SK_STAND_TEST: return "stand_test";
    default: return "unknown";
  }
}

void SkillRunner::finish(bool pass, const char* summary) {
  setup_skills::done(q_, skill_name(id_), pass, summary);
  id_ = 0;
}

void SkillRunner::start(uint8_t id, int16_t arg, const SkillIn& in) {
  if (active()) stop("replaced");
  hold_ = false;
  id_ = id;
  arg_ = arg;
  t0_ = phase_t0_ = in.now_ms;
  step_ = bad_ = 0;
  tilt_max_ = 0;
  unreachable_ = false;
  bad_ids_[0] = 0;
  q_.push(1, "skill %s start", skill_name(id));
  if (id == SK_IMU_CHECK) imu_.start(in.now_ms);
  if (id == SK_ZERO_POSE)
    for (int k = 0; k < JOINTS; ++k) q0_[k] = in.q_meas[k];
  if (!skill_known(id)) finish(false, "unknown skill");
}

void SkillRunner::stop(const char* why) {
  if (hold_ && !active()) {
    hold_ = false;
    q_.push(1, "zero pose released: servos limp");
    return;
  }
  if (!active()) return;
  hold_ = false;
  finish(false, why);
}

void SkillRunner::tick(const SkillIn& in, ServoReader& bus, SkillOut* out) {
  out->hold_joints = false;
  out->request = REQ_NONE;
  const uint32_t now = in.now_ms;
  if (hold_) {  // zero pose reported done: keep holding until the timeout or a stop
    if ((int32_t)(now - release_at_) >= 0) {
      hold_ = false;
      q_.push(1, "zero pose released: servos limp");
    } else {
      out->hold_joints = true;
      for (int k = 0; k < JOINTS; ++k) out->q[k] = 0.0;
    }
  }
  switch (id_) {
    case SK_IMU_CHECK:
      if (imu_.add(now, in.imu, q_)) id_ = 0;
      break;
    case SK_SERVO_SCAN: {
      if (q_.size() > setup_skills::LineQueue::N - 4) break;  // let the log drain
      const int k = step_++;
      ServoReading r = {};
      const uint8_t sid = (uint8_t)(k + 1);
      char joint[16];
      snprintf(joint, sizeof joint, "leg%d_%s", k / 3, JOINT_KIND[k % 3]);
      if (!bus.read(sid, &r)) {
        q_.push(2, "servo %d id=%d joint=%s FAIL - no answer", sid, sid, joint);
        ++bad_;
        const size_t l = strlen(bad_ids_);
        snprintf(bad_ids_ + l, sizeof bad_ids_ - l, "%s%d", l ? ", " : "", sid);
      } else {
        const char* why = r.temp_c >= SERVO_TEMP_MAX ? "over temperature"
                          : (r.volt < SERVO_VOLT_MIN || r.volt > SERVO_VOLT_MAX) ? "voltage out of range"
                          : r.error ? "servo reports an error" : nullptr;
        const bool ok = why == nullptr;
        q_.push(ok ? 1 : 2, "servo %d id=%d joint=%s pos=%d deg=%+.1f volt=%.1f temp=%d err=%d %s%s", sid, sid, joint,
                r.pos, (r.pos - 2048) * 360.0 / 4096.0, r.volt, r.temp_c, r.error, ok ? "ok" : "FAIL - ",
                ok ? "" : why);
        if (!ok) {
          ++bad_;
          const size_t l = strlen(bad_ids_);
          snprintf(bad_ids_ + l, sizeof bad_ids_ - l, "%s%d", l ? ", " : "", sid);
        }
      }
      if (step_ >= JOINTS) {
        char sum[96];
        if (bad_ == 0) snprintf(sum, sizeof sum, "%d/%d servos answer", JOINTS, JOINTS);
        else snprintf(sum, sizeof sum, "%d/%d ok, check id %s", JOINTS - bad_, JOINTS, bad_ids_);
        finish(bad_ == 0, sum);
      }
      break;
    }
    case SK_ZERO_POSE: {
      const uint32_t t = now - t0_;
      out->hold_joints = true;
      const double s = 1.0 - smooth((double)t / ZERO_MOVE_MS);
      for (int k = 0; k < JOINTS; ++k) out->q[k] = q0_[k] * s;
      if (t >= ZERO_MOVE_MS + ZERO_SETTLE_MS) {
        double err = 0;
        for (int k = 0; k < JOINTS; ++k) err = fabs(in.q_meas[k]) > err ? fabs(in.q_meas[k]) : err;
        err *= 180.0 / M_PI;
        const int hold_s = arg_ > 0 ? arg_ : ZERO_HOLD_DEFAULT_S;
        q_.push(err < ZERO_MAX_ERR_DEG ? 1 : 2, "zero_pose joints=18 max_err_deg=%.1f hold_s=%d %s", err, hold_s,
                err < ZERO_MAX_ERR_DEG ? "ok - fit the horns straight; SKILL stop releases"
                                       : "FAIL - a joint did not reach 0");
        char sum[64];
        snprintf(sum, sizeof sum, "legs straight, max joint error %.1f deg", err);
        hold_ = true;
        release_at_ = now + (uint32_t)hold_s * 1000u;
        finish(err < ZERO_MAX_ERR_DEG, sum);
      }
      break;
    }
    case SK_STAND_TEST: {
      if (!in.reachable) unreachable_ = true;
      if (step_ == 0) {  // stand up
        out->request = REQ_STAND;
        step_ = 1;
        phase_t0_ = now;
      } else if (step_ == 1) {
        if (in.motion == MO_ACTIVE) {
          step_ = 2;
          phase_t0_ = now;
        } else if ((int32_t)(now - phase_t0_) > (int32_t)STAND_UP_TIMEOUT_MS) {
          out->request = REQ_SIT;
          finish(false, "did not finish standing up in 6 s");
        } else if (in.motion == MO_LIMP && (int32_t)(now - phase_t0_) > 100) {
          finish(false, "stand-up interrupted");
        }
      } else if (step_ == 2) {  // hold
        const double tl = tilt_deg(in.imu);
        if (tl > tilt_max_) tilt_max_ = tl;
        if ((int32_t)(now - phase_t0_) >= (int32_t)STAND_HOLD_MS) {
          out->request = REQ_SIT;
          step_ = 3;
          phase_t0_ = now;
        }
      } else if (step_ == 3) {
        if (in.motion == MO_LIMP || (int32_t)(now - phase_t0_) > (int32_t)SIT_TIMEOUT_MS) {
          const bool ok = tilt_max_ < STAND_TILT_MAX_DEG && !unreachable_ && in.motion == MO_LIMP;
          q_.push(ok ? 1 : 2, "stand max_tilt_deg=%.1f reachable=%d sat_down=%d %s", tilt_max_, unreachable_ ? 0 : 1,
                  in.motion == MO_LIMP ? 1 : 0, ok ? "ok" : "FAIL - not level, IK unreachable or did not sit");
          char sum[80];
          if (ok) snprintf(sum, sizeof sum, "stood %u s, level within %.1f deg", (unsigned)(STAND_HOLD_MS / 1000), tilt_max_);
          else snprintf(sum, sizeof sum, "tilt %.1f deg%s%s", tilt_max_, unreachable_ ? ", IK unreachable" : "",
                        in.motion == MO_LIMP ? "" : ", did not sit down");
          finish(ok, sum);
        }
      }
      break;
    }
    default:
      break;
  }
}

}  // namespace crab
