#include "rover_skills.h"

namespace rover_skills {

const char* const CHANNEL_NAMES[CHANNELS] = {"lff", "lfr", "lrf", "lrr", "rff", "rfr", "rrf", "rrr"};
const char* const SUSPENSION_MANUAL =
    "suspension_check is a manual check on the hardware: swing each bogie by hand to both 35 deg stops, "
    "it must fall back freely";

bool known(uint8_t id) { return id == IMU_CHECK || id == CHANNEL_TEST || id == SUSPENSION_CHECK; }

const char* name(uint8_t id) {
  switch (id) {
    case IMU_CHECK: return "imu_check";
    case CHANNEL_TEST: return "channel_test";
    case SUSPENSION_CHECK: return "suspension_check";
    default: return "unknown";
  }
}

void Runner::start(uint8_t id, int16_t arg, uint32_t now_ms) {
  if (active()) stop("replaced");
  id_ = id;
  t0_ = now_ms;
  q_.push(1, "skill %s start", name(id));
  if (id == IMU_CHECK) {
    imu_.start(now_ms);
  } else if (id == CHANNEL_TEST) {
    int pct = arg > 0 ? arg : DEFAULT_DUTY_PCT;
    if (pct < 10) pct = 10;
    if (pct > 100) pct = 100;
    duty_ = pct / 100.0f;
    phase_ = 0;
    phase_t0_ = now_ms;
  } else {
    setup_skills::done(q_, name(id), false, "not runnable on this firmware");
    id_ = 0;
  }
}

void Runner::stop(const char* why) {
  if (!active()) return;
  setup_skills::done(q_, name(id_), false, why);
  id_ = 0;
  phase_ = -1;
}

bool Runner::tick(uint32_t now_ms, const setup_skills::ImuSample& imu, float duty[CHANNELS]) {
  for (int i = 0; i < CHANNELS; ++i) duty[i] = 0.0f;
  if (id_ == IMU_CHECK) {
    if (imu_.add(now_ms, imu, q_)) id_ = 0;
    return false;
  }
  if (id_ != CHANNEL_TEST) return false;
  const int ch = phase_ / 3, sub = phase_ % 3;
  const uint32_t len = sub == 2 ? CHANNEL_GAP_MS : CHANNEL_PHASE_MS;
  if ((int32_t)(now_ms - phase_t0_) >= (int32_t)len) {
    if (sub == 1)
      q_.push(1, "ch %d name=%s side=%s duty_pct=%d fwd_ms=%u back_ms=%u ok - no encoders: check it turned forward, then back",
              ch + 1, CHANNEL_NAMES[ch], ch < 4 ? "left" : "right", (int)(duty_ * 100 + 0.5f),
              (unsigned)CHANNEL_PHASE_MS, (unsigned)CHANNEL_PHASE_MS);
    ++phase_;
    phase_t0_ = now_ms;
    if (phase_ >= CHANNELS * 3) {
      setup_skills::done(q_, "channel_test", true, "8/8 channels ran forward then back (verify each direction by eye)");
      id_ = 0;
      phase_ = -1;
      return false;
    }
  }
  const int c = phase_ / 3, s = phase_ % 3;
  if (s == 0) duty[c] = duty_;
  else if (s == 1) duty[c] = -duty_;
  return true;
}

}  // namespace rover_skills
