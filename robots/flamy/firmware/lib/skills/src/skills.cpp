#include "skills.h"

#include <math.h>
#include <string.h>

namespace skills {

namespace {
constexpr float DEG = 0.017453292519943295f;
constexpr float RAD = 57.29577951308232f;
// fwp1 phase / skill / state ids (kept numeric: lib/skills does not depend on fwp1)
enum { PH_NONE = 0, PH_DETECT, PH_STAND_PUSH, PH_SWING_UP, PH_CATCH, PH_BALANCE, PH_LOWER, PH_SETTLE };
enum { SK_BALANCE = 1, SK_GET_UP, SK_REST_DOWN, SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN, SK_DRIVE_STRAIGHT, SK_CATCH };
enum { ST_IDLE = 1, ST_ARMED_WAIT = 2, ST_BALANCING = 3, ST_FALLEN = 4, ST_ESTOP = 5, ST_WHEELS_TEST = 6,
       ST_RESTING = 10 };

inline float clampf(float x, float lo, float hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline float maxf(float a, float b) { return a > b ? a : b; }
inline float minf(float a, float b) { return a < b ? a : b; }
}  // namespace

float approach(float x, float target, float step) {
  if (x < target) return minf(target, x + step);
  if (x > target) return maxf(target, x - step);
  return x;
}

// ---------------------------------------------------------------- tuning
bool Tuning::set(const char* name, float value) {
  struct Entry {
    const char* name;
    float Tuning::*field;
  };
  static const Entry kTable[] = {
      {"STAND_FAST_DPS", &Tuning::STAND_FAST_DPS},
      {"GETUP_TIMEOUT_S", &Tuning::GETUP_TIMEOUT_S},
      {"GETUP_SETTLE_S", &Tuning::GETUP_SETTLE_S},
      {"GETUP_SETTLE_MAX_S", &Tuning::GETUP_SETTLE_MAX_S},
      {"GETUP_SETTLE_RATE_DPS", &Tuning::GETUP_SETTLE_RATE_DPS},
      {"GETUP_HANDOVER_DEG", &Tuning::GETUP_HANDOVER_DEG},
      {"GETUP_PUSH_STALL_S", &Tuning::GETUP_PUSH_STALL_S},
      {"GETUP_OK_DEG", &Tuning::GETUP_OK_DEG},
      {"GETUP_OK_RATE_DPS", &Tuning::GETUP_OK_RATE_DPS},
      {"GETUP_OK_S", &Tuning::GETUP_OK_S},
      {"GETUP_STOWED_DEG", &Tuning::GETUP_STOWED_DEG},
      {"SWING_ACCEL", &Tuning::SWING_ACCEL},
      {"SWING_CATCH_DEG", &Tuning::SWING_CATCH_DEG},
      {"SWING_MAX_DEG", &Tuning::SWING_MAX_DEG},
      {"SWING_TIMEOUT_S", &Tuning::SWING_TIMEOUT_S},
      {"SWING_SPEED_LIMIT", &Tuning::SWING_SPEED_LIMIT},
      {"SWING_BALANCE_SPEED_LIMIT", &Tuning::SWING_BALANCE_SPEED_LIMIT},
      {"CATCH_FAST_MAX_ALPHA", &Tuning::CATCH_FAST_MAX_ALPHA},
      {"CATCH_SLOW_DPS", &Tuning::CATCH_SLOW_DPS},
      {"REST_TOUCH_DEG", &Tuning::REST_TOUCH_DEG},
      {"REST_LEAN_DEG", &Tuning::REST_LEAN_DEG},
      {"REST_LEAN_S", &Tuning::REST_LEAN_S},
      {"REST_TIMEOUT_S", &Tuning::REST_TIMEOUT_S},
      {"REST_OK_DEG", &Tuning::REST_OK_DEG},
      {"REST_OK_RATE_DPS", &Tuning::REST_OK_RATE_DPS},
      {"REST_OK_S", &Tuning::REST_OK_S},
      {"CATCH_TIMEOUT_S", &Tuning::CATCH_TIMEOUT_S},
      {"CATCH_HOLD_S", &Tuning::CATCH_HOLD_S},
      {"CATCH_OK_DEG", &Tuning::CATCH_OK_DEG},
      {"TURN_RATE", &Tuning::TURN_RATE},
      {"TURN_GAIN", &Tuning::TURN_GAIN},
      {"DRIVE_SPEED", &Tuning::DRIVE_SPEED},
      {"DRIVE_GAIN", &Tuning::DRIVE_GAIN},
      {"STAND_MAX_DEG", &Tuning::STAND_MAX_DEG},
      {"FRONT_STAND_MAX_DEG", &Tuning::FRONT_STAND_MAX_DEG},
      {"FRONT_HANDOVER_DEG", &Tuning::FRONT_HANDOVER_DEG},
      {"FRONT_STALL_SWING", &Tuning::FRONT_STALL_SWING},
  };
  for (const Entry& e : kTable) {
    if (strcmp(e.name, name) == 0) {
      this->*e.field = value;
      return true;
    }
  }
  return false;
}

// ---------------------------------------------------------------- geometry
float StandGeometry::foot_height(float q_rad, float pitch_rad) const {
  float fx, fz;
  if (kind == TAIL) {
    fx = pivot_x;
    fz = pivot_z - leg * cosf(q_down - q_rad);
  } else {
    const float phi = phi0 + q_rad;
    fx = pivot_x + side * leg * sinf(phi);
    fz = pivot_z + leg * cosf(phi);
  }
  return wheel_r - fx * sinf(pitch_rad) + fz * cosf(pitch_rad) - foot_r;
}

// tail straight down: fx sin p - fz cos p = wheel_r - foot_r
float StandGeometry::park_pitch_deg() const {
  if (kind != TAIL) return 0.0f;
  const float fx = pivot_x, fz = pivot_z - leg;
  const float r = sqrtf(fx * fx + fz * fz);
  if (r < 1e-6f) return 0.0f;
  float p = atan2f(fz, fx) + 3.14159265358979f - asinf(clampf((wheel_r - foot_r) / r, -1.0f, 1.0f));
  p = atan2f(sinf(p), cosf(p)) * RAD;
  return clampf(p, -45.0f, 0.0f);
}

float StandGeometry::rest_pitch(float rest_deg) const {
  return kind == TAIL ? park_pitch_deg() : rest_pitch_deg(rest_deg);
}

bool StandGeometry::tail_clear(float pitch_deg) const { return pitch_deg > park_pitch_deg() - TAIL_CLEAR_DEG; }

// foot on the floor: leg * cos(phi + side * p) = c * leg  ->  phi = -side * p + acos(c)
float StandGeometry::q_touch_deg(float pitch_deg) const {
  if (kind == TAIL) return q_down * RAD;
  const float p = pitch_deg * DEG;
  float c = (foot_r - wheel_r + pivot_x * sinf(p) - pivot_z * cosf(p)) / leg;
  c = clampf(c, -1.0f, 1.0f);
  const float q = -side * p + acosf(c) - phi0;
  return clampf(q * RAD, 0.0f, STAND_MAX_DEG);
}

StandGeometry StandGeometry::mirrored() const {
  StandGeometry g = *this;
  g.pivot_x = -pivot_x;
  g.side = -side;
  return g;
}

float rest_pitch_deg(float rest_deg) { return -(90.0f - clampf(rest_deg, 1.0f, 60.0f)); }
float front_rest_pitch_deg(float rest_deg) { return 90.0f - clampf(rest_deg, FRONT_REST_MIN_DEG, 60.0f); }

// ---------------------------------------------------------------- get_up
void GetUp::start(const Obs& o) {
  phase_ = PH_DETECT;
  still_t_ = phase_t_ = ok_t_ = stall_t_ = 0;
  face_down_ = o.pitch - o.pitch_trim > o.fall_angle * 0.5f;
  front_ = face_down_ && o.has_front && fgeom != nullptr;
  thrown_ = false;
  stow_ = false;
  // flat on its back with the leg already out (a fall that went over it): fold it first, then push from zero
  reseat_ = !face_down_ && geom->kind != TAIL && o.pitch < -GETUP_RESEAT_DEG && o.stand_cmd > GETUP_RESEAT_STAND_DEG;
}

Action GetUp::step(const Obs& o) {
  Action a;
  a.phase = phase_;
  phase_t_ += o.dt;
  const float tilt = o.pitch - o.pitch_trim;
  if (o.t > k.GETUP_TIMEOUT_S) {
    a.status = FAILED;
    return a;
  }
  const bool tail = geom->kind == TAIL;
  if (phase_ == PH_DETECT) {
    a.wheels = W_OFF;
    a.has_stand = true;
    if (face_down_) a.stand = 0.0f;
    else if (tail) a.stand = geom->tail_clear(o.pitch) ? geom->q_touch_deg(0.0f) : o.stand_cmd;  // down if its path is clear
    else a.stand = maxf(o.stand_cmd, geom->q_touch_deg(minf(o.pitch, 0.0f)));
    if (front_) {  // front leg down to the floor at the current lean (props the nose, no lift yet)
      a.has_front = true;
      a.front = maxf(o.front_cmd, fgeom->q_touch_deg(maxf(o.pitch, 0.0f)));
    }
    if (reseat_) {
      a.stand = 0;
      a.stand_rate = k.STAND_FAST_DPS;
      if (o.stand < GETUP_RESEAT_STAND_DEG) {
        reseat_ = false;
        phase_t_ = 0;
      }
      a.phase = phase_;
      return a;
    }
    still_t_ = fabsf(o.pitch_rate) < k.GETUP_SETTLE_RATE_DPS ? still_t_ + o.dt : 0.0f;
    const bool parked = tail && tilt > -(TAIL_HANDOVER_DEG - geom->park_pitch_deg()) && tilt <= 0.0f;
    const bool settled = still_t_ >= k.GETUP_SETTLE_S || phase_t_ > k.GETUP_SETTLE_MAX_S;
    if (fabsf(tilt) < k.GETUP_HANDOVER_DEG || parked) {  // already (held) upright, or parked on the tail
      go(PH_BALANCE);
      a.reset_balance = true;
    } else if (tail && !face_down_ && settled) {
      a.status = FAILED;  // on its back: a tail cannot push the body up
    } else if (settled) {
      go(front_ || !face_down_ ? PH_STAND_PUSH : PH_SWING_UP);
      if (phase_ == PH_SWING_UP) thrown_ = true;
    }
  } else if (phase_ == PH_STAND_PUSH && front_) {  // face down: the front leg levers the body back up
    a.wheels = W_OFF;
    a.has_stand = true;
    a.stand = 0;
    a.has_front = true;
    a.front = k.FRONT_STAND_MAX_DEG;
    if (tilt < k.FRONT_HANDOVER_DEG) {
      go(PH_BALANCE);
      a.reset_balance = true;
    } else if (o.front >= k.FRONT_STAND_MAX_DEG - 3.0f) {
      stall_t_ += o.dt;
      if (stall_t_ > k.GETUP_PUSH_STALL_S) {
        if (k.FRONT_STALL_SWING > 0.5f && tilt < k.SWING_MAX_DEG) {  // wheels on the floor: finish with the throw
          go(PH_SWING_UP);
          thrown_ = true;
        } else {
          a.status = FAILED;
        }
      }
    } else {
      stall_t_ = 0;
    }
  } else if (phase_ == PH_STAND_PUSH) {
    a.wheels = W_OFF;
    a.has_stand = true;
    a.stand = k.STAND_MAX_DEG;
    if (tilt > -k.GETUP_HANDOVER_DEG) {
      go(PH_BALANCE);
      a.reset_balance = true;
    } else if (o.stand >= k.STAND_MAX_DEG - 3.0f) {
      stall_t_ += o.dt;
      if (stall_t_ > k.GETUP_PUSH_STALL_S) a.status = FAILED;
    } else {
      stall_t_ = 0;
    }
  } else if (phase_ == PH_SWING_UP) {
    a.has_stand = true;
    a.stand = 0;
    a.wheels = W_ACCEL;
    a.accel = k.SWING_ACCEL;
    a.speed_limit = k.SWING_SPEED_LIMIT;
    if (front_) {  // fold the front leg away while the wheels throw the body up
      a.has_front = true;
      a.front = 0;
      a.front_rate = k.STAND_FAST_DPS;
    }
    if (tilt > k.SWING_MAX_DEG) {
      a.wheels = W_OFF;
      a.accel = 0;
      a.status = FAILED;
    } else if (tilt < k.SWING_CATCH_DEG) {
      go(PH_BALANCE);
      a.reset_balance = true;
    } else if (phase_t_ > k.SWING_TIMEOUT_S) {
      a.status = FAILED;
    }
  }
  if (phase_ == PH_BALANCE) {
    a.wheels = W_BALANCE;
    a.speed_limit = thrown_ ? k.SWING_BALANCE_SPEED_LIMIT : 0.0f;  // the throw hands over at speed
    a.has_stand = true;
    a.stand = 0;
    a.stand_rate = k.STAND_FAST_DPS;
    if (tail && !stow_) {  // the tail stays down until the body is nearly upright (it catches a failed start again)
      stow_ = tilt > -TAIL_STOW_DEG || !geom->tail_clear(o.pitch);
      if (!stow_) a.stand = geom->q_touch_deg(0.0f);
    }
    if (o.has_front) {
      a.has_front = true;
      a.front = 0;
      a.front_rate = k.STAND_FAST_DPS;
    }
    if (fabsf(tilt) > o.fall_angle && phase_t_ > 0.05f) a.status = FAILED;
    const bool ok = fabsf(tilt) < k.GETUP_OK_DEG && fabsf(o.pitch_rate) < k.GETUP_OK_RATE_DPS &&
                    o.stand < k.GETUP_STOWED_DEG && (!o.has_front || o.front < k.GETUP_STOWED_DEG);
    ok_t_ = ok ? ok_t_ + o.dt : 0.0f;
    if (ok_t_ >= k.GETUP_OK_S) a.status = DONE;
  }
  a.phase = phase_;
  return a;
}

// ---------------------------------------------------------------- rest_down
void RestDown::start(const Obs&) {
  stage_ = 0;
  stage_t_ = ok_t_ = 0;
  tail_ = geom->kind == TAIL;
  touch_ = tail_ ? -geom->park_pitch_deg() : k.REST_TOUCH_DEG;
  q_touch_ = geom->q_touch_deg(-touch_);
}

Action RestDown::step(const Obs& o) {
  Action a;
  stage_t_ += o.dt;
  const float tilt = o.pitch - o.pitch_trim;
  const float target = geom->rest_pitch(o.rest_deg);
  const float ok_deg = tail_ ? TAIL_OK_DEG : k.REST_OK_DEG;
  if (tilt > o.fall_angle) {
    a.status = FAILED;
    return a;
  }
  if (o.t > k.REST_TIMEOUT_S) {
    a.status = fabsf(o.pitch - target) < 3 * ok_deg ? DONE : FAILED;
    return a;
  }
  a.has_stand = true;
  if (stage_ == 0) {
    a.phase = PH_LOWER;
    a.wheels = W_BALANCE;
    a.stand = q_touch_;
    if (o.stand >= q_touch_ - 2.0f) { stage_ = 1; stage_t_ = 0; }
  } else if (stage_ == 1) {
    a.phase = PH_LOWER;
    a.wheels = W_BALANCE;
    a.stand = q_touch_;
    a.trim = -k.REST_LEAN_DEG * minf(1.0f, stage_t_ / k.REST_LEAN_S);
    // tail: hand over early in the lean, while the base has barely moved (later the loop swings back upright)
    // ... and only while the body is really tipping back: let go leaning back but swinging forward and it
    // comes upright again and falls on its face
    const bool lean = tilt < -(tail_ ? TAIL_LEAN_FRAC : 0.6f) * k.REST_LEAN_DEG;
    if ((lean && (!tail_ || o.pitch_rate < -TAIL_LEAN_RATE_DPS)) || stage_t_ > 2 * k.REST_LEAN_S) { stage_ = 2; stage_t_ = 0; }
  } else if (stage_ == 2) {
    a.phase = PH_LOWER;
    a.wheels = tail_ ? W_OFF : W_HOLD;  // tail: wheels free, the body settles onto the foot instead of being thrown at it
    a.stand = q_touch_;
    if (tilt < -(touch_ - 1.5f) || stage_t_ > 1.5f) {
      stage_ = 3;
      stage_t_ = 0;
    } else if (tail_ && tilt > TAIL_RETRY_DEG) {  // it came back up instead: balance again and lean once more
      stage_ = 1;
      stage_t_ = 0;
      a.wheels = W_BALANCE;
      a.reset_balance = true;
    }
  } else {
    a.phase = PH_SETTLE;
    a.wheels = W_OFF;
    a.stand = geom->q_touch_deg(target);
    const bool braking = tail_ && stage_t_ < TAIL_BRAKE_S;  // tail: wheels held while the body settles on the foot
    if (braking) a.wheels = W_HOLD;
    const bool ok = fabsf(o.pitch - target) < ok_deg && fabsf(o.pitch_rate) < k.REST_OK_RATE_DPS &&
                    fabsf(o.stand - a.stand) < 2.0f && !braking;
    ok_t_ = ok ? ok_t_ + o.dt : 0.0f;
    if (ok_t_ >= k.REST_OK_S) a.status = DONE;
  }
  return a;
}

// ---------------------------------------------------------------- catch
void Catch::start(const Obs& o) {
  ok_t_ = 0;
  back_ = o.pitch < 0;
  front_ = !back_ && o.has_front && fgeom != nullptr;
}

// Tail: it only helps if it gets down before the body passes the park lean (a slow tip back, an aborted get-up).
// Past that the foot would sweep into the floor, so it stays where it is and the catch fails.
Action Catch::tail_step(const Obs& o) {
  const float target = geom->park_pitch_deg();
  const float q_down = geom->q_touch_deg(0.0f);
  Action a;
  a.phase = PH_CATCH;
  a.has_stand = true;
  a.stand_rate = k.STAND_FAST_DPS;
  if (!back_) a.stand = 0;
  else if (geom->tail_clear(o.pitch)) a.stand = q_down;
  else a.stand = o.stand_cmd;
  a.wheels = (o.t < k.CATCH_HOLD_S && back_) ? W_HOLD : W_OFF;
  if (o.t > k.CATCH_HOLD_S) a.phase = PH_SETTLE;
  const bool on_stand = o.pitch < 0 && fabsf(o.pitch - target) < TAIL_OK_DEG && o.stand > q_down - 5.0f;
  const bool still = fabsf(o.pitch_rate) < k.REST_OK_RATE_DPS;
  ok_t_ = (still && o.t > 0.2f) ? ok_t_ + o.dt : 0.0f;
  if (ok_t_ >= k.REST_OK_S || o.t > k.CATCH_TIMEOUT_S) a.status = on_stand ? DONE : FAILED;
  return a;
}

Action Catch::step(const Obs& o) {
  if (geom->kind == TAIL) return tail_step(o);
  const float target = rest_pitch_deg(o.rest_deg);
  Action a;
  a.phase = PH_CATCH;
  a.has_stand = true;
  const float q_target = geom->q_touch_deg(target);
  const float q_cap = minf(q_target, geom->q_touch_deg(rest_pitch_deg(k.CATCH_FAST_MAX_ALPHA)));
  if (!back_) {  // forward fall: the rear stand can't help and would lever the nose up
    a.stand = 0;
    a.stand_rate = k.STAND_FAST_DPS;
  } else if (o.stand_cmd < q_cap - 0.5f) {  // fast out to the capped angle, then slowly to the rest angle
    a.stand = q_cap;
    a.stand_rate = k.STAND_FAST_DPS;
  } else {
    a.stand = q_target;
    a.stand_rate = k.CATCH_SLOW_DPS;
  }
  float ftarget = 0;
  if (front_) {  // forward fall: the front stand catches it, mirrored (fast to the alpha-45 angle, then slowly)
    ftarget = front_rest_pitch_deg(o.front_rest_deg);
    const float qf = fgeom->q_touch_deg(ftarget);
    const float qf_cap = minf(qf, fgeom->q_touch_deg(front_rest_pitch_deg(k.CATCH_FAST_MAX_ALPHA)));
    a.has_front = true;
    if (o.front_cmd < qf_cap - 0.5f) {
      a.front = qf_cap;
      a.front_rate = k.STAND_FAST_DPS;
    } else {
      a.front = qf;
      a.front_rate = k.CATCH_SLOW_DPS;
    }
  } else if (o.has_front) {  // backward (or no front catch): the front leg stays folded
    a.has_front = true;
    a.front = 0;
    a.front_rate = k.STAND_FAST_DPS;
  }
  a.wheels = (o.t < k.CATCH_HOLD_S && (back_ || front_)) ? W_HOLD : W_OFF;
  if (o.t > k.CATCH_HOLD_S) a.phase = PH_SETTLE;
  const bool on_stand = (o.pitch < 0 && fabsf(o.pitch - target) < k.CATCH_OK_DEG) ||
                        (front_ && o.pitch > 0 && fabsf(o.pitch - ftarget) < k.CATCH_OK_DEG);
  const bool still = fabsf(o.pitch_rate) < k.REST_OK_RATE_DPS;
  ok_t_ = (still && o.t > 0.2f) ? ok_t_ + o.dt : 0.0f;
  if (ok_t_ >= k.REST_OK_S) a.status = on_stand ? DONE : FAILED;
  else if (o.t > k.CATCH_TIMEOUT_S) a.status = on_stand ? DONE : FAILED;
  return a;
}

// ---------------------------------------------------------------- motion skills
void Turn::start(const Obs& o) {
  sign_ = id == SK_TURN_RIGHT ? -1.0f : 1.0f;
  const float deg = o.arg != 0 ? fabsf(o.arg) / 100.0f : (id == SK_SPIN ? 360.0f : 90.0f);
  goal_ = deg * DEG;
  if (id == SK_SPIN && o.arg < 0) sign_ = -1.0f;
  done_ = 0;
}

Action Turn::step(const Obs& o) {
  done_ += sign_ * o.yaw_rate * DEG * o.dt;
  const float err = goal_ - done_;
  const float w = clampf(k.TURN_GAIN * err, -k.TURN_RATE, k.TURN_RATE);
  Action a;
  a.wheels = W_BALANCE;
  a.cmd_w = sign_ * w * 1000.0f;
  a.phase = PH_BALANCE;
  if (err < 2.0f * DEG || o.t > 3.0f + goal_ / k.TURN_RATE * 2) {
    a.status = DONE;
    a.cmd_w = 0;
  }
  return a;
}

void DriveStraight::start(const Obs& o) {
  goal_ = (o.arg != 0 ? o.arg : 500.0f) / 1000.0f;
  dist_ = yaw_ = 0;
}

Action DriveStraight::step(const Obs& o) {
  dist_ += o.v_wheel / 1000.0f * o.dt;
  yaw_ += o.yaw_rate * DEG * o.dt;
  const float err = goal_ - dist_;
  const float v = clampf(k.DRIVE_GAIN * err, -k.DRIVE_SPEED, k.DRIVE_SPEED);
  Action a;
  a.wheels = W_BALANCE;
  a.cmd_v = v * 1000.0f;
  a.cmd_w = -3.0f * yaw_ * 1000.0f;
  a.phase = PH_BALANCE;
  if (fabsf(err) < 0.01f || o.t > 2.0f + fabsf(goal_) / k.DRIVE_SPEED * 3) {
    a.status = DONE;
    a.cmd_v = a.cmd_w = 0;
  }
  return a;
}

// ---------------------------------------------------------------- policies
void obs_vector(const Policy& p, const Obs& o, float progress, float* x) {
  const float pr = o.pitch * DEG;
  for (uint8_t i = 0; i < p.n_obs; ++i) {
    float v = 0;
    switch (p.obs[i]) {
      case OBS_PITCH: v = pr; break;
      case OBS_PITCH_RATE: v = o.pitch_rate * DEG; break;
      case OBS_YAW_RATE: v = o.yaw_rate * DEG; break;
      case OBS_V_WHEEL: v = o.v_wheel / 1000.0f; break;
      case OBS_STAND: v = o.stand * DEG; break;
      case OBS_STAND_CMD: v = o.stand_cmd * DEG; break;
      case OBS_T: v = o.t; break;
      case OBS_REST_PITCH: v = rest_pitch_deg(o.rest_deg) * DEG; break;
      case OBS_SIN_PITCH: v = sinf(pr); break;
      case OBS_COS_PITCH: v = cosf(pr); break;
      case OBS_TARGET: v = o.arg; break;
      case OBS_PROGRESS: v = progress; break;
      case OBS_ACCEL_X: v = o.accel_x; break;
      case OBS_ACCEL_Z: v = o.accel_z; break;
      default: break;
    }
    x[i] = v;
  }
}

bool mlp_eval(const Policy& p, const float* x, float* out) {
  float a[MAX_WIDTH], b[MAX_WIDTH];
  if (p.n_obs > MAX_WIDTH) return false;
  for (uint8_t i = 0; i < p.n_obs; ++i) {
    const float sd = p.obs_std[i] > 1e-9f ? p.obs_std[i] : 1.0f;
    a[i] = (x[i] - p.obs_mean[i]) / sd;
  }
  uint16_t n = p.n_obs;
  float* in = a;
  float* nx = b;
  for (uint8_t l = 0; l < p.n_layers; ++l) {
    const Layer& L = p.layers[l];
    if (L.n_in != n || L.n_out > MAX_WIDTH) return false;
    for (uint16_t j = 0; j < L.n_out; ++j) {
      float s = L.b[j];
      const float* w = L.W + (size_t)j * L.n_in;
      for (uint16_t k = 0; k < L.n_in; ++k) s += w[k] * in[k];
      if (L.act == ACT_TANH) s = tanhf(s);
      else if (L.act == ACT_RELU) s = s > 0 ? s : 0;
      nx[j] = s;
    }
    n = L.n_out;
    float* t = in;
    in = nx;
    nx = t;
  }
  if (n != p.n_act) return false;
  for (uint8_t i = 0; i < p.n_act; ++i) out[i] = p.act_offset[i] + p.act_scale[i] * in[i];
  return true;
}

void sequence_eval(const Policy& p, float t, float* out) {
  const uint16_t nf = p.n_frames;
  const uint8_t na = p.n_act;
  if (nf == 0) {
    for (uint8_t i = 0; i < na; ++i) out[i] = 0;
    return;
  }
  if (t <= p.kf_t[0]) {
    for (uint8_t i = 0; i < na; ++i) out[i] = p.kf_v[i];
    return;
  }
  for (uint16_t f = 0; f + 1 < nf; ++f) {
    const float t0 = p.kf_t[f], t1 = p.kf_t[f + 1];
    if (t < t1) {
      const float* v0 = p.kf_v + (size_t)f * na;
      const float* v1 = v0 + na;
      if (p.step_interp || t1 <= t0) {
        for (uint8_t i = 0; i < na; ++i) out[i] = v0[i];
      } else {
        const float u = (t - t0) / (t1 - t0);
        for (uint8_t i = 0; i < na; ++i) out[i] = v0[i] + (v1[i] - v0[i]) * u;
      }
      return;
    }
  }
  for (uint8_t i = 0; i < na; ++i) out[i] = p.kf_v[(size_t)(nf - 1) * na + i];
}

void PolicySkill::start(const Obs&) {
  ok_t_ = 0;
  progress_ = 0;
}

Action PolicySkill::step(const Obs& o) {
  Action a;
  a.phase = PH_BALANCE;
  const Policy& p = *pol_;
  if (p.kind == POLICY_GAINS) {
    a.wheels = W_BALANCE;
    a.status = DONE;
    return a;
  }
  if (id == SK_TURN_LEFT || id == SK_TURN_RIGHT || id == SK_SPIN) progress_ += o.yaw_rate * DEG * o.dt;
  else if (id == SK_DRIVE_STRAIGHT) progress_ += o.v_wheel / 1000.0f * o.dt;
  float y[ACTN_COUNT * 2] = {0};
  if (p.n_act > ACTN_COUNT * 2) {
    a.status = FAILED;
    return a;
  }
  if (p.kind == POLICY_SEQUENCE) {
    sequence_eval(p, o.t, y);
  } else {
    float x[MAX_WIDTH];
    obs_vector(p, o, progress_, x);
    if (!mlp_eval(p, x, y)) {
      a.status = FAILED;
      return a;
    }
  }
  bool have[ACTN_COUNT] = {false};
  float v[ACTN_COUNT] = {0};
  for (uint8_t i = 0; i < p.n_act; ++i)
    if (p.act[i] < ACTN_COUNT) { have[p.act[i]] = true; v[p.act[i]] = y[i]; }
  if (have[ACTN_WHEEL_ACCEL]) { a.wheels = W_ACCEL; a.accel = v[ACTN_WHEEL_ACCEL]; }
  else if (have[ACTN_WHEEL_SPEED]) { a.wheels = W_SPEED; a.speed = v[ACTN_WHEEL_SPEED] * 1000.0f; }
  else if (have[ACTN_BALANCE_TRIM] || have[ACTN_CMD_V]) {
    a.wheels = W_BALANCE;
    a.trim = have[ACTN_BALANCE_TRIM] ? v[ACTN_BALANCE_TRIM] : 0.0f;
    a.cmd_v = have[ACTN_CMD_V] ? v[ACTN_CMD_V] * 1000.0f : 0.0f;  // m/s -> mm/s balance speed setpoint
  }
  else a.wheels = W_OFF;
  if (have[ACTN_YAW_RATE]) a.cmd_w = v[ACTN_YAW_RATE] * 1000.0f;
  if (have[ACTN_STAND]) { a.has_stand = true; a.stand = clampf(v[ACTN_STAND] * RAD, 0.0f, STAND_MAX_DEG); }
  if (have[ACTN_STAND_RATE]) a.stand_rate = maxf(1.0f, fabsf(v[ACTN_STAND_RATE]) * RAD);
  const float tilt = o.pitch - o.pitch_trim;
  a.phase = fabsf(tilt) > 15 ? PH_STAND_PUSH : PH_BALANCE;
  if (id == SK_GET_UP) {
    const bool ok = fabsf(tilt) < GETUP_OK_DEG && fabsf(o.pitch_rate) < GETUP_OK_RATE_DPS &&
                    o.stand < GETUP_STOWED_DEG && (!o.has_front || o.front < GETUP_STOWED_DEG);
    ok_t_ = ok ? ok_t_ + o.dt : 0.0f;
    if (ok_t_ >= GETUP_OK_S) a.status = DONE;
  } else if (id == SK_REST_DOWN) {
    a.phase = tilt > -REST_TOUCH_DEG ? PH_LOWER : PH_SETTLE;
    const bool ok = fabsf(o.pitch - rest_pitch_deg(o.rest_deg)) < REST_OK_DEG &&
                    fabsf(o.pitch_rate) < REST_OK_RATE_DPS;
    ok_t_ = ok ? ok_t_ + o.dt : 0.0f;
    if (ok_t_ >= REST_OK_S) a.status = DONE;
  }
  if (have[ACTN_DONE] && v[ACTN_DONE] > 0.5f) a.status = DONE;
  if (o.t > p.timeout_s && a.status == RUNNING)
    a.status = (id == SK_GET_UP || id == SK_REST_DOWN || id == SK_CATCH) ? FAILED : DONE;
  return a;
}

// ---------------------------------------------------------------- runtime
void Runtime::begin(const StandGeometry& g, const Policy* const* policies, size_t n, const StandGeometry* front) {
  geom_ = g;
  fgeom_ = front ? *front : g.mirrored();
  Skill* all[] = {&get_up_, &rest_down_, &catch_, &turn_left_, &turn_right_, &spin_, &drive_};
  const uint8_t ids[] = {SK_GET_UP, SK_REST_DOWN, SK_CATCH, SK_TURN_LEFT, SK_TURN_RIGHT, SK_SPIN,
                         SK_DRIVE_STRAIGHT};
  for (int i = 0; i < 7; ++i) {
    all[i]->geom = &geom_;
    all[i]->fgeom = &fgeom_;
    all[i]->id = ids[i];
  }
  for (int i = 0; i < 7; ++i) all[i]->k = Tuning();
  n_pkg_ = n_tuned_ = n_unknown_ = 0;
  for (size_t i = 0; policies && i < n && n_pkg_ < MAX_PACKAGES; ++i) {
    if (!policies[i]) continue;
    const Policy& p = *policies[i];
    if (p.kind == POLICY_GAINS && p.id != SK_BALANCE) {  // tuned built-in, not a policy of its own
      Skill* b = find(p.id);
      if (!b) { ++n_unknown_; continue; }
      for (uint8_t t = 0; t < p.n_tune; ++t)
        if (!b->k.set(p.tune_names[t], p.tune_values[t])) ++n_unknown_;
      ++n_tuned_;
      continue;
    }
    pkg_[n_pkg_].geom = &geom_;
    pkg_[n_pkg_].fgeom = &fgeom_;
    pkg_[n_pkg_].bind(policies[i]);
    ++n_pkg_;
  }
  stop();
}

Skill* Runtime::find(uint8_t id) {
  for (int i = 0; i < n_pkg_; ++i)
    if (pkg_[i].id == id) return &pkg_[i];
  switch (id) {
    case SK_GET_UP: return &get_up_;
    case SK_REST_DOWN: return &rest_down_;
    case SK_CATCH: return &catch_;
    case SK_TURN_LEFT: return &turn_left_;
    case SK_TURN_RIGHT: return &turn_right_;
    case SK_SPIN: return &spin_;
    case SK_DRIVE_STRAIGHT: return &drive_;
    default: return nullptr;
  }
}

bool Runtime::known(uint8_t id) const {
  if (id == SK_BALANCE) return true;
  for (int i = 0; i < n_pkg_; ++i)
    if (pkg_[i].id == id) return true;
  return id >= SK_GET_UP && id <= SK_CATCH;
}

const float* Runtime::balance_gains() const {
  for (int i = 0; i < n_pkg_; ++i)
    if (pkg_[i].id == SK_BALANCE && pkg_[i].policy()->kind == POLICY_GAINS) return pkg_[i].policy()->gains;
  return nullptr;
}

bool Runtime::start(uint8_t id, Obs o) {
  Skill* s = find(id);
  if (!s) {
    stop();
    return false;
  }
  active_ = s;
  active_id_ = id;
  t_ = 0;
  status_ = RUNNING;
  o.t = 0;
  s->start(o);
  return true;
}

void Runtime::stop() {
  active_ = nullptr;
  active_id_ = 0;
  t_ = 0;
  status_ = RUNNING;
}

Action Runtime::step(Obs o) {
  if (!active_) return Action();
  o.t = t_;
  Action a = active_->step(o);
  status_ = a.status;
  t_ += o.dt;
  return a;
}

// ---------------------------------------------------------------- stand manager
float StandManager::target(uint8_t state, uint8_t override_mode, float override_rest, const Obs& o,
                           float prev) {
  if (geom_->kind == TAIL) {
    // Tail: down when resting / ESTOP / asked to deploy, but only while its path is clear; stowed while
    // balancing; otherwise it stays where it is (never driven into the floor under a lying robot).
    trim_ = 0;
    const float q_down = geom_->q_touch_deg(0.0f);
    const bool clear = geom_->tail_clear(o.pitch);
    if (state == ST_ESTOP || state == ST_RESTING) return clear ? q_down : prev;
    if (override_mode == 0) return 0;
    if (override_mode == 1) return clear ? q_down : prev;
    if (state == ST_ARMED_WAIT || state == ST_BALANCING || state == ST_WHEELS_TEST) return 0;
    return prev;
  }
  const float rest = override_rest > 0 ? override_rest : o.rest_deg;
  const float q_rest = geom_->q_touch_deg(rest_pitch_deg(rest));
  const float tilt = o.pitch - o.pitch_trim;
  if (state == ST_ESTOP) {
    if (o.has_front && tilt > o.fall_angle) return prev;  // face down: the front stand props it, rear stays out
    return prev > q_rest ? prev : q_rest;
  }
  if (state == ST_RESTING && o.has_front && o.pitch > 0) {  // resting on the front stand
    trim_ = 0;
    return 0;
  }
  if (state == ST_RESTING) {
    const float err = rest_pitch_deg(rest) - o.pitch;
    if (fabsf(err) > 1.0f)
      trim_ = clampf(trim_ + RESTING_TRIM_DPS * err * o.dt, -RESTING_TRIM_MAX_DEG, RESTING_TRIM_MAX_DEG);
    return clampf(q_rest + trim_, 0.0f, STAND_MAX_DEG);
  }
  trim_ = 0;
  if (o.pitch - o.pitch_trim > o.fall_angle) return 0;  // face down: the rear stand would lever the nose up
  if (override_mode == 0) return 0;
  if (override_mode == 1) return q_rest;
  if (state == ST_FALLEN) return q_rest;  // on its back: prop / stay out
  if (state == ST_IDLE) return o.pitch - o.pitch_trim < -o.fall_angle ? q_rest : prev;
  if (state == ST_ARMED_WAIT || state == ST_BALANCING || state == ST_WHEELS_TEST) return 0;
  return prev;
}

// Mirror of target() for the front leg: deployed is the safe state face down (it props the nose and keeps the
// phone off the floor), stowed while balancing, out of the way when lying on the back.
float StandManager::front_target(uint8_t state, uint8_t override_mode, float override_rest, const Obs& o,
                                 float prev) {
  if (!fgeom_ || !o.has_front) {
    ftrim_ = 0;
    return 0;
  }
  const float rest = override_rest > 0 ? override_rest : o.front_rest_deg;
  const float fp = front_rest_pitch_deg(rest);
  const float q_rest = fgeom_->q_touch_deg(fp);
  const float tilt = o.pitch - o.pitch_trim;
  if (state == ST_ESTOP) {
    if (tilt < -o.fall_angle) return prev;  // on its back: the rear stand props it
    return prev > q_rest ? prev : q_rest;
  }
  if (state == ST_RESTING) {
    if (o.pitch <= 0) {  // resting on the rear stand
      ftrim_ = 0;
      return 0;
    }
    const float err = o.pitch - fp;  // nose too low -> push further out
    if (fabsf(err) > 1.0f)
      ftrim_ = clampf(ftrim_ + RESTING_TRIM_DPS * err * o.dt, -RESTING_TRIM_MAX_DEG, RESTING_TRIM_MAX_DEG);
    return clampf(q_rest + ftrim_, 0.0f, STAND_MAX_DEG);
  }
  ftrim_ = 0;
  if (tilt < -o.fall_angle) return 0;  // on its back: the front leg would lever the rear down
  if (override_mode == 0) return 0;
  if (override_mode == 1) return q_rest;
  if ((state == ST_FALLEN || state == ST_IDLE) && tilt > o.fall_angle) return q_rest;  // face down: prop the nose
  if (state == ST_ARMED_WAIT || state == ST_BALANCING || state == ST_WHEELS_TEST) return 0;
  return prev;
}

}  // namespace skills
