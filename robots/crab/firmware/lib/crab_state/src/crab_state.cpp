#include "crab_state.h"

#include <stdio.h>

#include <math.h>

namespace crab {

namespace {
inline int32_t since(uint32_t now, uint32_t t) { return (int32_t)(now - t); }
inline int16_t le_i16(const uint8_t* p) { return (int16_t)(uint16_t)(p[0] | (p[1] << 8)); }
inline uint16_t le_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
}  // namespace

// =============================================================================== supervisor
void Supervisor::begin(uint32_t now, uint8_t boot_faults) {
  state_ = S_IDLE;
  faults_ = boot_faults;
  owner_ = 0;
  armed_ = false;
  for (int i = 0; i < 6; ++i) {
    last_rx_[i] = 0;
    seen_[i] = false;
  }
  for (int i = 0; i < 3; ++i) target_[i] = cmd_[i] = 0.0;
  drive_expiry_ = now;
  drive_active_ = false;
  upright_timing_ = false;
  upright_since_ = 0;
  low_timing_ = false;
  low_since_ = 0;
  cal_until_ = 0;
  request_ = REQ_NONE;
  ev("boot complete");
}

void Supervisor::enter(uint8_t st) {
  if (st == state_) return;
  state_ = st;
  upright_timing_ = false;
  if (st != S_ACTIVE) {
    target_[0] = target_[1] = target_[2] = 0.0;
    drive_active_ = false;
  }
}

bool Supervisor::seen_recently(uint32_t now, uint8_t src, int32_t window) const {
  return src > 0 && src <= 5 && seen_[src] && since(now, last_rx_[src]) < window;
}

bool Supervisor::claim_allowed(uint32_t now, uint8_t src, bool force) const {
  return force || src == proto::SRC_PHONE || !seen_recently(now, proto::SRC_PHONE, PHONE_PRIORITY_MS);
}

uint8_t Supervisor::do_arm(uint32_t now, uint8_t src, bool on) {
  if (!on) {
    if (owner_ != 0 && owner_ != src) return ACK_NOT_OWNER;
    armed_ = false;
    if (state_ == S_ACTIVE || state_ == S_ARMED_WAIT) {
      request_ = REQ_SIT;
      ev("disarmed: sitting down");
    } else if (state_ == S_FALLEN) {
      faults_ &= (uint8_t)~F_TILT;
      ev("disarmed");
    }
    if (state_ != S_ESTOP && state_ != S_CALIBRATING) enter(S_IDLE);
    return ACK_OK;
  }
  if (owner_ != src) {
    if (owner_ != 0 && !claim_allowed(now, src, false)) {
      ev("arm refused: phone has priority");
      return ACK_NOT_OWNER;
    }
    owner_ = src;
  }
  if (faults_ & (F_IMU | F_MOTOR)) {
    ev("arm refused: IMU/servo fault");
    return ACK_REFUSED;
  }
  if (faults_ & F_LOW_BATT) {
    ev("arm refused: low battery");
    return ACK_REFUSED;
  }
  if (state_ == S_CALIBRATING) {
    ev("arm refused: calibrating");
    return ACK_REFUSED;
  }
  faults_ &= (uint8_t)~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT);
  armed_ = true;
  if (state_ == S_IDLE || state_ == S_ESTOP || state_ == S_FALLEN) {
    enter(S_ARMED_WAIT);
    request_ = REQ_STAND;
    ev("armed: standing up");
  }
  return ACK_OK;
}

uint8_t Supervisor::do_mode(uint32_t now, uint8_t src, uint8_t m) {
  if (m > M_CALIBRATE) return ACK_BAD_PAYLOAD;
  if (owner_ != 0 && owner_ != src) return ACK_NOT_OWNER;
  if (m == M_IDLE) return do_arm(now, src, false);
  if (m == M_WHEELS_TEST) {
    ev("mode refused: the crab has no wheels test");
    return ACK_REFUSED;
  }
  if (m == M_CALIBRATE) {
    if (state_ != S_IDLE || armed_) {
      ev("calibrate refused: disarm first");
      return ACK_REFUSED;
    }
    enter(S_CALIBRATING);
    cal_until_ = now + CAL_MS;
    ev("calibrating IMU: keep the robot still");
    return ACK_OK;
  }
  return ACK_OK;  // M_BALANCE = normal walking mode
}

RxResult Supervisor::on_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* p, size_t n,
                              const SupConfig& cfg) {
  if (type == proto::T_ESTOP) {
    armed_ = false;
    enter(S_ESTOP);
    request_ = REQ_LIMP;
    ev("ESTOP");
    if (src > 0 && src <= 5) {
      last_rx_[src] = now;
      seen_[src] = true;
    }
    return {true, ACK_OK};
  }
  if (src != proto::SRC_PHONE && src != proto::SRC_STUDIO && src != proto::SRC_GAMEPAD)
    return {false, ACK_REFUSED};
  last_rx_[src] = now;
  seen_[src] = true;
  if (src == owner_) faults_ &= (uint8_t)~F_CMD_TIMEOUT;
  if (type == proto::T_DRIVE || type == proto::T_DRIVE3) {
    if ((type == proto::T_DRIVE && n != 6) || (type == proto::T_DRIVE3 && n != 8))
      return {true, ACK_BAD_PAYLOAD};
    double vx, vy, w;
    uint16_t ttl;
    if (type == proto::T_DRIVE) {
      vx = le_i16(p);
      vy = 0;
      w = le_i16(p + 2);
      ttl = le_u16(p + 4);
    } else {
      vx = le_i16(p);
      vy = le_i16(p + 2);
      w = le_i16(p + 4);
      ttl = le_u16(p + 6);
    }
    if (owner_ == 0 || src != owner_) return {true, ACK_NOT_OWNER};
    if (state_ == S_ESTOP) return {false, ACK_REFUSED};
    const double vmax = cfg.max_speed_mm_s, wmax = cfg.max_turn_mrad_s;
    const double sp = hypot(vx, vy);
    double k = 1.0;
    if (sp > 0 && vmax / sp < 1.0) k = vmax / sp;
    target_[0] = vx * k;
    target_[1] = vy * k;
    target_[2] = clampd(w, -wmax, wmax);
    const int32_t t = ttl < MAX_TTL_MS ? ttl : MAX_TTL_MS;
    drive_expiry_ = now + (uint32_t)t;
    drive_active_ = t > 0;
    return {false, ACK_OK};
  }
  if (type == proto::T_ARM || type == proto::T_MODE || type == proto::T_CLAIM) {
    if (n != 1) return {true, ACK_BAD_PAYLOAD};
    const uint8_t b = p[0];
    if (type == proto::T_ARM) return {true, do_arm(now, src, b != 0)};
    if (type == proto::T_MODE) return {true, do_mode(now, src, b)};
    if (owner_ == src) return {true, ACK_OK};
    if (!claim_allowed(now, src, b != 0)) {
      ev("claim refused: phone has priority (use force)");
      return {true, ACK_REFUSED};
    }
    owner_ = src;
    target_[0] = target_[1] = target_[2] = 0.0;
    drive_active_ = false;
    ev("ownership transferred");
    return {true, ACK_OK};
  }
  if (type == proto::T_SKILL) {
    if (n != 4 || p[1] > 1) return {true, ACK_BAD_PAYLOAD};
    const uint8_t id = p[0], action = p[1];
    const int16_t arg = (int16_t)(p[2] | (p[3] << 8));
    if (move_range(id)) {  // crab moves (crab_sim.CrabSim._on_move)
      const moves::MoveDef* m = moves::find(id);
      if (!m) return {true, ACK_UNKNOWN_SKILL};
      if (action == 1 && state_ != S_ACTIVE) {
        snprintf(move_msg_, sizeof move_msg_, "move %s refused: stand up first", m->name);
        ev(move_msg_);
        return {true, ACK_REFUSED};
      }
      if (owner_ == 0 || src != owner_) return {true, ACK_NOT_OWNER};
      move_req_ = true;
      move_id_ = id;
      move_action_ = action;
      move_arg_ = action ? arg : 0;
      return {true, ACK_OK};
    }
    const bool owner_ok = owner_ == 0 || src == owner_;
    if (!skill_known(id)) return {true, (owner_ != 0 && src == owner_) ? (uint8_t)ACK_UNKNOWN_SKILL : (uint8_t)ACK_NOT_OWNER};
    if (!owner_ok) return {true, ACK_NOT_OWNER};
    if (action == 1) {
      if (state_ != S_IDLE || armed_) {
        ev("setup skill refused: disarm first (needs IDLE)");
        return {true, ACK_REFUSED};
      }
      if (skill_busy_) {
        ev("setup skill refused: another skill is running");
        return {true, ACK_REFUSED};
      }
      if (owner_ == 0) owner_ = src;
      skill_busy_ = true;
    }
    skill_req_ = true;
    skill_id_ = id;
    skill_action_ = action;
    skill_arg_ = action ? arg : 0;
    return {true, ACK_OK};
  }
  return {false, ACK_OK};
}

bool Supervisor::take_move_request(uint8_t* id, uint8_t* action, int16_t* arg) {
  if (!move_req_) return false;
  move_req_ = false;
  *id = move_id_;
  *action = move_action_;
  *arg = move_arg_;
  return true;
}

bool Supervisor::take_skill_request(uint8_t* id, uint8_t* action, int16_t* arg) {
  if (!skill_req_) return false;
  skill_req_ = false;
  *id = skill_id_;
  *action = skill_action_;
  *arg = skill_arg_;
  return true;
}

void Supervisor::stood_up() {
  if (state_ == S_ARMED_WAIT && armed_) {
    enter(S_ACTIVE);
    ev("standing: ready to walk");
  }
}

void Supervisor::fault_stop(uint8_t bit, const char* why) {
  const bool had = faults_ & bit;
  faults_ |= bit;
  if (state_ == S_ACTIVE || state_ == S_ARMED_WAIT) {
    armed_ = false;
    request_ = REQ_SIT;
    enter(S_IDLE);
  }
  if (!had) ev(why);
}

void Supervisor::imu_ok(bool ok) {
  if (ok) faults_ &= (uint8_t)~F_IMU;
  else faults_ |= F_IMU;
}

void Supervisor::tick(uint32_t now, double dt, double roll_deg, double pitch_deg, double vbat_mv,
                      const SupConfig& c) {
  if (vbat_mv < LOW_BATT_MV) {
    if (!low_timing_) {
      low_timing_ = true;
      low_since_ = now;
    }
    if (!(faults_ & F_LOW_BATT) && since(now, low_since_) >= LOW_BATT_HOLD_MS) {
      faults_ |= F_LOW_BATT;
      ev("low battery");
    }
  } else {
    low_timing_ = false;
  }
  if (owner_ != 0 && seen_[owner_] && since(now, last_rx_[owner_]) > c.cmd_timeout_ms) {
    if (!(faults_ & F_CMD_TIMEOUT)) ev("command timeout: standing still");
    faults_ |= F_CMD_TIMEOUT;
  }
  const double tilt = fabs(roll_deg) > fabs(pitch_deg) ? fabs(roll_deg) : fabs(pitch_deg);
  if ((state_ == S_ACTIVE || state_ == S_ARMED_WAIT) && tilt > FALL_DEG) {
    faults_ |= F_TILT;
    enter(S_FALLEN);
    request_ = REQ_LIMP;
    ev("fallen: servos off");
  } else if (state_ == S_FALLEN) {
    if (armed_ && tilt < UPRIGHT_DEG) {
      if (!upright_timing_) {
        upright_timing_ = true;
        upright_since_ = now;
      }
      if (since(now, upright_since_) >= REARM_UPRIGHT_MS) {
        faults_ &= (uint8_t)~F_TILT;
        enter(S_ARMED_WAIT);
        request_ = REQ_STAND;
        ev("upright again: standing up");
      }
    } else {
      upright_timing_ = false;
    }
  } else if (state_ == S_CALIBRATING && since(now, cal_until_) >= 0) {
    enter(S_IDLE);
    faults_ &= (uint8_t)~F_IMU;
    ev("IMU calibration done");
  }
  double tgt[3] = {0, 0, 0};
  if (state_ == S_ACTIVE && drive_active_ && since(now, drive_expiry_) < 0 && !(faults_ & F_CMD_TIMEOUT)) {
    tgt[0] = target_[0];
    tgt[1] = target_[1];
    tgt[2] = target_[2];
  } else {
    drive_active_ = false;
  }
  if (faults_ & F_LOW_BATT)
    for (double& x : tgt) x *= LOW_BATT_SPEED_SCALE;
  if (state_ == S_ACTIVE) {
    const double a = LIN_ACCEL_MM_S2 * dt;
    cmd_[0] = approach(cmd_[0], tgt[0], a);
    cmd_[1] = approach(cmd_[1], tgt[1], a);
    cmd_[2] = approach(cmd_[2], tgt[2], ANG_ACCEL_RAD_S2 * 1000.0 * dt);
  } else {
    cmd_[0] = cmd_[1] = cmd_[2] = 0.0;
  }
}

// =============================================================================== motion
const char* motion_name(MotionMode m) {
  switch (m) {
    case MO_LIMP: return "limp";
    case MO_PREPOSE: return "prepose";
    case MO_STANDUP: return "standup";
    case MO_ACTIVE: return "active";
    case MO_STOPPING: return "stopping";
    case MO_SITDOWN: return "sitdown";
  }
  return "?";
}

void Motion::begin(const double q_meas[JOINTS]) {
  mode_ = MO_LIMP;
  mt_ = 0;
  H_ = SIT_HEIGHT_M;
  for (int k = 0; k < JOINTS; ++k) q_cmd_[k] = q_from_[k] = q_meas[k];
  gait_.reset(SIT_HEIGHT_M);
  kin_.neutral(gait_.foot_radius(), SIT_HEIGHT_M, feet_);
}

void Motion::start_move(uint8_t id, int16_t arg) {
  if (mode_ == MO_ACTIVE) moves_.start(id, arg);
}

void Motion::request(Request r, const double q_meas[JOINTS], int gait_param) {
  if (r == REQ_LIMP || r == REQ_STAND) moves_.abort();
  else if (r == REQ_SIT && moves_.busy()) moves_.stop("disarmed");
  if (r == REQ_LIMP) {
    mode_ = MO_LIMP;
  } else if (r == REQ_STAND) {
    mode_ = MO_PREPOSE;
    mt_ = 0.0;
    for (int k = 0; k < JOINTS; ++k) q_from_[k] = q_meas[k];
    gait_.force_gait(gait_param);
    gait_.reset(SIT_HEIGHT_M);
  } else if (r == REQ_SIT) {
    mode_ = (mode_ == MO_ACTIVE) ? MO_STOPPING : MO_SITDOWN;
    mt_ = 0.0;
    H_ = gait_.height();
  }
}

bool Motion::step(double dt, const GaitConfig& cfg, int gait_param, const double cmd[3], double pitch,
                  double roll, const double q_meas[JOINTS]) {
  const double H_sit = SIT_HEIGHT_M;
  const double H_stand = cfg.body_height_mm / 1000.0;
  const double R = gait_.foot_radius();
  bool stood = false;
  double q[JOINTS];
  bool have_q = false;
  if (mode_ == MO_LIMP) {
    for (int k = 0; k < JOINTS; ++k) q_cmd_[k] = q_meas[k];
    return false;
  }
  if (mode_ == MO_PREPOSE) {
    mt_ += dt;
    double q_sit[JOINTS];
    kin_.neutral(R, H_sit, feet_);
    kin_.ik_all(feet_, q_sit);
    const double s = smoothstep(mt_ / PREPOSE_S);
    for (int k = 0; k < JOINTS; ++k) q[k] = q_from_[k] + (q_sit[k] - q_from_[k]) * s;
    have_q = true;
    if (mt_ >= PREPOSE_S) {
      mode_ = MO_STANDUP;
      mt_ = 0.0;
    }
  } else if (mode_ == MO_STANDUP) {
    mt_ += dt;
    const double Hh = H_sit + (H_stand - H_sit) * smoothstep(mt_ / STANDUP_S);
    kin_.neutral(R, Hh, feet_);
    reachable_ = kin_.ik_all(feet_, q);
    have_q = true;
    if (mt_ >= STANDUP_S) {
      gait_.reset(H_stand);
      mode_ = MO_ACTIVE;
      stood = true;
    }
  } else if (mode_ == MO_ACTIVE || mode_ == MO_STOPPING) {
    double vx = 0, vy = 0, w = 0;
    if (mode_ == MO_ACTIVE) {
      gait_.set_gait(gait_param);
      vx = cmd[0] / 1000.0;
      vy = cmd[1] / 1000.0;
      w = cmd[2] / 1000.0;
    }
    const double lg = mode_ == MO_ACTIVE ? LEVEL_GAIN : 0.0;
    if (!(moves_.busy() && moves_.update(dt, cfg, max_turn_mrad_s_, pitch, roll, lg, feet_)))
      gait_.update(dt, vx, vy, w, cfg, pitch, roll, lg, feet_);
    reachable_ = kin_.ik_all(feet_, q);
    have_q = true;
    if (mode_ == MO_STOPPING && gait_.frozen() && !moves_.busy()) {
      mode_ = MO_SITDOWN;
      mt_ = 0.0;
      H_ = gait_.height();
    }
  } else if (mode_ == MO_SITDOWN) {
    mt_ += dt;
    const double Hh = H_ + (H_sit - H_) * smoothstep(mt_ / SITDOWN_S);
    kin_.neutral(R, Hh, feet_);
    reachable_ = kin_.ik_all(feet_, q);
    have_q = true;
    if (mt_ >= SITDOWN_S + 0.2) mode_ = MO_LIMP;
  }
  if (mode_ != MO_ACTIVE && mode_ != MO_STOPPING && moves_.busy()) moves_.abort();
  if (have_q) {
    kin_.clamp_to_limits(q);
    const double st = SERVO_MAX_SPEED * dt;  // goal-position speed limit
    for (int k = 0; k < JOINTS; ++k) q_cmd_[k] += clampd(q[k] - q_cmd_[k], -st, st);
  }
  return stood;
}

void Motion::twist(double out[3]) const {
  if (mode_ == MO_ACTIVE) {
    const double* t = gait_.twist();
    out[0] = t[0];
    out[1] = t[1];
    out[2] = t[2];
  } else {
    out[0] = out[1] = out[2] = 0.0;
  }
}

void Odometry::update(double dt, const double t[3], double yaw_rate_dps) {
  heading_deg += yaw_rate_dps * dt;
  const double hd = heading_deg * M_PI / 180.0;
  x_mm += (t[0] * cos(hd) - t[1] * sin(hd)) * 1000.0 * dt;
  y_mm += (t[0] * sin(hd) + t[1] * cos(hd)) * 1000.0 * dt;
  heading_deg = fmod(heading_deg + 180.0, 360.0);
  if (heading_deg < 0) heading_deg += 360.0;
  heading_deg -= 180.0;
}

}  // namespace crab
