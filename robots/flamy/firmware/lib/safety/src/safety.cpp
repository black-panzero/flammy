#include "safety.h"

#include <math.h>

#include "fwp1.h"

namespace safety {

using namespace fwp1;

static inline int32_t since(uint32_t now, uint32_t then) { return (int32_t)(now - then); }

static float approach(float x, float target, float max_step) {
  if (x < target) return (target - x > max_step) ? x + max_step : target;
  if (x > target) return (x - target > max_step) ? x - max_step : target;
  return x;
}

void Supervisor::begin(uint32_t now_ms, uint8_t boot_faults) {
  now_ = now_ms;
  faults_ = boot_faults;
  owner_ = 0;
  mode_ = MODE_BALANCE;
  armed_ = false;
  target_v_ = target_w_ = cmd_v_ = cmd_w_ = 0;
  drive_active_ = false;
  imu_ok_since_ = now_ms;
  enter(ST_IDLE);
  event("boot complete");
}

void Supervisor::event(const char* e, int level) {
  event_ = e;
  event_level_ = level;
  ++event_n_;
}

void Supervisor::enter(uint8_t st) {
  if (st == state_) return;
  state_ = st;
  upright_timing_ = false;
  stall_timing_ = false;
  skill_req_ = SK_NONE;
  if (st == ST_BALANCING) reset_req_ = true;
  if (st != ST_BALANCING && st != ST_WHEELS_TEST) {
    cmd_v_ = cmd_w_ = 0;
    target_v_ = target_w_ = 0;
    drive_active_ = false;
  }
}

// BALANCING without resetting the controller (get_up hands over a running balance loop).
void Supervisor::enter_keep(uint8_t st) {
  const bool was = reset_req_;
  enter(st);
  reset_req_ = was;
}

void Supervisor::request_skill(uint8_t id, int16_t arg) {
  skill_req_ = id;
  skill_arg_ = arg;
  ++skill_epoch_;
}

bool Supervisor::lying() const {
  return fabsf(pitch_ - cfg_.pitch_trim_deg) > cfg_.fall_angle_deg;
}

bool Supervisor::parked() const {
  return cfg_.park_pitch_deg < 0.0f && fabsf(pitch_ - cfg_.park_pitch_deg) < PARK_WINDOW_DEG;
}

bool Supervisor::known(uint8_t id) const {
  if (skill_known_) return skill_known_(id);
  return id >= SK_BALANCE && id <= SK_DRIVE_STRAIGHT;
}

void Supervisor::start_getup() {
  getup_tries_ = 0;
  faults_ &= (uint8_t)~F_TILT;
  enter(ST_GETTING_UP);
  request_skill(SK_GET_UP);
  event("getting up");
}

void Supervisor::start_lowering(uint8_t skill, const char* why) {
  enter(ST_LOWERING);
  request_skill(skill);
  event(why);
}

// STAND / SKILL: owner only; with no owner yet the sender becomes it (like ARM).
bool Supervisor::owner_ok(uint32_t now, uint8_t src) {
  if (owner_ == src) return true;
  if (owner_ == 0 && claim_allowed(now, src, false)) {
    owner_ = src;
    return true;
  }
  return false;
}

void Supervisor::disarm_to(uint8_t st) {
  armed_ = false;
  enter(st);
}

bool Supervisor::motors_enabled() const {
  return state_ == ST_BALANCING || state_ == ST_WHEELS_TEST || state_ == ST_GETTING_UP ||
         state_ == ST_LOWERING;
}
bool Supervisor::balancing() const { return state_ == ST_BALANCING; }
bool Supervisor::wheels_test() const { return state_ == ST_WHEELS_TEST; }

bool Supervisor::seen_recently(uint32_t now, uint8_t src, uint32_t window_ms) const {
  if (src > 5 || !seen_[src]) return false;
  return since(now, last_rx_[src]) < (int32_t)window_ms;
}

bool Supervisor::claim_allowed(uint32_t now, uint8_t src, bool force) const {
  if (force) return true;
  if (src == SRC_PHONE) return true;
  // Phone priority: a non-phone claim is refused while the phone is active.
  return !seen_recently(now, SRC_PHONE, PHONE_PRIORITY_MS);
}

// Put the robot in the state that matches (mode, armed). Never leaves ESTOP.
void Supervisor::apply_mode_state() {
  if (state_ == ST_ESTOP || state_ == ST_CALIBRATING) return;
  if (!armed_) {
    enter(ST_IDLE);
    return;
  }
  switch (mode_) {
    case MODE_BALANCE:
      if (state_ != ST_BALANCING && state_ != ST_FALLEN && state_ != ST_GETTING_UP &&
          state_ != ST_LOWERING && state_ != ST_RESTING)
        enter(ST_ARMED_WAIT);
      break;
    case MODE_WHEELS_TEST:
      enter(ST_WHEELS_TEST);
      break;
    default:
      disarm_to(ST_IDLE);
      break;
  }
}

RxResult Supervisor::do_arm(uint32_t now, uint8_t src, uint8_t on) {
  if (!on) {
    if (owner_ != 0 && owner_ != src) return {true, ACK_NOT_OWNER};
    if (state_ == ST_ESTOP) {
      armed_ = false;  // stays latched in ESTOP until ARM(1)
      return {true, ACK_OK};
    }
    if (state_ == ST_CALIBRATING) return {true, ACK_OK};
    armed_ = false;
    if (state_ == ST_BALANCING && cfg_.stand_auto) {
      start_lowering(SK_REST_DOWN, "disarmed: resting down on the stand");
    } else if (state_ == ST_GETTING_UP) {
      start_lowering(SK_CATCH, "get-up aborted: back onto the stand");
    } else if (state_ == ST_LOWERING || state_ == ST_RESTING) {
      event("disarmed");
    } else if (state_ == ST_FALLEN) {
      faults_ &= (uint8_t)~F_TILT;
      disarm_to(ST_IDLE);
      event("disarmed: idle");
    } else {
      disarm_to(ST_IDLE);
      event("disarmed");
    }
    return {true, ACK_OK};
  }
  // ARM(1)
  if (owner_ != src) {
    if (owner_ != 0 && !claim_allowed(now, src, false)) {
      event("arm refused: phone has priority");
      return {true, ACK_NOT_OWNER};
    }
    owner_ = src;
  }
  if (faults_ & (F_IMU | F_MOTOR)) {
    event("arm refused: IMU/motor fault");
    return {true, ACK_REFUSED};
  }
  if (faults_ & F_LOW_BATT) {
    event("arm refused: low battery");
    return {true, ACK_REFUSED};
  }
  if (state_ == ST_CALIBRATING) {
    event("arm refused: calibrating");
    return {true, ACK_REFUSED};
  }
  faults_ &= (uint8_t) ~(F_TILT | F_CMD_TIMEOUT | F_BROWNOUT);
  if (mode_ != MODE_BALANCE && mode_ != MODE_WHEELS_TEST) mode_ = MODE_BALANCE;
  const bool was_armed = armed_;
  armed_ = true;
  if (state_ == ST_ESTOP) state_ = ST_IDLE;  // ARM is the only way out of ESTOP
  const bool lying_rest =
      state_ == ST_RESTING || (state_ == ST_FALLEN && lying()) || (state_ == ST_IDLE && (lying() || parked()));
  if (mode_ == MODE_BALANCE && cfg_.getup_enable && lying_rest) {
    start_getup();
    return {true, ACK_OK};
  }
  if (state_ == ST_LOWERING) {  // finish lowering, then get straight back up
    if (!was_armed) event("armed: getting up once resting");
    return {true, ACK_OK};
  }
  apply_mode_state();
  event("armed");
  return {true, ACK_OK};
}

RxResult Supervisor::do_mode(uint32_t now, uint8_t src, uint8_t m) {
  (void)now;
  if (m > MODE_CALIBRATE_IMU) return {true, ACK_BAD_PAYLOAD};
  if (owner_ != 0 && owner_ != src) return {true, ACK_NOT_OWNER};
  if (state_ == ST_GETTING_UP || state_ == ST_LOWERING) {
    event("mode refused: skill running");
    return {true, ACK_REFUSED};
  }
  if (m == MODE_CALIBRATE_IMU) {
    if (state_ == ST_BALANCING || state_ == ST_ESTOP) {
      event("calibrate refused: disarm first");
      return {true, ACK_REFUSED};
    }
    mode_ = m;
    armed_ = false;
    enter(ST_CALIBRATING);
    event("calibrating IMU: keep the robot still");
    return {true, ACK_OK};
  }
  if (state_ == ST_CALIBRATING) return {true, ACK_REFUSED};
  if (m == MODE_WHEELS_TEST &&
      (state_ == ST_BALANCING || state_ == ST_FALLEN || state_ == ST_RESTING)) {
    event("wheels test refused while balancing: disarm first");
    return {true, ACK_REFUSED};
  }
  mode_ = m;
  if (m == MODE_IDLE) armed_ = false;
  apply_mode_state();
  return {true, ACK_OK};
}

RxResult Supervisor::do_stand(uint32_t now, uint8_t src, const uint8_t* p, size_t len) {
  Stand st;
  if (!parse_stand(p, len, &st)) return {true, ACK_BAD_PAYLOAD};
  if (st.mode > STAND_AUTO || st.which > STAND_BOTH ||
      !(st.angle_cdeg == 0 || (st.angle_cdeg >= 100 && st.angle_cdeg <= 6000)))
    return {true, ACK_BAD_PAYLOAD};
  if (!owner_ok(now, src)) return {true, ACK_NOT_OWNER};
  if (state_ == ST_ESTOP) return {true, ACK_REFUSED};
  if (st.which == STAND_FRONT && !cfg_.front_stand) {
    event("stand refused: no front stand");
    return {true, ACK_REFUSED};
  }
  if (st.mode == STAND_STOW &&
      (state_ == ST_RESTING || state_ == ST_LOWERING || state_ == ST_GETTING_UP)) {
    event("stand stow refused: the robot is resting on it");
    return {true, ACK_REFUSED};
  }
  for (uint8_t i = 0; i < 2; ++i) {
    const bool hit = i == 0 ? st.which != STAND_FRONT : (st.which != STAND_REAR && cfg_.front_stand);
    if (!hit) continue;
    stand_override_[i] = st.mode;
    stand_rest_override_[i] = st.angle_cdeg / 100.0f;
  }
  if (st.which == STAND_FRONT)
    event(st.mode == STAND_STOW ? "front stand: stow" : st.mode == STAND_DEPLOY ? "front stand: deploy" : "front stand: auto");
  else
    event(st.mode == STAND_STOW ? "stand: stow" : st.mode == STAND_DEPLOY ? "stand: deploy" : "stand: auto");
  return {true, ACK_OK};
}

RxResult Supervisor::do_skill(uint32_t now, uint8_t src, const uint8_t* p, size_t len) {
  Skill sk;
  if (!parse_skill(p, len, &sk)) return {true, ACK_BAD_PAYLOAD};
  if (!owner_ok(now, src)) return {true, ACK_NOT_OWNER};
  if (sk.skill_id == SK_CATCH || !known(sk.skill_id)) return {true, ACK_UNKNOWN_SKILL};
  if (sk.action == 0) {
    if (skill_req_ == sk.skill_id && state_ == ST_BALANCING) {
      skill_req_ = SK_NONE;
      event("skill stopped");
    } else if (state_ == ST_GETTING_UP && sk.skill_id == SK_GET_UP) {
      return do_arm(now, src, 0);
    } else if (state_ == ST_LOWERING) {
      return {true, ACK_REFUSED};
    }
    return {true, ACK_OK};
  }
  if (sk.action != 1) return {true, ACK_BAD_PAYLOAD};
  if (sk.skill_id == SK_BALANCE) return do_arm(now, src, 1);
  if (sk.skill_id == SK_GET_UP) {
    if (state_ == ST_BALANCING || state_ == ST_GETTING_UP) return {true, ACK_OK};
    if (state_ == ST_ESTOP || state_ == ST_CALIBRATING || (faults_ & (F_IMU | F_MOTOR | F_LOW_BATT)))
      return {true, ACK_REFUSED};
    if (state_ == ST_RESTING || state_ == ST_FALLEN || lying() || (state_ == ST_IDLE && parked())) {
      armed_ = true;
      mode_ = MODE_BALANCE;
      start_getup();
      return {true, ACK_OK};
    }
    return {true, ACK_REFUSED};
  }
  if (state_ != ST_BALANCING) return {true, ACK_REFUSED};
  if (sk.skill_id == SK_REST_DOWN) {
    armed_ = false;
    start_lowering(SK_REST_DOWN, "resting down on the stand");
    return {true, ACK_OK};
  }
  request_skill(sk.skill_id, sk.arg);
  target_v_ = target_w_ = 0;
  drive_active_ = false;
  event("skill started");
  return {true, ACK_OK};
}

RxResult Supervisor::on_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* p,
                              size_t len) {
  now_ = now;
  // ESTOP from ANY source always wins, even unknown/robot src ids.
  if (type == T_ESTOP) {
    armed_ = false;
    enter(ST_ESTOP);
    event("ESTOP");
    if (src <= 5) {
      last_rx_[src] = now;
      seen_[src] = true;
    }
    return {true, ACK_OK};
  }
  if (!src_is_client(src)) return {false, ACK_REFUSED};
  last_rx_[src] = now;
  seen_[src] = true;
  if (src == owner_) faults_ &= (uint8_t)~F_CMD_TIMEOUT;

  switch (type) {
    case T_DRIVE:
    case T_DRIVE3: {
      // DRIVE3 (holonomic) is accepted as DRIVE: vx -> v, w -> w; Flamy cannot strafe, so vy is ignored.
      Drive d;
      if (type == T_DRIVE3) {
        Drive3 d3;
        if (!parse_drive3(p, len, &d3)) return {true, ACK_BAD_PAYLOAD};
        d.v_mm_s = d3.vx_mm_s;
        d.w_mrad_s = d3.w_mrad_s;
        d.ttl_ms = d3.ttl_ms;
      } else if (!parse_drive(p, len, &d)) {
        return {true, ACK_BAD_PAYLOAD};
      }
      if (owner_ == 0 || src != owner_) return {true, ACK_NOT_OWNER};
      if (state_ == ST_ESTOP) return {false, ACK_REFUSED};
      const float vmax = cfg_.max_speed_mm_s, wmax = cfg_.max_turn_mrad_s;
      float v = d.v_mm_s, w = d.w_mrad_s;
      target_v_ = v > vmax ? vmax : (v < -vmax ? -vmax : v);
      target_w_ = w > wmax ? wmax : (w < -wmax ? -wmax : w);
      uint32_t ttl = d.ttl_ms > MAX_TTL_MS ? MAX_TTL_MS : d.ttl_ms;
      drive_expiry_ms_ = now + ttl;
      drive_active_ = ttl > 0;
      if ((d.v_mm_s || d.w_mrad_s) && state_ == ST_BALANCING && skill_req_ >= SK_TURN_LEFT) {
        skill_req_ = SK_NONE;  // the operator takes over from a motion skill
        event("skill cancelled by DRIVE");
      }
      return {false, ACK_OK};  // DRIVE is not ACKed on success (rate)
    }
    case T_STAND:
      return do_stand(now, src, p, len);
    case T_SKILL:
      return do_skill(now, src, p, len);
    case T_ARM: {
      uint8_t on;
      if (!parse_u8(p, len, &on)) return {true, ACK_BAD_PAYLOAD};
      return do_arm(now, src, on);
    }
    case T_MODE: {
      uint8_t m;
      if (!parse_u8(p, len, &m)) return {true, ACK_BAD_PAYLOAD};
      return do_mode(now, src, m);
    }
    case T_CLAIM: {
      uint8_t force;
      if (!parse_u8(p, len, &force)) return {true, ACK_BAD_PAYLOAD};
      if (owner_ == src) return {true, ACK_OK};
      if (!claim_allowed(now, src, force != 0)) {
        event("claim refused: phone has priority (use force)");
        return {true, ACK_REFUSED};
      }
      owner_ = src;
      target_v_ = target_w_ = 0;  // new owner starts from a standstill command
      drive_active_ = false;
      event("ownership transferred");
      return {true, ACK_OK};
    }
    default:
      return {false, ACK_OK};  // HEARTBEAT, HELLO, PARAM_*, ...: activity only
  }
}

void Supervisor::calibration_done(bool ok) {
  if (state_ != ST_CALIBRATING) return;
  mode_ = MODE_BALANCE;
  state_ = ST_IDLE;  // direct: enter() would be a no-op guard otherwise fine
  armed_ = false;
  if (ok) {
    faults_ &= (uint8_t)~F_IMU;
    event("IMU calibration done");
  } else {
    event("IMU calibration failed: robot moved", EVENT_WARN);
  }
}

void Supervisor::skill_finished(uint8_t id, bool ok) {
  if (id != skill_req_ || id == SK_NONE) return;
  if (id == SK_GET_UP && state_ == ST_GETTING_UP) {
    if (ok) {
      armed_ = true;
      faults_ &= (uint8_t)~F_TILT;
      enter_keep(ST_BALANCING);
      event("got up: balancing");
      return;
    }
    ++getup_tries_;
    if (getup_tries_ < cfg_.getup_max_tries) {
      ++skill_epoch_;  // same skill again
      event("get-up attempt failed: retrying", EVENT_WARN);
    } else {
      armed_ = false;
      faults_ |= F_TILT;
      enter(ST_FALLEN);
      event("get-up failed after max tries: help me up", EVENT_WARN);
    }
    return;
  }
  if ((id == SK_REST_DOWN || id == SK_CATCH) && state_ == ST_LOWERING) {
    if (ok) {
      if (armed_ && cfg_.getup_enable) {
        start_getup();
      } else {
        armed_ = false;
        enter(ST_RESTING);
        event("resting on the stand");
      }
    } else if (id == SK_REST_DOWN) {
      request_skill(SK_CATCH);
      event("rest-down lost the body: catching", EVENT_WARN);
    } else {
      armed_ = false;
      faults_ |= F_TILT;
      enter(ST_FALLEN);
      event("fallen: not on the stand", EVENT_WARN);
    }
    return;
  }
  if (state_ == ST_BALANCING) {
    skill_req_ = SK_NONE;
    event(ok ? "skill done" : "skill failed");
  }
}

void Supervisor::tick(const TickIn& in) {
  const uint32_t now = in.now_ms;
  now_ = now;
  if (state_ == ST_BOOT) return;
  pitch_ = in.pitch_deg;
  const float dt = (in.dt > 0 && in.dt < 0.1f) ? in.dt : 0.005f;

  // --- motor fault: disarms. An init failure never clears; a control-loop stall (comms watchdog) clears once the
  //     loop runs again, and the robot stays disarmed until the next ARM.
  if (!in.motor_ok) {
    if (!(faults_ & F_MOTOR)) event("motor driver fault");
    faults_ |= F_MOTOR;
    if (motors_enabled() || state_ == ST_ARMED_WAIT || state_ == ST_FALLEN || state_ == ST_RESTING)
      disarm_to(ST_IDLE);
  } else if (faults_ & F_MOTOR) {
    faults_ &= (uint8_t)~F_MOTOR;
    event("motor driver fault cleared");
  }

  // --- IMU health
  if (!in.imu_ok) {
    imu_ok_since_ = now;
    if (++imu_fail_ >= IMU_FAIL_TICKS) {
      if (!(faults_ & F_IMU)) event("IMU fault: motors off");
      faults_ |= F_IMU;
      if (motors_enabled() || state_ == ST_ARMED_WAIT || state_ == ST_FALLEN)
        disarm_to(ST_IDLE);
    }
  } else {
    imu_fail_ = 0;
    if ((faults_ & F_IMU) && since(now, imu_ok_since_) >= (int32_t)IMU_RECOVER_MS)
      faults_ &= (uint8_t)~F_IMU;
  }
  const bool imu_valid = imu_fail_ == 0;

  // --- battery (ignored when no battery is sensed, e.g. USB bench power)
  if (in.vbat_mv >= VBAT_PRESENT_MV) {
    if (in.vbat_mv < cfg_.vbat_low_mv) {
      high_timing_ = false;
      if (!low_timing_) { low_timing_ = true; low_since_ = now; }
      if (!(faults_ & F_LOW_BATT) && since(now, low_since_) >= (int32_t)LOW_BATT_HOLD_MS) {
        faults_ |= F_LOW_BATT;
        event("low battery", EVENT_WARN);
      }
    } else if (in.vbat_mv > cfg_.vbat_low_mv + LOW_BATT_HYST_MV) {
      low_timing_ = false;
      if (!high_timing_) { high_timing_ = true; high_since_ = now; }
      if ((faults_ & F_LOW_BATT) && since(now, high_since_) >= (int32_t)LOW_BATT_HOLD_MS)
        faults_ &= (uint8_t)~F_LOW_BATT;
    }
  } else {
    low_timing_ = high_timing_ = false;
  }

  // --- command timeout (owner silent)
  if (owner_ != 0 && seen_[owner_] &&
      since(now, last_rx_[owner_]) > (int32_t)cfg_.cmd_timeout_ms) {
    if (!(faults_ & F_CMD_TIMEOUT)) event("command timeout: setpoint 0");
    faults_ |= F_CMD_TIMEOUT;
  }

  // --- state transitions driven by pitch
  const float tilt_from_trim = fabsf(in.pitch_deg - cfg_.pitch_trim_deg);
  const bool upright = imu_valid && tilt_from_trim < UPRIGHT_DEG;
  switch (state_) {
    case ST_ARMED_WAIT:
      if (cfg_.getup_enable && lying()) {  // armed while held, but it fell back over: get up by itself
        start_getup();
      } else if (imu_valid && tilt_from_trim <= fminf(ARM_SELF_START_DEG, cfg_.fall_angle_deg)) {
        // within reach of the balance loop: start now, it rights the body itself (no lifting, no wheel spin)
        enter(ST_BALANCING);
        event("balancing");
      }
      break;
    case ST_BALANCING:
      if (in.duty >= 0.0f && fabsf(in.duty) >= STALL_DUTY) {
        if (!stall_timing_) {
          stall_timing_ = true;
          stall_since_ = now;
          stall_pmin_ = stall_pmax_ = in.pitch_deg;
        }
        stall_pmin_ = fminf(stall_pmin_, in.pitch_deg);
        stall_pmax_ = fmaxf(stall_pmax_, in.pitch_deg);
        if (stall_pmax_ - stall_pmin_ > STALL_PITCH_DEG) {  // the body moves: the wheels are doing something
          stall_since_ = now;
          stall_pmin_ = stall_pmax_ = in.pitch_deg;
        } else if (since(now, stall_since_) >= (int32_t)STALL_MS) {
          disarm_to(ST_IDLE);
          event("wheels not moving at full power: motors off (check the motor battery and wires)", EVENT_WARN);
          break;
        }
      } else {
        stall_timing_ = false;
      }
      if (fabsf(in.pitch_deg) > cfg_.fall_angle_deg) {
        faults_ |= F_TILT;
        if (cfg_.stand_auto) {
          armed_ = false;
          start_lowering(SK_CATCH, "fallen: catching on the stand");
        } else {
          enter(ST_FALLEN);
          event("fallen: motors off");
        }
      }
      break;
    case ST_FALLEN:
      if (upright) {
        if (!upright_timing_) { upright_timing_ = true; upright_since_ = now; }
        if (since(now, upright_since_) >= (int32_t)REARM_UPRIGHT_MS) {
          faults_ &= (uint8_t)~F_TILT;
          if (armed_) {
            enter(ST_BALANCING);
            event("recovered: balancing");
          } else {
            disarm_to(ST_IDLE);
            event("upright again: idle");
          }
        }
      } else {
        upright_timing_ = false;
      }
      break;
    default:
      break;
  }

  // --- setpoint: TTL / timeout -> 0, then ramp
  float tv = 0, tw = 0;
  const bool active = state_ == ST_BALANCING || state_ == ST_WHEELS_TEST;
  if (active && drive_active_ && since(now, drive_expiry_ms_) < 0 &&
      !(faults_ & F_CMD_TIMEOUT)) {
    tv = target_v_;
    tw = target_w_;
  } else {
    drive_active_ = false;
  }
  if (faults_ & F_LOW_BATT) tv *= LOW_BATT_SPEED_SCALE;
  if (active) {
    cmd_v_ = approach(cmd_v_, tv, cfg_.max_accel_mm_s2 * dt);
    cmd_w_ = approach(cmd_w_, tw, cfg_.max_turn_mrad_s * TURN_RAMP_PER_S * dt);
  } else {
    cmd_v_ = cmd_w_ = 0;
  }
}

}  // namespace safety
