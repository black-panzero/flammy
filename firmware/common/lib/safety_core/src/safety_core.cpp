#include "safety_core.h"

#include <math.h>

#include "fwp1.h"

namespace safety_core {

using namespace fwp1;

static inline int32_t since(uint32_t now, uint32_t then) { return (int32_t)(now - then); }

void Core::begin(uint32_t now_ms, uint8_t boot_faults) {
  now_ = now_ms;
  faults_ = boot_faults;
  owner_ = 0;
  mode_ = MODE_BALANCE;
  armed_ = false;
  target_v_ = target_w_ = cmd_v_ = cmd_w_ = 0;
  drive_active_ = false;
  auto_active_ = false;
  imu_ok_since_ = now_ms;
  enter(ST_IDLE);
  event("boot complete");
}

void Core::event(const char* e) {
  event_ = e;
  ++event_n_;
}

void Core::enter(uint8_t st) {
  if (st == state_) return;
  state_ = st;
  upright_timing_ = false;
  if (drive_state(st)) {
    reset_req_ = true;
  } else {
    cmd_v_ = cmd_w_ = 0;
    target_v_ = target_w_ = 0;
    drive_active_ = false;
    auto_active_ = false;
  }
  on_enter(st);
}

void Core::disarm_to(uint8_t st) {
  armed_ = false;
  enter(st);
}

bool Core::calibration_requested() const { return state_ == ST_CALIBRATING; }

bool Core::seen_recently(uint32_t now, uint8_t src, uint32_t window_ms) const {
  if (src > MAX_SRC || !seen_[src]) return false;
  return since(now, last_rx_[src]) < (int32_t)window_ms;
}

bool Core::claim_allowed(uint32_t now, uint8_t src, bool force) const {
  if (force) return true;
  if (src == SRC_PHONE) return true;
  // Phone priority: a non-phone claim is refused while the phone is active.
  return !seen_recently(now, SRC_PHONE, PHONE_PRIORITY_MS);
}

RxResult Core::do_arm(uint32_t now, uint8_t src, uint8_t on) {
  if (!on) {
    if (owner_ != 0 && owner_ != src) return {true, ACK_NOT_OWNER};
    if (state_ == ST_ESTOP) {
      armed_ = false;  // stays latched in ESTOP until ARM(1)
      return {true, ACK_OK};
    }
    if (state_ == ST_CALIBRATING) return {true, ACK_OK};
    on_disarm(now);
    event("disarmed");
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
  armed_ = true;
  if (state_ == ST_ESTOP) state_ = ST_IDLE;  // ARM is the only way out of ESTOP
  on_arm(now);
  event("armed");
  return {true, ACK_OK};
}

RxResult Core::do_mode(uint32_t now, uint8_t src, uint8_t m) {
  (void)now;
  if (m > MODE_CALIBRATE_IMU) return {true, ACK_BAD_PAYLOAD};
  if (owner_ != 0 && owner_ != src) return {true, ACK_NOT_OWNER};
  if (m == MODE_CALIBRATE_IMU) {
    if (!calibrate_allowed()) {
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
  if (const char* why = mode_refusal(m)) {
    event(why);
    return {true, ACK_REFUSED};
  }
  mode_ = m;
  if (m == MODE_IDLE) armed_ = false;
  apply_mode_state();
  return {true, ACK_OK};
}

RxResult Core::on_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* p, size_t len) {
  now_ = now;
  // ESTOP from ANY source always wins, even unknown/robot src ids.
  if (type == T_ESTOP) {
    armed_ = false;
    enter(ST_ESTOP);
    on_estop();
    event("ESTOP");
    if (src <= MAX_SRC) {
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
      // DRIVE3 (holonomic) is accepted as DRIVE: vx -> v, w -> w. Robots that
      // can strafe read vy themselves (on_robot_frame is not involved).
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
      on_owner_drive();
      return {false, ACK_OK};  // DRIVE is not ACKed on success (rate)
    }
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
    case T_HEARTBEAT:
    case T_HELLO:
    case T_PARAM_SET:
    case T_PARAM_GET:
    case T_PARAM_SAVE:
    case T_WIFI_SET:
    case T_EMOTE_LED:
      return {false, ACK_OK};  // activity only; comms answers these
    default:
      return on_robot_frame(now, src, type, p, len);
  }
}

void Core::calibration_done(bool ok) {
  if (state_ != ST_CALIBRATING) return;
  mode_ = MODE_BALANCE;
  armed_ = false;
  enter(ST_IDLE);
  if (ok) {
    faults_ &= (uint8_t)~F_IMU;
    event("IMU calibration done");
  } else {
    event("IMU calibration failed: robot moved");
  }
}

void Core::tick(const TickIn& in) {
  const uint32_t now = in.now_ms;
  now_ = now;
  if (state_ == ST_BOOT) return;
  const float dt = (in.dt > 0 && in.dt < 0.1f) ? in.dt : 0.005f;

  // --- motor fault (init failure / stall watchdog) is permanent
  if (!in.motor_ok) {
    if (!(faults_ & F_MOTOR)) event("motor driver fault");
    faults_ |= F_MOTOR;
    if (fault_stops(state_)) disarm_to(ST_IDLE);
  }

  // --- IMU health
  if (!in.imu_ok) {
    imu_ok_since_ = now;
    if (++imu_fail_ >= IMU_FAIL_TICKS) {
      if (!(faults_ & F_IMU)) event("IMU fault: motors off");
      faults_ |= F_IMU;
      if (fault_stops(state_)) disarm_to(ST_IDLE);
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
        event("low battery");
      }
    } else if (in.vbat_mv > cfg_.vbat_low_mv + cfg_.low_batt_hyst_mv) {
      low_timing_ = false;
      if (!high_timing_) { high_timing_ = true; high_since_ = now; }
      if ((faults_ & F_LOW_BATT) && since(now, high_since_) >= (int32_t)LOW_BATT_HOLD_MS)
        faults_ &= (uint8_t)~F_LOW_BATT;
    }
  } else {
    low_timing_ = high_timing_ = false;
  }

  // --- command timeout (owner silent)
  if (owner_ != 0 && seen_[owner_] && since(now, last_rx_[owner_]) > (int32_t)cfg_.cmd_timeout_ms) {
    if (!(faults_ & F_CMD_TIMEOUT)) event("command timeout: setpoint 0");
    faults_ |= F_CMD_TIMEOUT;
  }

  // --- robot-specific transitions
  tick_states(in, imu_valid);

  // --- setpoint: autonomous skill, else DRIVE within ttl; timeout -> 0; then ramp
  float tv = 0, tw = 0;
  const bool active = motors_enabled();
  const bool timeout = (faults_ & F_CMD_TIMEOUT) != 0;
  if (active && drive_active_ && since(now, drive_expiry_ms_) < 0 && !timeout) {
    tv = target_v_;
    tw = target_w_;
  } else {
    drive_active_ = false;
  }
  if (active && auto_active_ && !timeout) {
    tv = auto_v_;
    tw = auto_w_;
  }
  if (faults_ & F_LOW_BATT) {
    tv *= LOW_BATT_SPEED_SCALE;
    if (cfg_.low_batt_scales_turn) tw *= LOW_BATT_SPEED_SCALE;
  }
  if (active) {
    cmd_v_ = approach(cmd_v_, tv, cfg_.max_accel_mm_s2 * dt);
    cmd_w_ = approach(cmd_w_, tw, cfg_.max_turn_mrad_s * TURN_RAMP_PER_S * dt);
  } else {
    cmd_v_ = cmd_w_ = 0;
  }
}

}  // namespace safety_core
