#include "rover_supervisor.h"

#include <math.h>

#include "fwp1.h"
#include "rover_skills.h"

namespace rover {

using namespace fwp1;

bool Supervisor::drive_state(uint8_t st) const { return st == ST_ACTIVE || st == ST_WHEELS_TEST; }
bool Supervisor::fault_stops(uint8_t st) const { return drive_state(st) || st == ST_FALLEN; }

bool Supervisor::calibrate_allowed() const {
  return state_ != ST_ACTIVE && state_ != ST_WHEELS_TEST && state_ != ST_ESTOP;
}

void Supervisor::apply_mode_state() {
  if (state_ == ST_ESTOP || state_ == ST_CALIBRATING) return;
  if (!armed_) enter(ST_IDLE);
  else if (mode_ == MODE_WHEELS_TEST) enter(ST_WHEELS_TEST);
  else if (state_ != ST_FALLEN) enter(ST_ACTIVE);
}

void Supervisor::on_arm(uint32_t) {
  if (state_ == ST_FALLEN) enter(ST_IDLE);  // ARM from FALLEN: re-arm right away (sim)
  apply_mode_state();
}

void Supervisor::tick_states(const safety_core::TickIn& in, bool imu_valid) {
  const float fa = cfg_.fall_angle_deg;
  const float ap = fabsf(in.pitch_deg), ar = fabsf(in.roll_deg);
  const bool tilted = imu_valid && (ap > fa || ar > fa);
  const bool upright = imu_valid && ap < fa * UPRIGHT_FRACTION && ar < fa * UPRIGHT_FRACTION;
  if (drive_state(state_) && tilted) {
    faults_ |= F_TILT;
    enter(ST_FALLEN);
    event("fallen: motors off");
  } else if (state_ == ST_FALLEN) {
    if (armed_ && upright) {
      if (!upright_timing_) { upright_timing_ = true; upright_since_ = in.now_ms; }
      if ((int32_t)(in.now_ms - upright_since_) >= (int32_t)REARM_UPRIGHT_MS) {
        faults_ &= (uint8_t)~F_TILT;
        enter(mode_ == MODE_WHEELS_TEST ? ST_WHEELS_TEST : ST_ACTIVE);
        event("upright again: active");
      }
    } else {
      upright_timing_ = false;
    }
  }
}

safety_core::RxResult Supervisor::on_robot_frame(uint32_t, uint8_t src, uint8_t type, const uint8_t* p,
                                                 size_t len) {
  if (type == T_STAND) {
    Stand s;
    if (!parse_stand(p, len, &s) || s.mode > STAND_AUTO) return {true, ACK_BAD_PAYLOAD};
    if (!is_owner(src)) return {true, ACK_NOT_OWNER};
    event("stand refused: the rover has no kickstand");
    return {true, ACK_REFUSED};
  }
  if (type == T_SKILL) {
    Skill k;
    if (!parse_skill(p, len, &k) || k.action > 1 /* start */) return {true, ACK_BAD_PAYLOAD};
    if (!rover_skills::known(k.skill_id)) return {true, is_owner(src) ? (uint8_t)ACK_UNKNOWN_SKILL : (uint8_t)ACK_NOT_OWNER};
    if (owner_ != 0 && src != owner_) return {true, ACK_NOT_OWNER};
    if (k.action == 0) {  // stop: always accepted (a no-op when nothing runs)
      skill_req_ = true;
      skill_id_ = k.skill_id;
      skill_action_ = 0;
      skill_arg_ = 0;
      return {true, ACK_OK};
    }
    if (k.skill_id == rover_skills::SUSPENSION_CHECK) {
      event(rover_skills::SUSPENSION_MANUAL);
      return {true, ACK_REFUSED};
    }
    if (state_ != ST_IDLE) {
      event("setup skill refused: disarm first (needs IDLE)");
      return {true, ACK_REFUSED};
    }
    if (skill_busy_) {
      event("setup skill refused: another skill is running");
      return {true, ACK_REFUSED};
    }
    if (owner_ == 0) owner_ = src;
    skill_req_ = skill_busy_ = true;
    skill_id_ = k.skill_id;
    skill_action_ = 1;
    skill_arg_ = k.arg;
    return {true, ACK_OK};
  }
  return {false, ACK_OK};
}

bool Supervisor::take_skill_request(uint8_t* id, uint8_t* action, int16_t* arg) {
  if (!skill_req_) return false;
  skill_req_ = false;
  *id = skill_id_;
  *action = skill_action_;
  *arg = skill_arg_;
  return true;
}

safety_core::Config config_from(float max_speed, float max_turn, float max_accel, float cmd_timeout,
                                float fall_angle) {
  safety_core::Config c;
  c.max_speed_mm_s = max_speed;
  c.max_turn_mrad_s = max_turn;
  c.max_accel_mm_s2 = max_accel;
  c.cmd_timeout_ms = cmd_timeout;
  c.fall_angle_deg = fall_angle;
  c.vbat_low_mv = LOW_BATT_MV;
  c.low_batt_hyst_mv = LOW_BATT_HYST_MV;
  c.low_batt_scales_turn = true;
  c.pitch_trim_deg = 0;
  return c;
}

}  // namespace rover
