#include "rover_supervisor.h"

#include <math.h>

#include "fwp1.h"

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
    if (!is_owner(src)) return {true, ACK_NOT_OWNER};
    return {true, ACK_UNKNOWN_SKILL};
  }
  return {false, ACK_OK};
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
