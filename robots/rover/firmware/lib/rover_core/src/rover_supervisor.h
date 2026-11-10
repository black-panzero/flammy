// Rover supervisor on the shared safety core (firmware/common/lib/safety_core),
// mirroring robots/rover/sim/rover_sim.py Supervisor:
//
//   BOOT -> IDLE -(ARM)-> ACTIVE          (MODE 1 = drive, MODE 2 = WHEELS_TEST on a stand)
//   ACTIVE | WHEELS_TEST -(|pitch| or |roll| > fall_angle)-> FALLEN (motors off)
//   FALLEN -(armed, |pitch|,|roll| < fall_angle/2 for 1 s)-> ACTIVE / WHEELS_TEST
//   any -(ESTOP)-> ESTOP (latched; ARM(1) leaves it). MODE 3 -> CALIBRATING -> IDLE
//   Low battery (6.6 V, 2 s, 200 mV hysteresis) halves speed AND turn rate.
//
// STAND -> ACK 1 (no kickstand). SKILL: setup skills 64-66 (rover_skills.h) are accepted only
// while IDLE (disarmed) and one at a time -> ACK 0, queued for the control task; the first sender
// becomes owner if there is none. suspension_check -> ACK 1 + LOG (a manual check on hardware).
// Other ids -> ACK 4. Owner-only (ACK 3) and payload-checked (ACK 2). Pure C++.
#pragma once

#include "safety_core.h"

namespace rover {

constexpr float UPRIGHT_FRACTION = 0.5f;   // upright = |pitch|,|roll| < fall_angle * 0.5
constexpr uint32_t REARM_UPRIGHT_MS = 1000;
constexpr float LOW_BATT_MV = 6600.0f;     // 3.3 V/cell, 2S
constexpr float LOW_BATT_HYST_MV = 200.0f;

class Supervisor : public safety_core::Core {
 public:
  // Control task: pop a SKILL request (action 1 start, 0 stop) accepted by on_robot_frame().
  bool take_skill_request(uint8_t* id, uint8_t* action, int16_t* arg);
  // Control task: the setup skill runner is idle again (allows the next SKILL start).
  void skill_finished() { skill_busy_ = skill_req_; }
  bool skill_busy() const { return skill_busy_; }

 protected:
  bool drive_state(uint8_t st) const override;
  bool fault_stops(uint8_t st) const override;
  void apply_mode_state() override;
  void on_arm(uint32_t now) override;
  void tick_states(const safety_core::TickIn& in, bool imu_valid) override;
  bool calibrate_allowed() const override;
  safety_core::RxResult on_robot_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* p,
                                       size_t len) override;

 private:
  bool skill_req_ = false, skill_busy_ = false;
  uint8_t skill_id_ = 0, skill_action_ = 0;
  int16_t skill_arg_ = 0;
};

// safety_core::Config for the rover from its params (call every tick).
safety_core::Config config_from(float max_speed_mm_s, float max_turn_mrad_s, float max_accel_mm_s2,
                                float cmd_timeout_ms, float fall_angle_deg);

}  // namespace rover
