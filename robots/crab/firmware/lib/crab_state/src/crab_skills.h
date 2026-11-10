// Crab setup skills (robot.yaml `skills:`, PROTOCOL.md "Setup skills"), mirroring
// robots/crab/sim/crab_sim.py CrabSim._sk_*:
//   64 imu_check   1 s still check (setup_skills::ImuCheck)
//   65 servo_scan  ping ids 1-18 on the STS bus (one per control tick) and read position, voltage
//                  and temperature: "servo id=7 joint=leg2_coxa pos=2048 deg=+0.0 volt=12.1 temp=31 ok"
//   66 zero_pose   torque on, every joint to 0 (legs straight and flat) over 1.5 s for fitting the
//                  horns; reports done, then holds for arg s (default 60) or until SKILL stop
//   67 stand_test  stand up (Motion REQ_STAND), hold 3 s, sit (REQ_SIT); PASS when it got up, stayed
//                  level (< 10 deg) and the IK stayed reachable
// The supervisor accepts / refuses the SKILL frame; the control task runs the Runner every tick
// and gives it the bus through ServoReader. Pure C++, no Arduino.
#pragma once

#include <stdint.h>

#include "crab_state.h"
#include "setup_skills.h"

namespace crab {

const char* skill_name(uint8_t id);

struct ServoReading {
  int pos;       // steps 0..4095
  float volt;    // V
  int temp_c;
  uint8_t error; // servo status byte
};

class ServoReader {
 public:
  virtual ~ServoReader() {}
  virtual bool read(uint8_t id, ServoReading* r) = 0;  // ping + feedback; false = no answer
};

struct SkillIn {
  uint32_t now_ms;
  setup_skills::ImuSample imu;
  const double* q_meas;  // JOINTS measured angles (rad)
  MotionMode motion;
  bool reachable;
};

struct SkillOut {
  bool hold_joints;      // drive the servos to q (overrides the limp motion layer)
  double q[JOINTS];
  Request request;       // REQ_STAND / REQ_SIT for the motion layer (REQ_NONE otherwise)
};

constexpr uint32_t ZERO_MOVE_MS = 1500;
constexpr uint32_t ZERO_SETTLE_MS = 300;
constexpr int ZERO_HOLD_DEFAULT_S = 60;
constexpr double ZERO_MAX_ERR_DEG = 5.0;
constexpr uint32_t STAND_HOLD_MS = 3000;
constexpr uint32_t STAND_UP_TIMEOUT_MS = 6000;
constexpr uint32_t SIT_TIMEOUT_MS = 6000;
constexpr double STAND_TILT_MAX_DEG = 10.0;
constexpr float SERVO_VOLT_MIN = 9.0f, SERVO_VOLT_MAX = 13.0f;
constexpr int SERVO_TEMP_MAX = 60;

class SkillRunner {
 public:
  void start(uint8_t id, int16_t arg, const SkillIn& in);
  void stop(const char* why);           // FAIL <why>; also releases a held zero pose
  bool active() const { return id_ != 0; }
  bool holding() const { return hold_; } // zero pose held after its done line
  uint8_t id() const { return id_ ? id_ : (hold_ ? (uint8_t)SK_ZERO_POSE : 0); }
  uint32_t elapsed_ms(uint32_t now) const { return (active() || hold_) ? now - t0_ : 0; }
  void tick(const SkillIn& in, ServoReader& bus, SkillOut* out);
  bool pop_line(setup_skills::Line* l) { return q_.pop(l); }

 private:
  void finish(bool pass, const char* summary);
  uint8_t id_ = 0;
  int16_t arg_ = 0;
  uint32_t t0_ = 0, phase_t0_ = 0, release_at_ = 0;
  int step_ = 0, bad_ = 0;
  bool hold_ = false;
  double q0_[JOINTS] = {0};
  double qz_[JOINTS] = {0};
  double tilt_max_ = 0;
  bool unreachable_ = false;
  char bad_ids_[64] = "";
  setup_skills::ImuCheck imu_;
  setup_skills::LineQueue q_;
};

}  // namespace crab
