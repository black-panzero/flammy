// Rover setup skills (robot.yaml `skills:`, PROTOCOL.md "Setup skills"), mirroring
// robots/rover/sim/rover_sim.py RoverSim._sk_*:
//   64 imu_check         1 s still check (setup_skills::ImuCheck)
//   65 channel_test      each of the 8 channels forward then back for 0.4 s at arg % duty, in
//                        pin order lff lfr lrf lrr rff rfr rrf rrr, one LOG line per channel.
//                        No encoders: PASS = all 8 ran; the operator checks the directions by eye.
//   66 suspension_check  manual on the hardware: the supervisor answers ACK 1 + a LOG explaining it.
// The supervisor accepts / refuses the SKILL frame (comms task); the control task runs the Runner.
// Pure C++, no Arduino.
#pragma once

#include <stdint.h>

#include "setup_skills.h"

namespace rover_skills {

constexpr uint8_t IMU_CHECK = setup_skills::IMU_CHECK;  // 64
constexpr uint8_t CHANNEL_TEST = 65;
constexpr uint8_t SUSPENSION_CHECK = 66;
constexpr int CHANNELS = 8;
constexpr uint32_t CHANNEL_PHASE_MS = 400;  // per direction
constexpr uint32_t CHANNEL_GAP_MS = 100;
constexpr int DEFAULT_DUTY_PCT = 40;

extern const char* const CHANNEL_NAMES[CHANNELS];
bool known(uint8_t id);
const char* name(uint8_t id);
// The LOG text the supervisor sends with ACK 1 for suspension_check.
extern const char* const SUSPENSION_MANUAL;

class Runner {
 public:
  // Start a skill accepted by the supervisor (suspension_check is never started here).
  void start(uint8_t id, int16_t arg, uint32_t now_ms);
  // End the running skill with FAIL <why> ("stopped", "aborted: ...").
  void stop(const char* why);
  bool active() const { return id_ != 0; }
  uint8_t id() const { return id_; }
  uint32_t elapsed_ms(uint32_t now_ms) const { return active() ? now_ms - t0_ : 0; }
  // One control tick: duty[8] = channel duties to drive (-1..1, all 0 unless channel_test runs);
  // returns true while the skill wants the drivers enabled.
  bool tick(uint32_t now_ms, const setup_skills::ImuSample& imu, float duty[CHANNELS]);
  // Next LOG line to post (one per tick).
  bool pop_line(setup_skills::Line* out) { return q_.pop(out); }

 private:
  uint8_t id_ = 0;
  uint32_t t0_ = 0;
  float duty_ = 0.4f;
  int phase_ = -1;  // channel_test: ch * 3 + (0 fwd, 1 back, 2 gap)
  uint32_t phase_t0_ = 0;
  setup_skills::ImuCheck imu_;
  setup_skills::LineQueue q_;
};

}  // namespace rover_skills
