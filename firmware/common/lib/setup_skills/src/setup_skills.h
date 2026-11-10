// Setup / maintenance skills shared by every robot (PROTOCOL.md "Setup skills").
//
// SKILL ids 64..127 are setup skills: run from Studio's Setup page while the robot is disarmed,
// they report in LOG lines and always end with exactly one finish line
//     "skill <name> done PASS <summary>"   or   "skill <name> done FAIL <summary>"
// which is Studio's done signal. Item lines: "<label> key=value ... ok|FAIL [- note]"
// ("servo 7 id=7 pos=2048 volt=12.1 temp=31 ok", "ch 6 name=rfr side=right ... FAIL - reversed").
// id 64 = imu_check on every robot. Pure C++11, no Arduino, no heap: robots run these from their
// control task and post the queued lines with log_post() (one per tick, the comms log queue is 16).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace setup_skills {

constexpr uint8_t ID_MIN = 64;
constexpr uint8_t ID_MAX = 127;
constexpr uint8_t IMU_CHECK = 64;
inline bool is_setup_id(uint8_t id) { return id >= ID_MIN && id <= ID_MAX; }

constexpr size_t LOG_TEXT_LEN = 120;  // = links::LOG_TEXT_MAX
struct Line {
  uint8_t level;  // fwp1 LOG level: 0 debug, 1 info, 2 warn, 3 error
  char text[LOG_TEXT_LEN + 1];
};

// Small FIFO of LOG lines (drops the newest when full).
class LineQueue {
 public:
  static constexpr int N = 32;
  void clear() { head_ = tail_ = count_ = 0; }
  bool push(uint8_t level, const char* fmt, ...) __attribute__((format(printf, 3, 4)));
  bool pop(Line* out);
  int size() const { return count_; }

 private:
  Line q_[N];
  int head_ = 0, tail_ = 0, count_ = 0;
};

// Queue the finish line "skill <name> done PASS|FAIL <summary>".
void done(LineQueue& q, const char* name, bool pass, const char* summary);

// imu_check: average 1 s of samples while the robot is still.
// PASS: |gyro mean| < 1 deg/s per axis, gyro std < 0.5 deg/s, |a| within 0.1 g of 1 g, IMU reading.
struct ImuSample {
  float pitch_deg, roll_deg;
  float gx, gy, gz;  // deg/s, bias removed
  float accel_g;     // |a| in g (<= 0: not measured, skip the 1 g test)
  bool ok;           // IMU read succeeded
};

class ImuCheck {
 public:
  static constexpr uint32_t DURATION_MS = 1000;
  static constexpr float BIAS_MAX_DPS = 1.0f;
  static constexpr float NOISE_MAX_DPS = 0.5f;
  void start(uint32_t now_ms);
  // Feed one control tick; returns true once (when the 1 s window is over) after queuing the
  // "imu ..." line and the finish line.
  bool add(uint32_t now_ms, const ImuSample& s, LineQueue& q);
  bool passed() const { return pass_; }

 private:
  uint32_t t0_ = 0;
  int n_ = 0, bad_ = 0, acc_n_ = 0;
  double sum_[6] = {0, 0, 0, 0, 0, 0};  // pitch, roll, gx, gy, gz, acc
  double sq_[3] = {0, 0, 0};            // gx, gy, gz squares
  bool pass_ = false;
};

}  // namespace setup_skills
