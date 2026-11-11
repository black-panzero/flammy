// Crab moves: short expressive motions ("emotes") played on SKILL ids 32-51 while the crab stands.
//
// 1:1 port of robots/crab/sim/crab_moves.py (pose(), compose(), MoveRunner). test/test_moves replays
// test/data/moves_reference.json (written by test/gen_moves_reference.py from the sim module) and checks
// every foot target. PROTOCOL.md "Crab moves" has the rules; robot.yaml `moves:` the catalogue.
//
//   pose move  body pose (x, y, z mm; roll, pitch, yaw deg) + per-leg foot offsets (mm) over time; the
//              planted feet stay put, the body moves over them. Zero at t = 0 and t = duration.
//   gait move  a body twist fed to the walking gait (spin, shuffle).
//
// Runner: idle -> settle (gait stops) -> run -> idle; stop / DRIVE / a new move during a pose move ->
// return (0.4 s blend back to the stance) -> idle, then the queued move. Pure C++11, no heap.
#pragma once

#include <stdint.h>

#include "crab_gait.h"
#include "crab_ik.h"

namespace crab {
namespace moves {

constexpr uint8_t MOVE_FIRST = 32, MOVE_LAST = 51;
constexpr double RETURN_S = 0.4;
constexpr double SETTLE_TIMEOUT_S = 3.0;
constexpr double LIN_ACCEL = 0.4;   // m/s^2
constexpr double ANG_ACCEL = 3.0;   // rad/s^2
constexpr double SPIN_DEFAULT_DEG = 360.0;
constexpr double SHUFFLE_V = 0.06;  // m/s

enum Kind : uint8_t { POSE = 0, GAIT = 1 };

struct MoveDef {
  uint8_t id;
  const char* name;
  Kind kind;
  double duration_s;
};

// nullptr when `id` is not a crab move
const MoveDef* find(uint8_t id);
inline bool known(uint8_t id) { return find(id) != nullptr; }

// Pose move `id` at time t: body[6] = x, y, z mm, roll, pitch, yaw deg; lifts[6][3] mm (ground frame).
void pose(uint8_t id, double t, double body[6], double lifts[LEGS][3]);
// p_body = R^T (base + lift - t) with R = Rz(yaw) Ry(pitch) Rx(roll).
void compose(const Vec3 base[LEGS], const double body[6], const double lifts[LEGS][3], Vec3 out[LEGS]);

class MoveRunner {
 public:
  enum State : uint8_t { IDLE = 0, SETTLE, RUN, RETURN };
  static constexpr int EVENTS = 4;
  static constexpr int EVENT_LEN = 64;

  explicit MoveRunner(GaitEngine& gait) : gait_(gait) { reset(); }
  void reset();

  bool busy() const { return state_ != IDLE; }
  State state() const { return state_; }
  uint8_t id() const { return busy() ? mid_ : 0; }
  const char* name() const;
  double t() const { return t_; }

  void start(uint8_t id, int16_t arg);
  void stop(const char* why = "stopped");
  void abort();  // limp / fall / ESTOP: no blend, nothing queued

  // One tick while standing. Writes the six foot targets and returns true while busy; false = idle
  // (the caller runs the gait). max_turn_mrad_s = param 38 (spin speed).
  bool update(double dt, const GaitConfig& cfg, double max_turn_mrad_s, double pitch, double roll,
              double level_gain, Vec3 out[LEGS]);

  // Event lines ("move <name> start" / "done" / "stopped: <why>") for LOG.
  bool pop_event(char out[EVENT_LEN]);

 private:
  void begin(uint8_t id, int16_t arg);
  void finish_idle();
  bool gait_twist(double dt, double max_turn_mrad_s);
  void event(const char* what, const char* why = nullptr);

  GaitEngine& gait_;
  State state_ = IDLE;
  uint8_t mid_ = 0;
  int16_t arg_ = 0;
  double t_ = 0;
  Vec3 base_[LEGS] = {};
  Vec3 last_[LEGS] = {};
  Vec3 from_[LEGS] = {};
  bool have_last_ = false;
  bool pending_ = false;
  uint8_t pend_id_ = 0;
  int16_t pend_arg_ = 0;
  double twist_[3] = {0, 0, 0};
  double turned_ = 0;
  char ev_[EVENTS][EVENT_LEN];
  int ev_head_ = 0, ev_n_ = 0;
};

}  // namespace moves
}  // namespace crab
