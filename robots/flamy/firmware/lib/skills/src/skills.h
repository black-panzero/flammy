// Skill runtime: get up, rest down, catch a fall, turn, drive straight — and
// learned skills compiled in from robots/flamy/skills (skills_generated.h).
//
// One skill runs at a time at the 200 Hz control rate. A skill maps an Obs to
// an Action (wheel mode, stand target, phase, status); src/control.cpp applies
// it. StandManager decides where the kickstands go when no skill drives them.
//
// Two kickstands: the rear one (stand, always modelled) and an optional front
// one (Obs.has_front: fitted, enabled by param front_stand_enable). With
// has_front = false every skill behaves exactly as with the rear stand alone.
//
// Line-by-line twin of robots/flamy/sim/skill_runtime.py — keep them in sync
// (constants, phases, thresholds). Pure C++, deterministic, no heap.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "skill_policy.h"

namespace skills {

// ---------------------------------------------------------------- tuning (skill_runtime.py)
constexpr float GETUP_RESEAT_DEG = 75.0f;        // get-up from flatter than this on the back ...
constexpr float GETUP_RESEAT_STAND_DEG = 5.0f;   // ... with the leg further out than this: fold the leg in before pushing
enum StandKind : uint8_t { SWING = 0, TAIL = 1 };  // StandGeometry.kind
constexpr float TAIL_CLEAR_DEG = 1.5f;     // tail: swing it down only while the body leans back less than the park lean + this
constexpr float TAIL_HANDOVER_DEG = 3.0f;  // tail get-up: hand over to the balance loop from the park lean + this
constexpr float TAIL_STOW_DEG = 3.0f;      // tail get-up: stow once the body is within this of upright
constexpr float TAIL_LEAN_FRAC = 0.30f;     // tail rest-down: wheels go free once the body leans this share of REST_LEAN_DEG
constexpr float TAIL_BRAKE_S = 0.8f;       // tail rest-down: wheels held this long after touchdown (a rebound cannot roll away)
constexpr float TAIL_OK_DEG = 2.5f;        // tail rest / catch: on the tail = within this of the park lean
constexpr float TAIL_LEAN_RATE_DPS = 2.0f; // tail rest-down: ... and it is tipping back at least this fast
constexpr float TAIL_RETRY_DEG = 1.0f;     // tail rest-down: wheels free but the body came forward past upright by this: lean again
constexpr float STAND_MAX_DEG = 125.0f;
constexpr float STAND_FAST_DPS = 400.0f;
constexpr float GETUP_TIMEOUT_S = 9.0f;
constexpr float GETUP_SETTLE_S = 0.25f;
constexpr float GETUP_SETTLE_MAX_S = 1.5f;
constexpr float GETUP_SETTLE_RATE_DPS = 25.0f;
constexpr float GETUP_HANDOVER_DEG = 7.0f;
constexpr float GETUP_PUSH_STALL_S = 1.2f;
constexpr float GETUP_OK_DEG = 4.0f;
constexpr float GETUP_OK_RATE_DPS = 40.0f;
constexpr float GETUP_OK_S = 0.4f;
constexpr float GETUP_STOWED_DEG = 8.0f;
constexpr float SWING_ACCEL = 20.0f;            // face-down: forward wheel throw (cad/stand_feasibility.py)
constexpr float SWING_CATCH_DEG = 15.0f;        // ... until the tilt is below this, then balance
constexpr float SWING_MAX_DEG = 65.0f;          // nose + guard, wheels in the air: unrecoverable
constexpr float SWING_TIMEOUT_S = 1.2f;
constexpr float SWING_SPEED_LIMIT = 1400.0f;    // mm/s during the throw
constexpr float SWING_BALANCE_SPEED_LIMIT = 2000.0f;  // mm/s while the balance loop catches the thrown body
constexpr float CATCH_FAST_MAX_ALPHA = 45.0f;   // catch: full speed only up to the alpha-45 stand angle ...
constexpr float CATCH_SLOW_DPS = 40.0f;         // ... then slew to the rest angle
constexpr float REST_TOUCH_DEG = 8.0f;
constexpr float REST_LEAN_DEG = 4.0f;
constexpr float REST_LEAN_S = 0.6f;
constexpr float REST_TIMEOUT_S = 9.0f;
constexpr float REST_OK_DEG = 6.0f;
constexpr float REST_OK_RATE_DPS = 12.0f;
constexpr float REST_OK_S = 0.3f;
constexpr float CATCH_TIMEOUT_S = 4.0f;
constexpr float CATCH_HOLD_S = 0.6f;
constexpr float CATCH_OK_DEG = 14.0f;
constexpr float RESTING_TRIM_DPS = 6.0f;
constexpr float RESTING_TRIM_MAX_DEG = 20.0f;
constexpr float TURN_RATE = 1.6f;
constexpr float TURN_GAIN = 3.0f;
constexpr float DRIVE_SPEED = 0.25f;
constexpr float DRIVE_GAIN = 2.0f;
// front kickstand
constexpr float FRONT_STAND_MAX_DEG = 125.0f;   // push travel of the front leg (face-down get-up)
constexpr float FRONT_HANDOVER_DEG = 7.0f;      // front push -> balance once the tilt is below this
constexpr float FRONT_STALL_SWING = 1.0f;       // 1: a stalled front push with the wheels down finishes with the wheel throw
constexpr float FRONT_REST_MIN_DEG = 30.0f;     // front rest angle from the ground: below this the phone nears the floor

// Tuning constants of the built-in controllers, at run time: the defaults above, overridden by a promoted
// `kind: gains` package with the same skill id (skills_generated.h, scripts/gen_skills.py).
// Member names = skill_runtime.py TUNABLE (the Python twin reads the same names).
struct Tuning {
  float STAND_FAST_DPS = skills::STAND_FAST_DPS;
  float GETUP_TIMEOUT_S = skills::GETUP_TIMEOUT_S;
  float GETUP_SETTLE_S = skills::GETUP_SETTLE_S;
  float GETUP_SETTLE_MAX_S = skills::GETUP_SETTLE_MAX_S;
  float GETUP_SETTLE_RATE_DPS = skills::GETUP_SETTLE_RATE_DPS;
  float GETUP_HANDOVER_DEG = skills::GETUP_HANDOVER_DEG;
  float GETUP_PUSH_STALL_S = skills::GETUP_PUSH_STALL_S;
  float GETUP_OK_DEG = skills::GETUP_OK_DEG;
  float GETUP_OK_RATE_DPS = skills::GETUP_OK_RATE_DPS;
  float GETUP_OK_S = skills::GETUP_OK_S;
  float GETUP_STOWED_DEG = skills::GETUP_STOWED_DEG;
  float SWING_ACCEL = skills::SWING_ACCEL;
  float SWING_CATCH_DEG = skills::SWING_CATCH_DEG;
  float SWING_MAX_DEG = skills::SWING_MAX_DEG;
  float SWING_TIMEOUT_S = skills::SWING_TIMEOUT_S;
  float SWING_SPEED_LIMIT = skills::SWING_SPEED_LIMIT;
  float SWING_BALANCE_SPEED_LIMIT = skills::SWING_BALANCE_SPEED_LIMIT;
  float CATCH_FAST_MAX_ALPHA = skills::CATCH_FAST_MAX_ALPHA;
  float CATCH_SLOW_DPS = skills::CATCH_SLOW_DPS;
  float REST_TOUCH_DEG = skills::REST_TOUCH_DEG;
  float REST_LEAN_DEG = skills::REST_LEAN_DEG;
  float REST_LEAN_S = skills::REST_LEAN_S;
  float REST_TIMEOUT_S = skills::REST_TIMEOUT_S;
  float REST_OK_DEG = skills::REST_OK_DEG;
  float REST_OK_RATE_DPS = skills::REST_OK_RATE_DPS;
  float REST_OK_S = skills::REST_OK_S;
  float CATCH_TIMEOUT_S = skills::CATCH_TIMEOUT_S;
  float CATCH_HOLD_S = skills::CATCH_HOLD_S;
  float CATCH_OK_DEG = skills::CATCH_OK_DEG;
  float TURN_RATE = skills::TURN_RATE;
  float TURN_GAIN = skills::TURN_GAIN;
  float DRIVE_SPEED = skills::DRIVE_SPEED;
  float DRIVE_GAIN = skills::DRIVE_GAIN;
  float STAND_MAX_DEG = skills::STAND_MAX_DEG;
  float FRONT_STAND_MAX_DEG = skills::FRONT_STAND_MAX_DEG;
  float FRONT_HANDOVER_DEG = skills::FRONT_HANDOVER_DEG;
  float FRONT_STALL_SWING = skills::FRONT_STALL_SWING;
  // Set a constant by name; false if the name is unknown.
  bool set(const char* name, float value);
};

enum Wheels : uint8_t { W_OFF = 0, W_HOLD, W_BALANCE, W_ACCEL, W_SPEED };
enum Status : uint8_t { RUNNING = 0, DONE = 1, FAILED = 2 };

// 2-D kickstand kinematics (skill_runtime.StandGeometry), metres / radians.
// side -1: rear leg (swings back), +1: front leg (swings forward). Defaults = the rear stand of
// mjcf/flamy.xml; the firmware gets the real numbers from flamy_config.h (CAD, per drive model).
struct StandGeometry {
  float pivot_x = -0.033f;
  float pivot_z = 0.020f;
  float leg = 0.160611f;
  float phi0 = 0.0872777f;
  float foot_r = 0.006f;
  float wheel_r = 0.045f;
  float side = -1.0f;
  // kind TAIL (every Flamy whose stand is an MG90S: Flamy 1, 2 and 3): a parking leg. The servo cannot lift the
  // body, so the leg is only ever stowed (0) or fully down (q_down, never past max_deg), the body parks at one
  // lean (park_pitch_deg), and the leg cannot push the body up or catch a fall. The model only needs the foot
  // with the leg down: pivot_x = the foot's x there, pivot_z - leg = its z.
  uint8_t kind = SWING;
  float q_down = 3.14159265f;
  float max_deg = STAND_MAX_DEG;  // travel the skills may command (TAIL: the joint range)
  float foot_height(float q_rad, float pitch_rad) const;
  float q_touch_deg(float pitch_deg) const;
  float park_pitch_deg() const;             // TAIL: body pitch (<= 0) resting on the tail; 0 for a swing leg
  float rest_pitch(float rest_deg) const;   // body pitch resting on this (rear) stand
  bool tail_clear(float pitch_deg) const;   // TAIL: the foot can swing down without hitting the floor
  // The same leg mounted mirrored on the other side of the axle (the default front stand).
  StandGeometry mirrored() const;
};

float rest_pitch_deg(float rest_deg);        // rear: body pitch (<= 0) resting at rest_deg from the ground
float front_rest_pitch_deg(float rest_deg);  // front: body pitch (>= 0), rest_deg clamped to 30..60

struct Obs {
  float t = 0;             // s in skill (set by the runtime)
  float pitch = 0;         // deg
  float pitch_rate = 0;    // deg/s
  float yaw_rate = 0;      // deg/s
  float v_wheel = 0;       // mm/s
  float stand = 0;         // deg measured / estimated
  float stand_cmd = 0;     // deg commanded
  float rest_deg = 45;
  float pitch_trim = 0;
  float fall_angle = 40;
  float stand_speed = 120;
  float accel_x = 0, accel_z = 1;  // g
  float arg = 0;           // skill arg (cdeg / mm)
  float dt = 0.005f;
  // front kickstand (has_front = fitted and enabled; false -> rear-only behaviour)
  bool has_front = false;
  float front = 0;         // deg measured / estimated
  float front_cmd = 0;     // deg commanded
  float front_rest_deg = 50;
};

struct Action {
  uint8_t wheels = W_OFF;
  float trim = 0;          // deg (W_BALANCE)
  float accel = 0;         // m/s² (W_ACCEL)
  float speed = 0;         // mm/s (W_SPEED)
  float speed_limit = 0;   // mm/s cap for W_ACCEL / W_SPEED / W_BALANCE (0 = param max_speed_mm_s)
  float cmd_v = 0;         // mm/s
  float cmd_w = 0;         // mrad/s
  bool has_stand = false;
  float stand = 0;         // deg target when has_stand
  float stand_rate = 0;    // deg/s, 0 = param
  bool has_front = false;  // front stand target set (else the stand manager drives it)
  float front = 0;         // deg
  float front_rate = 0;    // deg/s, 0 = param
  bool reset_balance = false;
  uint8_t phase = 0;       // fwp1::Phase
  uint8_t status = RUNNING;
};

class Skill {
 public:
  virtual ~Skill() {}
  virtual void start(const Obs& o) = 0;
  virtual Action step(const Obs& o) = 0;
  uint8_t id = 0;
  const StandGeometry* geom = nullptr;
  const StandGeometry* fgeom = nullptr;  // front stand
  Tuning k;  // run-time tuning constants (package overrides)
};

class GetUp : public Skill {
 public:
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
 private:
  void go(uint8_t ph) { phase_ = ph; phase_t_ = 0; }
  uint8_t phase_ = 0;
  float still_t_ = 0, phase_t_ = 0, ok_t_ = 0, stall_t_ = 0;
  bool face_down_ = false;
  bool front_ = false;   // face down with a front stand: push with it instead of the wheel throw
  bool thrown_ = false;  // the wheel throw ran: the balance loop catches at speed
  bool stow_ = false;    // tail: the body is nearly upright, the tail goes up
  bool reseat_ = false;  // flat on the back with the leg out: fold it in first
};

class RestDown : public Skill {
 public:
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
 private:
  int stage_ = 0;
  float stage_t_ = 0, ok_t_ = 0, q_touch_ = 0, touch_ = 0;
  bool tail_ = false;
};

class Catch : public Skill {
 public:
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
 private:
  Action tail_step(const Obs& o);
  float ok_t_ = 0;
  bool back_ = true;
  bool front_ = false;  // forward fall caught by the front stand
};

class Turn : public Skill {
 public:
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
 private:
  float sign_ = 1, goal_ = 0, done_ = 0;
};

class DriveStraight : public Skill {
 public:
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
 private:
  float goal_ = 0, dist_ = 0, yaw_ = 0;
};

class PolicySkill : public Skill {
 public:
  void bind(const Policy* p) { pol_ = p; id = p->id; }
  void start(const Obs& o) override;
  Action step(const Obs& o) override;
  const Policy* policy() const { return pol_; }
 private:
  const Policy* pol_ = nullptr;
  float ok_t_ = 0, progress_ = 0;
};

// Evaluate an MLP policy: out[n_act] from obs vector x[n_obs]. Returns false on bad shapes.
bool mlp_eval(const Policy& p, const float* x, float* out);
// Sequence keyframes at time t: out[n_act].
void sequence_eval(const Policy& p, float t, float* out);
// Observation vector (ObsIndex order -> SI units) for a policy.
void obs_vector(const Policy& p, const Obs& o, float progress, float* x);

constexpr int MAX_PACKAGES = 8;

class Runtime {
 public:
  // policies: compiled-in package skills (replace the built-in with the same id).
  // front: front stand geometry (nullptr = g.mirrored()); whether it is used is Obs.has_front.
  void begin(const StandGeometry& g, const Policy* const* policies = nullptr, size_t n = 0,
             const StandGeometry* front = nullptr);
  bool known(uint8_t id) const;
  bool start(uint8_t id, Obs o);
  void stop();
  Action step(Obs o);
  uint8_t active_id() const { return active_ ? active_id_ : 0; }
  float t() const { return t_; }
  uint8_t status() const { return status_; }
  // Gains of a promoted balance package (NaN entries = keep params); nullptr if none.
  const float* balance_gains() const;
  // Tuning-constant overrides applied to built-ins at begin(); unknown names are counted, not applied.
  int tuned_builtins() const { return n_tuned_; }
  int unknown_tunings() const { return n_unknown_; }
  const Tuning& tuning(uint8_t id) { Skill* s = find(id); static Tuning d; return s ? s->k : d; }
  const StandGeometry& geometry() const { return geom_; }
  const StandGeometry& front_geometry() const { return fgeom_; }

 private:
  Skill* find(uint8_t id);
  StandGeometry geom_;
  StandGeometry fgeom_;
  GetUp get_up_;
  RestDown rest_down_;
  Catch catch_;
  Turn turn_left_, turn_right_, spin_;
  DriveStraight drive_;
  PolicySkill pkg_[MAX_PACKAGES];
  int n_pkg_ = 0;
  int n_tuned_ = 0, n_unknown_ = 0;
  Skill* active_ = nullptr;
  uint8_t active_id_ = 0;
  float t_ = 0;
  uint8_t status_ = RUNNING;
};

// Kickstand targets when no skill drives them (skill_runtime.StandManager).
class StandManager {
 public:
  explicit StandManager(const StandGeometry* g = nullptr, const StandGeometry* front = nullptr)
      : geom_(g), fgeom_(front) {}
  void set_geometry(const StandGeometry* g) { geom_ = g; }
  void set_front_geometry(const StandGeometry* g) { fgeom_ = g; }
  // Rear stand. state: fwp1 RobotState; override_mode: fwp1::StandMode; override_rest 0 = param.
  float target(uint8_t state, uint8_t override_mode, float override_rest, const Obs& o, float prev);
  // Front stand (0 when !o.has_front); override_rest 0 = param front_rest_deg.
  float front_target(uint8_t state, uint8_t override_mode, float override_rest, const Obs& o, float prev);
  float trim() const { return trim_; }
  float front_trim() const { return ftrim_; }
 private:
  const StandGeometry* geom_;
  const StandGeometry* fgeom_;
  float trim_ = 0, ftrim_ = 0;
};

// Slew-limited stand command (deg), shared by the firmware servo driver and tests.
float approach(float x, float target, float step);

}  // namespace skills
