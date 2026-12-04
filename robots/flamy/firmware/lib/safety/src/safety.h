// Supervisor: state machine, control ownership and safety rules from
// protocol/PROTOCOL.md ("Control ownership & safety").
//
//   BOOT -> IDLE -(ARM)-> ARMED_WAIT -(|pitch-trim| within reach, next tick)-> BALANCING
//     "within reach" = ARM_SELF_START_DEG (capped at fall_angle_deg): the balance loop rights the body by itself,
//     nobody has to lift it, tilt it or spin a wheel. Further over (lying flat) ARMED_WAIT waits, as before.
//   BALANCING -(DC duty saturated and the body not moving for STALL_MS)-> IDLE (disarmed: the wheels do nothing)
//   BALANCING -(|pitch|>fall_angle)-> FALLEN -(armed, upright 1 s)-> BALANCING
//   any -(ESTOP from anyone)-> ESTOP (latched; only ARM(1) leaves it)
//   MODE 2 + armed -> WHEELS_TEST (robot on a stand, open loop, no tilt cutoff)
//   MODE 3 -> CALIBRATING -> IDLE
// Kickstand (stand_auto) + skills, protocol/PROTOCOL.md "Kickstand, get-up and skills":
//   BALANCING -(fall, stand_auto)-> LOWERING[catch] -(on the stand)-> RESTING | (elsewhere) FALLEN
//   BALANCING -(ARM 0, stand_auto)-> LOWERING[rest_down] -> RESTING
//   RESTING | FALLEN | IDLE-lying -(ARM 1, getup_enable)-> GETTING_UP[get_up] -> BALANCING
//   GETTING_UP -(getup_max_tries failures)-> FALLEN ; ESTOP keeps the stand deployed
// Front kickstand (Config.front_stand): the same transitions; which stand catches / pushes is
// decided by the skills (lib/skills: forward fall -> front catch, face down -> front push).
// STAND carries an optional `which` (rear / front / both): one override per stand.
// The skill runtime (lib/skills) runs skill_request() and reports skill_finished().
// Python twin: robots/flamy/sim/flamy_sim.py Supervisor (keep in sync).
//
// Ownership: the first source to send ARM or CLAIM becomes owner. DRIVE is
// accepted only from the owner. CLAIM (and ARM from a non-owner, treated as an
// implicit CLAIM(force=0)) by a non-phone source is refused while the phone
// sent any frame within the last 1 s, unless force=1.
//
// Pure C++, deterministic: time is passed in by the caller. Not thread-safe;
// the firmware wraps every call in one spinlock.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace safety {

constexpr float UPRIGHT_DEG = 5.0f;
constexpr float PARK_WINDOW_DEG = 2.5f;     // parked on the tail = within this of Config.park_pitch_deg
constexpr uint32_t ARM_UPRIGHT_MS = 500;    // (unused since 0.9.3: ARMED_WAIT starts balancing at once)
constexpr float ARM_SELF_START_DEG = 45.0f; // ARMED_WAIT -> BALANCING when |pitch - trim| is within this
// Stall: full duty and the body does not move. The shell Flamys have no encoders, so a dead motor supply looked
// like full-speed driving (recordings 20261204-173447 from 532 s, -174426, -174523: duty -1 for minutes, pitch
// still to 0.1 deg). Motors off and disarm instead of spinning on.
constexpr float STALL_DUTY = 0.95f;
constexpr float STALL_PITCH_DEG = 3.0f;    // the body moved less than this
constexpr uint32_t STALL_MS = 2000;
constexpr uint32_t REARM_UPRIGHT_MS = 1000; // FALLEN -> BALANCING
constexpr uint32_t PHONE_PRIORITY_MS = 1000;
constexpr uint32_t LOW_BATT_HOLD_MS = 2000;
constexpr float LOW_BATT_HYST_MV = 300.0f;
constexpr float VBAT_PRESENT_MV = 3000.0f;  // below this: no battery sensed (USB bench)
constexpr int IMU_FAIL_TICKS = 10;           // 50 ms at 200 Hz
constexpr uint32_t IMU_RECOVER_MS = 1000;
constexpr float LOW_BATT_SPEED_SCALE = 0.5f;
constexpr float TURN_RAMP_PER_S = 4.0f;      // cmd_w ramp = 4*max_turn per second
constexpr uint32_t MAX_TTL_MS = 1000;

struct Config {
  float fall_angle_deg = 40.0f;
  float cmd_timeout_ms = 500.0f;
  float max_speed_mm_s = 600.0f;
  float max_turn_mrad_s = 3000.0f;
  float max_accel_mm_s2 = 1500.0f;
  float vbat_low_mv = 10500.0f;
  float pitch_trim_deg = 0.0f;
  // kickstand / get-up (params 27, 28, 30). Off by default: a robot without a stand behaves as before.
  bool stand_auto = false;
  bool getup_enable = false;
  int getup_max_tries = 3;
  // front kickstand fitted and enabled (param 32 + servo present): STAND which=front is accepted
  bool front_stand = false;
  // parking tail (the shell Flamys, lib/skills StandGeometry TAIL): body pitch (< 0) leaning on it, 0 = no tail.
  // Leaning there in IDLE counts like lying: ARM / get_up start the get-up skill.
  float park_pitch_deg = 0.0f;
};

// Which skills the runtime can run (ACK_UNKNOWN_SKILL otherwise). nullptr = the built-in set.
typedef bool (*SkillKnownFn)(uint8_t skill_id);

constexpr int EVENT_INFO = 1;
constexpr int EVENT_WARN = 2;

struct TickIn {
  uint32_t now_ms = 0;
  float dt = 0.005f;
  float pitch_deg = 0.0f;
  bool imu_ok = true;
  float vbat_mv = 0.0f;
  bool motor_ok = true;
  // |mean wheel duty| of the previous tick, -1 = not known (no stall check: steppers, encoders)
  float duty = -1.0f;
};

struct RxResult {
  bool ack;        // true -> send ACK(status) back to the sender
  uint8_t status;  // fwp1::AckStatus
};

class Supervisor {
 public:
  void begin(uint32_t now_ms, uint8_t boot_faults = 0);
  void set_config(const Config& c) { cfg_ = c; }
  void set_skill_known(SkillKnownFn f) { skill_known_ = f; }
  const Config& config() const { return cfg_; }

  // Feed every received frame. Control types are acted on; all types count as
  // activity of `src` (owner liveness, phone priority).
  RxResult on_frame(uint32_t now_ms, uint8_t src, uint8_t type, const uint8_t* payload,
                    size_t len);

  void tick(const TickIn& in);

  // Calibration finished (called by the IMU code while state == CALIBRATING).
  void calibration_done(bool ok);
  // The runtime finished the requested skill (ok = success).
  void skill_finished(uint8_t skill_id, bool ok);
  bool calibration_requested() const { return state_ == 7 /*ST_CALIBRATING*/; }

  // Outputs
  uint8_t state() const { return state_; }
  uint8_t faults() const { return faults_; }
  uint8_t owner() const { return owner_; }
  uint8_t mode() const { return mode_; }
  bool armed() const { return armed_; }
  float cmd_v() const { return cmd_v_; }
  float cmd_w() const { return cmd_w_; }
  bool motors_enabled() const;  // BALANCING, WHEELS_TEST, GETTING_UP, LOWERING (skills choose off/hold)
  // Skill the runtime should run (0 none); a new epoch means (re)start it.
  uint8_t skill_request() const { return skill_req_; }
  int16_t skill_arg() const { return skill_arg_; }
  uint32_t skill_epoch() const { return skill_epoch_; }
  int getup_tries() const { return getup_tries_; }
  // STAND overrides per stand (which: fwp1::StandWhich STAND_REAR / STAND_FRONT)
  uint8_t stand_override(uint8_t which = 0) const { return stand_override_[which ? 1 : 0]; }  // fwp1::StandMode
  float stand_rest_override_deg(uint8_t which = 0) const { return stand_rest_override_[which ? 1 : 0]; }  // 0 = param
  bool balancing() const;
  bool wheels_test() const;
  // True once after entering BALANCING (controller must reset integrators).
  bool take_reset_request() {
    bool r = reset_req_;
    reset_req_ = false;
    return r;
  }
  // Human-readable reason for the last refusal / transition (for LOG frames).
  const char* last_event() const { return event_; }
  uint32_t event_counter() const { return event_n_; }
  int last_event_level() const { return event_level_; }

 private:
  bool src_is_client(uint8_t src) const { return src == 1 || src == 2 || src == 5; }
  bool claim_allowed(uint32_t now, uint8_t src, bool force) const;
  bool seen_recently(uint32_t now, uint8_t src, uint32_t window_ms) const;
  void enter(uint8_t st);
  void disarm_to(uint8_t st);
  void apply_mode_state();
  void event(const char* e, int level = EVENT_INFO);
  void enter_keep(uint8_t st);
  void request_skill(uint8_t id, int16_t arg = 0);
  void start_getup();
  void start_lowering(uint8_t skill, const char* why);
  bool lying() const;
  bool parked() const;
  bool known(uint8_t id) const;
  bool owner_ok(uint32_t now, uint8_t src);
  RxResult do_arm(uint32_t now, uint8_t src, uint8_t on);
  RxResult do_mode(uint32_t now, uint8_t src, uint8_t m);
  RxResult do_stand(uint32_t now, uint8_t src, const uint8_t* p, size_t len);
  RxResult do_skill(uint32_t now, uint8_t src, const uint8_t* p, size_t len);

  Config cfg_;
  uint8_t state_ = 0;  // ST_BOOT
  uint8_t faults_ = 0;
  uint8_t owner_ = 0;
  uint8_t mode_ = 1;  // MODE_BALANCE
  bool armed_ = false;
  bool reset_req_ = false;

  uint32_t last_rx_[6] = {0, 0, 0, 0, 0, 0};
  bool seen_[6] = {false, false, false, false, false, false};

  float target_v_ = 0, target_w_ = 0;
  uint32_t drive_expiry_ms_ = 0;
  bool drive_active_ = false;
  float cmd_v_ = 0, cmd_w_ = 0;

  bool upright_timing_ = false;
  uint32_t upright_since_ = 0;
  int imu_fail_ = 0;
  uint32_t imu_ok_since_ = 0;
  bool low_timing_ = false;
  uint32_t low_since_ = 0;
  bool high_timing_ = false;
  uint32_t high_since_ = 0;
  uint32_t now_ = 0;
  bool stall_timing_ = false;
  uint32_t stall_since_ = 0;
  float stall_pmin_ = 0, stall_pmax_ = 0;

  float pitch_ = 0;
  uint8_t skill_req_ = 0;
  int16_t skill_arg_ = 0;
  uint32_t skill_epoch_ = 0;
  int getup_tries_ = 0;
  uint8_t stand_override_[2] = {2, 2};  // STAND_AUTO, rear / front
  float stand_rest_override_[2] = {0, 0};
  SkillKnownFn skill_known_ = nullptr;

  const char* event_ = "";
  int event_level_ = EVENT_INFO;
  uint32_t event_n_ = 0;
};

}  // namespace safety
