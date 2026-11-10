// Robot-independent safety supervisor core: protocol/PROTOCOL.md "Control
// ownership & safety". A robot derives from Core and adds its own states
// (Flamy: ARMED_WAIT / BALANCING / FALLEN re-arm / kickstand; rover and crab:
// IDLE -> ACTIVE, FALLEN on tip-over).
//
// The core owns:
//   - ESTOP from any source (latched; only ARM(1) leaves it)
//   - ownership: first ARM / CLAIM wins, phone priority (1 s), CLAIM force
//   - DRIVE / DRIVE3 from the owner only, ttl <= 1000 ms, clamp to max speed/turn
//   - cmd timeout (owner silent > cmd_timeout_ms -> CMD_TIMEOUT, setpoint 0)
//   - arming checks (IMU / motor / low-battery faults, calibrating)
//   - MODE parsing incl. CALIBRATE_IMU -> CALIBRATING -> IDLE
//   - IMU / motor / battery fault bits
//   - setpoint ramp (max_accel, 4 x max_turn per second), low-battery derate
//
// Pure C++, deterministic: time is passed in by the caller. Not thread-safe;
// the firmware wraps every call in one lock.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace safety_core {

constexpr float UPRIGHT_DEG = 5.0f;
constexpr uint32_t PHONE_PRIORITY_MS = 1000;
constexpr uint32_t LOW_BATT_HOLD_MS = 2000;
constexpr float VBAT_PRESENT_MV = 3000.0f;  // below this: no battery sensed (USB bench)
constexpr int IMU_FAIL_TICKS = 10;          // 50 ms at 200 Hz
constexpr uint32_t IMU_RECOVER_MS = 1000;
constexpr float LOW_BATT_SPEED_SCALE = 0.5f;
constexpr float TURN_RAMP_PER_S = 4.0f;     // cmd_w ramp = 4*max_turn per second
constexpr uint32_t MAX_TTL_MS = 1000;
constexpr uint8_t MAX_SRC = 5;              // src ids 0..5 are tracked

struct Config {
  float fall_angle_deg = 40.0f;
  float cmd_timeout_ms = 500.0f;
  float max_speed_mm_s = 600.0f;
  float max_turn_mrad_s = 3000.0f;
  float max_accel_mm_s2 = 1500.0f;
  float vbat_low_mv = 10500.0f;
  float pitch_trim_deg = 0.0f;
  float low_batt_hyst_mv = 300.0f;
  bool low_batt_scales_turn = false;  // rover: halve the turn rate too
};

struct TickIn {
  uint32_t now_ms = 0;
  float dt = 0.005f;
  float pitch_deg = 0.0f;
  float roll_deg = 0.0f;
  float yaw_rate_dps = 0.0f;   // for heading-holding skills
  float v_meas_mm_s = 0.0f;    // mean wheel speed, for distance skills
  bool imu_ok = true;
  float vbat_mv = 0.0f;
  bool motor_ok = true;
};

struct RxResult {
  bool ack;        // true -> send ACK(status) back to the sender
  uint8_t status;  // fwp1::AckStatus
};

inline float approach(float x, float target, float max_step) {
  if (x < target) return (target - x > max_step) ? x + max_step : target;
  if (x > target) return (x - target > max_step) ? x - max_step : target;
  return x;
}

class Core {
 public:
  virtual ~Core() {}
  void begin(uint32_t now_ms, uint8_t boot_faults = 0);
  void set_config(const Config& c) { cfg_ = c; }
  const Config& config() const { return cfg_; }

  // Feed every received frame. Control types are acted on; all types count as
  // activity of `src` (owner liveness, phone priority). Types the core does not
  // know go to on_robot_frame() (STAND, SKILL, ...).
  RxResult on_frame(uint32_t now_ms, uint8_t src, uint8_t type, const uint8_t* payload, size_t len);

  void tick(const TickIn& in);

  // Calibration finished (called by the IMU code while state == CALIBRATING).
  void calibration_done(bool ok);
  bool calibration_requested() const;

  // Outputs
  uint8_t state() const { return state_; }
  uint8_t faults() const { return faults_; }
  uint8_t owner() const { return owner_; }
  uint8_t mode() const { return mode_; }
  bool armed() const { return armed_; }
  float cmd_v() const { return cmd_v_; }
  float cmd_w() const { return cmd_w_; }
  // Motors may drive (the ramped setpoint is live) in the current state.
  bool motors_enabled() const { return drive_state(state_); }
  // True once after entering a drive state (controller must reset integrators).
  bool take_reset_request() {
    bool r = reset_req_;
    reset_req_ = false;
    return r;
  }
  // Human-readable reason for the last refusal / transition (for LOG frames).
  const char* last_event() const { return event_; }
  uint32_t event_counter() const { return event_n_; }
  bool is_owner(uint8_t src) const { return owner_ != 0 && src == owner_; }

 protected:
  // ---------------------------------------------------------------- robot hooks
  // States in which the motors run and the setpoint is live.
  virtual bool drive_state(uint8_t st) const = 0;
  // Armed states that a motor / IMU fault must shut down (to IDLE, disarmed).
  virtual bool fault_stops(uint8_t st) const = 0;
  // Put the robot in the state that matches (mode, armed); called after ARM(1)
  // and MODE. Must never leave ESTOP / CALIBRATING.
  virtual void apply_mode_state() = 0;
  // Pitch/roll/time driven transitions, every tick after the fault checks.
  virtual void tick_states(const TickIn& in, bool imu_valid) = 0;
  // MODE 3 allowed in this state? (else ACK 1)
  virtual bool calibrate_allowed() const { return state_ != 5 /*ESTOP*/; }
  // Extra MODE refusal (e.g. wheels test while balancing); return a reason or nullptr.
  virtual const char* mode_refusal(uint8_t m) const { (void)m; return nullptr; }
  // ARM(1) accepted (faults cleared, armed_ set, ESTOP already left): pick a state.
  virtual void on_arm(uint32_t now) { (void)now; apply_mode_state(); }
  // ARM(0) from the owner in a normal state (not ESTOP / CALIBRATING).
  virtual void on_disarm(uint32_t now) { (void)now; disarm_to(1 /*IDLE*/); }
  // ESTOP received (state is already ESTOP).
  virtual void on_estop() {}
  // A valid DRIVE / DRIVE3 from the owner (e.g. cancel a running skill).
  virtual void on_owner_drive() {}
  // Frame types the core does not handle (STAND, SKILL, ...). Activity is
  // already recorded and src is a client.
  virtual RxResult on_robot_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* p, size_t len) {
    (void)now; (void)src; (void)type; (void)p; (void)len;
    return {false, 0};
  }
  // State changed (after the core's bookkeeping).
  virtual void on_enter(uint8_t st) { (void)st; }

  // ---------------------------------------------------------------- helpers for robots
  void enter(uint8_t st);
  void disarm_to(uint8_t st);
  void event(const char* e);
  bool seen_recently(uint32_t now, uint8_t src, uint32_t window_ms) const;
  bool claim_allowed(uint32_t now, uint8_t src, bool force) const;
  RxResult do_arm(uint32_t now, uint8_t src, uint8_t on);
  RxResult do_mode(uint32_t now, uint8_t src, uint8_t m);
  // Autonomous setpoint (skills): overrides the DRIVE target while active. Still
  // ramped, still zeroed by CMD_TIMEOUT and by leaving a drive state.
  void set_auto_setpoint(bool active, float v_mm_s = 0, float w_mrad_s = 0) {
    auto_active_ = active;
    auto_v_ = v_mm_s;
    auto_w_ = w_mrad_s;
  }
  bool auto_setpoint_active() const { return auto_active_; }
  static bool src_is_client(uint8_t src) { return src == 1 || src == 2 || src == 5; }

  Config cfg_;
  uint8_t state_ = 0;  // ST_BOOT
  uint8_t faults_ = 0;
  uint8_t owner_ = 0;
  uint8_t mode_ = 1;  // MODE_BALANCE (= normal drive for non-balancers)
  bool armed_ = false;
  bool reset_req_ = false;
  uint32_t now_ = 0;

  bool upright_timing_ = false;  // shared "held upright since" timer for robots
  uint32_t upright_since_ = 0;

 private:
  uint32_t last_rx_[MAX_SRC + 1] = {0, 0, 0, 0, 0, 0};
  bool seen_[MAX_SRC + 1] = {false, false, false, false, false, false};

  float target_v_ = 0, target_w_ = 0;
  uint32_t drive_expiry_ms_ = 0;
  bool drive_active_ = false;
  float cmd_v_ = 0, cmd_w_ = 0;
  bool auto_active_ = false;
  float auto_v_ = 0, auto_w_ = 0;

  int imu_fail_ = 0;
  uint32_t imu_ok_since_ = 0;
  bool low_timing_ = false;
  uint32_t low_since_ = 0;
  bool high_timing_ = false;
  uint32_t high_since_ = 0;

  const char* event_ = "";
  uint32_t event_n_ = 0;
};

}  // namespace safety_core
