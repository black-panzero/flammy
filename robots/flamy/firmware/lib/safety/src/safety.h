// Supervisor: state machine, control ownership and safety rules from
// protocol/PROTOCOL.md ("Control ownership & safety").
//
//   BOOT -> IDLE -(ARM)-> ARMED_WAIT -(|pitch-trim|<5° for 0.5 s)-> BALANCING
//   BALANCING -(|pitch|>fall_angle)-> FALLEN -(armed, upright 1 s)-> BALANCING
//   any -(ESTOP from anyone)-> ESTOP (latched; only ARM(1) leaves it)
//   MODE 2 + armed -> WHEELS_TEST (robot on a stand, open loop, no tilt cutoff)
//   MODE 3 -> CALIBRATING -> IDLE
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
constexpr uint32_t ARM_UPRIGHT_MS = 500;    // ARMED_WAIT -> BALANCING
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
};

struct TickIn {
  uint32_t now_ms = 0;
  float dt = 0.005f;
  float pitch_deg = 0.0f;
  bool imu_ok = true;
  float vbat_mv = 0.0f;
  bool motor_ok = true;
};

struct RxResult {
  bool ack;        // true -> send ACK(status) back to the sender
  uint8_t status;  // fwp1::AckStatus
};

class Supervisor {
 public:
  void begin(uint32_t now_ms, uint8_t boot_faults = 0);
  void set_config(const Config& c) { cfg_ = c; }
  const Config& config() const { return cfg_; }

  // Feed every received frame. Control types are acted on; all types count as
  // activity of `src` (owner liveness, phone priority).
  RxResult on_frame(uint32_t now_ms, uint8_t src, uint8_t type, const uint8_t* payload,
                    size_t len);

  void tick(const TickIn& in);

  // Calibration finished (called by the IMU code while state == CALIBRATING).
  void calibration_done(bool ok);
  bool calibration_requested() const { return state_ == 7 /*ST_CALIBRATING*/; }

  // Outputs
  uint8_t state() const { return state_; }
  uint8_t faults() const { return faults_; }
  uint8_t owner() const { return owner_; }
  uint8_t mode() const { return mode_; }
  bool armed() const { return armed_; }
  float cmd_v() const { return cmd_v_; }
  float cmd_w() const { return cmd_w_; }
  bool motors_enabled() const;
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

 private:
  bool src_is_client(uint8_t src) const { return src == 1 || src == 2 || src == 5; }
  bool claim_allowed(uint32_t now, uint8_t src, bool force) const;
  bool seen_recently(uint32_t now, uint8_t src, uint32_t window_ms) const;
  void enter(uint8_t st);
  void disarm_to(uint8_t st);
  void apply_mode_state();
  void event(const char* e);
  RxResult do_arm(uint32_t now, uint8_t src, uint8_t on);
  RxResult do_mode(uint32_t now, uint8_t src, uint8_t m);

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

  const char* event_ = "";
  uint32_t event_n_ = 0;
};

}  // namespace safety
