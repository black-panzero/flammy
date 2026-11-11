// Crab safety state machine + motion layer (sit / stand / walk / limp).
//
// 1:1 port of robots/crab/sim/crab_sim.py:
//   Supervisor  -> crab::Supervisor  IDLE -> ARMED_WAIT (stand-up) -> ACTIVE; DISARM sits down;
//                                    ESTOP latches limp; FALLEN on tip-over (auto re-stand when
//                                    upright for 1 s while armed); owner / phone priority / TTL /
//                                    cmd timeout; low battery halves the speed.
//   CrabSim._control step 3 -> crab::Motion  limp / prepose / standup / active / stopping /
//                                    sitdown, joint-limit clip and the 4.7 rad/s goal slew.
// Firmware-only addition: servo_fault() (a servo stopped answering / overheated) -> F_MOTOR and
// a controlled sit-down, since the sim cannot lose a servo.
//
// Time is integer ms (wrap-safe differences). Pure C++11, no Arduino, no heap.
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "crab_gait.h"
#include "crab_ik.h"
#include "crab_moves.h"

namespace crab {

// ---- FWP1 values used here (protocol/PROTOCOL.md; same numbers as fwp1.h)
namespace proto {
constexpr uint8_t SRC_PHONE = 1, SRC_STUDIO = 2, SRC_GAMEPAD = 5;
constexpr uint8_t T_DRIVE = 0x10, T_ESTOP = 0x11, T_ARM = 0x12, T_MODE = 0x13, T_CLAIM = 0x14,
                  T_DRIVE3 = 0x15, T_SKILL = 0x17;
}  // namespace proto

enum State : uint8_t { S_BOOT = 0, S_IDLE = 1, S_ARMED_WAIT = 2, S_FALLEN = 4, S_ESTOP = 5,
                       S_CALIBRATING = 7, S_ACTIVE = 8 };
enum Fault : uint8_t { F_IMU = 0x01, F_LOW_BATT = 0x02, F_CMD_TIMEOUT = 0x04, F_TILT = 0x08,
                       F_MOTOR = 0x10, F_BROWNOUT = 0x20 };
enum Ack : uint8_t { ACK_OK = 0, ACK_REFUSED = 1, ACK_BAD_PAYLOAD = 2, ACK_NOT_OWNER = 3, ACK_UNKNOWN_SKILL = 4 };
enum ModeCmd : uint8_t { M_IDLE = 0, M_BALANCE = 1, M_WHEELS_TEST = 2, M_CALIBRATE = 3 };
enum Request : uint8_t { REQ_NONE = 0, REQ_STAND, REQ_SIT, REQ_LIMP };
// Setup skills (robot.yaml `skills:`, PROTOCOL.md "Setup skills"; runner in crab_skills.h)
enum SetupSkill : uint8_t { SK_IMU_CHECK = 64, SK_SERVO_SCAN = 65, SK_ZERO_POSE = 66, SK_STAND_TEST = 67 };
inline bool skill_known(uint8_t id) { return id >= SK_IMU_CHECK && id <= SK_STAND_TEST; }
// Crab moves (robot.yaml `moves:`, PROTOCOL.md "Crab moves"; crab_moves.h): SKILL 32-63, played while ACTIVE
inline bool move_range(uint8_t id) { return id >= moves::MOVE_FIRST && id <= 63; }

// ---- constants (crab_sim.py)
constexpr double CONTROL_HZ = 100.0;
constexpr int32_t MAX_TTL_MS = 1000;
constexpr int32_t PHONE_PRIORITY_MS = 1000;
constexpr double FALL_DEG = 45.0;
constexpr double UPRIGHT_DEG = 12.0;
constexpr int32_t REARM_UPRIGHT_MS = 1000;
constexpr int32_t CAL_MS = 2000;
constexpr double LIN_ACCEL_MM_S2 = 400.0;
constexpr double ANG_ACCEL_RAD_S2 = 3.0;
constexpr double LOW_BATT_MV = 10500.0;  // 3S Li-ion
constexpr int32_t LOW_BATT_HOLD_MS = 2000;
constexpr double LOW_BATT_SPEED_SCALE = 0.5;
constexpr double SERVO_MAX_SPEED = 4.7;  // rad/s, STS3215 @ 12 V
constexpr double SIT_HEIGHT_M = 0.062;
constexpr double PREPOSE_S = 0.8, STANDUP_S = 1.6, SITDOWN_S = 1.4;
constexpr double LEVEL_GAIN = 1.5;       // 1/s, sim_cfg level_gain

struct SupConfig {
  double max_speed_mm_s = 150;
  double max_turn_mrad_s = 800;
  double cmd_timeout_ms = 500;
};

struct RxResult {
  bool ack;
  uint8_t status;
};

class Supervisor {
 public:
  Supervisor() { begin(0); }
  void begin(uint32_t now, uint8_t boot_faults = 0);

  // Every received frame (ownership / activity / control types). Returns whether to ACK and how.
  RxResult on_frame(uint32_t now, uint8_t src, uint8_t type, const uint8_t* payload, size_t len,
                    const SupConfig& cfg);
  // Motion layer: the stand-up finished.
  void stood_up();
  // Firmware only: set fault bit `bit` and, if standing / walking, disarm and sit down
  // (servo stopped answering or overheated: F_MOTOR; IMU lost while walking: F_IMU).
  void fault_stop(uint8_t bit, const char* why);
  void servo_fault(const char* why) { fault_stop(F_MOTOR, why); }
  // Firmware only: IMU calibration result (fault cleared on success, set on failure).
  void imu_ok(bool ok);
  // Control tick. roll/pitch in degrees, vbat in mV.
  void tick(uint32_t now, double dt, double roll_deg, double pitch_deg, double vbat_mv,
            const SupConfig& cfg);

  // Pop the motion request for the motion layer.
  Request take_request() {
    Request r = request_;
    request_ = REQ_NONE;
    return r;
  }

  uint8_t state() const { return state_; }
  uint8_t faults() const { return faults_; }
  uint8_t owner() const { return owner_; }
  bool armed() const { return armed_; }
  const double* cmd() const { return cmd_; }  // ramped vx, vy mm/s, w mrad/s
  bool calibrating() const { return state_ == S_CALIBRATING; }
  const char* last_event() const { return event_; }
  uint32_t event_counter() const { return events_; }
  // Setup skills (SKILL 64-67, crab_skills.h): accepted only while IDLE, one at a time; the control
  // task pops the request and reports back when its runner is idle again.
  bool take_skill_request(uint8_t* id, uint8_t* action, int16_t* arg);
  void skill_finished() { skill_busy_ = skill_req_; }
  bool skill_busy() const { return skill_busy_; }
  // Crab moves (SKILL 32-51): start accepted only while ACTIVE, from the owner; the control task pops it
  // for the motion layer. A DRIVE that moves (drive_moving) cancels a running move.
  bool take_move_request(uint8_t* id, uint8_t* action, int16_t* arg);
  bool drive_moving() const {
    return drive_active_ && (target_[0] != 0.0 || target_[1] != 0.0 || target_[2] != 0.0);
  }

 private:
  void enter(uint8_t st);
  void ev(const char* e) { event_ = e; ++events_; }
  bool seen_recently(uint32_t now, uint8_t src, int32_t window) const;
  bool claim_allowed(uint32_t now, uint8_t src, bool force) const;
  uint8_t do_arm(uint32_t now, uint8_t src, bool on);
  uint8_t do_mode(uint32_t now, uint8_t src, uint8_t m);

  uint8_t state_ = S_IDLE, faults_ = 0, owner_ = 0;
  bool armed_ = false;
  uint32_t last_rx_[6] = {0};
  bool seen_[6] = {false};
  double target_[3] = {0, 0, 0};
  double cmd_[3] = {0, 0, 0};
  uint32_t drive_expiry_ = 0;
  bool drive_active_ = false;
  bool upright_timing_ = false;
  uint32_t upright_since_ = 0;
  bool low_timing_ = false;
  uint32_t low_since_ = 0;
  uint32_t cal_until_ = 0;
  Request request_ = REQ_NONE;
  bool skill_req_ = false, skill_busy_ = false;
  uint8_t skill_id_ = 0, skill_action_ = 0;
  int16_t skill_arg_ = 0;
  bool move_req_ = false;
  uint8_t move_id_ = 0, move_action_ = 0;
  int16_t move_arg_ = 0;
  char move_msg_[64] = {0};
  const char* event_ = "boot complete";
  uint32_t events_ = 0;
};

enum MotionMode : uint8_t { MO_LIMP = 0, MO_PREPOSE, MO_STANDUP, MO_ACTIVE, MO_STOPPING, MO_SITDOWN };
const char* motion_name(MotionMode m);

// Motion layer: request + config + command -> 18 joint goals and the torque flag.
class Motion {
 public:
  Motion(const Kinematics& kin, GaitEngine& gait) : kin_(kin), gait_(gait), moves_(gait) {}
  // Start limp, goals tracking q_meas.
  void begin(const double q_meas[JOINTS]);
  // Apply a supervisor request. q_meas = present joint angles (prepose starts from them).
  void request(Request r, const double q_meas[JOINTS], int gait_param);
  // One control tick. cmd = ramped (vx, vy mm/s, w mrad/s) from the supervisor; pitch/roll rad.
  // Returns true on the tick the stand-up completes (call Supervisor::stood_up()).
  bool step(double dt, const GaitConfig& cfg, int gait_param, const double cmd[3], double pitch,
            double roll, const double q_meas[JOINTS]);

  // Crab moves (crab_moves.h). start: only while MO_ACTIVE (the supervisor checked ACTIVE). stop: blend back.
  void start_move(uint8_t id, int16_t arg);
  void stop_move(const char* why = "stopped") { moves_.stop(why); }
  void set_max_turn(double mrad_s) { max_turn_mrad_s_ = mrad_s; }
  const moves::MoveRunner& moves() const { return moves_; }
  moves::MoveRunner& moves() { return moves_; }

  MotionMode mode() const { return mode_; }
  bool torque() const { return mode_ != MO_LIMP; }
  bool reachable() const { return reachable_; }
  bool walking() const { return mode_ == MO_ACTIVE && !gait_.frozen(); }
  const double* q_cmd() const { return q_cmd_; }
  const Vec3* feet() const { return feet_; }
  // Realised body twist (m/s, m/s, rad/s) while active, else 0 (odometry / STATE).
  void twist(double out[3]) const;

 private:
  const Kinematics& kin_;
  GaitEngine& gait_;
  MotionMode mode_ = MO_LIMP;
  double mt_ = 0;  // motion timer
  double H_ = SIT_HEIGHT_M;
  double q_from_[JOINTS] = {0};
  double q_cmd_[JOINTS] = {0};
  Vec3 feet_[LEGS] = {};
  bool reachable_ = true;
  moves::MoveRunner moves_;
  double max_turn_mrad_s_ = 800.0;
};

// Dead-reckoned odometry: realised gait twist, gyro heading (deg, wrapped +-180).
struct Odometry {
  double x_mm = 0, y_mm = 0, heading_deg = 0;
  void update(double dt, const double twist[3], double yaw_rate_dps);
};

}  // namespace crab
