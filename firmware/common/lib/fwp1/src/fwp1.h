// Flamy Wire Protocol v1 (FWP1): frame encode/decode, CRC-16/CCITT-FALSE, COBS,
// and typed payload builders/parsers.
//
// Contract: protocol/PROTOCOL.md. Reference implementation:
// studio/perceptx_studio/protocol.py. Every frame in protocol/test_vectors.json
// must round-trip byte-for-byte (see firmware/common/test/test_fwp1).
// Shared by every Perceptx robot firmware (firmware/common/lib/fwp1).
//
// Pure C++11, no Arduino, no heap. All multi-byte fields little-endian.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace fwp1 {

constexpr uint8_t MAGIC = 0xF1;
constexpr uint8_t VERSION = 0x01;
constexpr size_t HEADER = 6;
constexpr size_t CRC_LEN = 2;
constexpr size_t MAX_PAYLOAD = 232;
constexpr size_t MAX_FRAME = HEADER + MAX_PAYLOAD + CRC_LEN;  // 240
// COBS worst case: +1 overhead byte per 254 bytes, +1 leading code, +1 delimiter.
constexpr size_t MAX_COBS = MAX_FRAME + MAX_FRAME / 254 + 2;

// Sources
enum Src : uint8_t {
  SRC_NONE = 0,
  SRC_PHONE = 1,
  SRC_STUDIO = 2,
  SRC_ROBOT = 3,
  SRC_SIM = 4,
  SRC_GAMEPAD = 5,
};

// Message types
enum Type : uint8_t {
  T_HEARTBEAT = 0x01,
  T_HELLO = 0x02,
  T_DRIVE = 0x10,
  T_ESTOP = 0x11,
  T_ARM = 0x12,
  T_MODE = 0x13,
  T_CLAIM = 0x14,
  T_DRIVE3 = 0x15,  // holonomic vx, vy, w (crab); robots that can't strafe ignore vy
  T_STAND = 0x16,   // kickstand: u8 mode, i16 rest angle cdeg [, u8 which]
  T_SKILL = 0x17,   // u8 skill_id, u8 action, i16 arg
  T_PARAM_SET = 0x20,
  T_PARAM_GET = 0x21,
  T_PARAM_SAVE = 0x22,
  T_WIFI_SET = 0x23,
  T_EMOTE_LED = 0x24,
  T_STATE = 0x80,
  T_PARAM = 0x81,
  T_INFO = 0x82,
  T_LOG = 0x83,
  T_ACK = 0x84,
  T_JOINTS = 0x85,  // joint angles (mrad), order from the robot manifest
  T_IMU = 0x86,        // raw IMU + fused attitude, at telem_hz
  T_ACTUATORS = 0x87,  // wheel thrust/duty, stand angle, skill phase, at telem_hz
};

enum RobotState : uint8_t {
  ST_BOOT = 0,
  ST_IDLE = 1,
  ST_ARMED_WAIT = 2,
  ST_BALANCING = 3,
  ST_FALLEN = 4,
  ST_ESTOP = 5,
  ST_WHEELS_TEST = 6,
  ST_CALIBRATING = 7,
  ST_ACTIVE = 8,  // armed and moving, robots that don't balance (rover, crab)
  ST_GETTING_UP = 9,
  ST_RESTING = 10,   // on the kickstand
  ST_LOWERING = 11,  // rest-down or fall catch in progress
};

enum StandMode : uint8_t { STAND_STOW = 0, STAND_DEPLOY = 1, STAND_AUTO = 2 };
// STAND trailing `which` (optional, absent = rear): which kickstand a STAND command is for.
enum StandWhich : uint8_t { STAND_REAR = 0, STAND_FRONT = 1, STAND_BOTH = 2 };

enum Phase : uint8_t {
  PH_NONE = 0,
  PH_DETECT = 1,
  PH_STAND_PUSH = 2,
  PH_SWING_UP = 3,
  PH_CATCH = 4,
  PH_BALANCE = 5,
  PH_LOWER = 6,
  PH_SETTLE = 7,
};

enum SkillId : uint8_t {
  SK_NONE = 0,
  SK_BALANCE = 1,
  SK_GET_UP = 2,
  SK_REST_DOWN = 3,
  SK_TURN_LEFT = 4,
  SK_TURN_RIGHT = 5,
  SK_SPIN = 6,
  SK_DRIVE_STRAIGHT = 7,
  SK_CATCH = 8,  // internal: started by the supervisor on a fall
  SK_CUSTOM_FIRST = 32,
};

enum Mode : uint8_t {
  MODE_IDLE = 0,
  MODE_BALANCE = 1,
  MODE_WHEELS_TEST = 2,
  MODE_CALIBRATE_IMU = 3,
};

enum Fault : uint8_t {
  F_IMU = 0x01,
  F_LOW_BATT = 0x02,
  F_CMD_TIMEOUT = 0x04,
  F_TILT = 0x08,
  F_MOTOR = 0x10,
  F_BROWNOUT = 0x20,
};

enum Board : uint8_t {
  BOARD_ESP32 = 0,
  BOARD_ESP32S2 = 1,
  BOARD_ESP32S3 = 2,
  BOARD_ESP32C3 = 3,
  BOARD_ESP32C6 = 4,
  BOARD_SIM = 255,
};

enum Motor : uint8_t { MOTOR_STEPPER = 0, MOTOR_DC = 1, MOTOR_SERVO_BUS = 2, MOTOR_DC_MULTI = 3 };

enum Caps : uint8_t {
  CAP_BLE = 0x01,
  CAP_WIFI = 0x02,
  CAP_ENCODERS = 0x04,
  CAP_LED = 0x08,
  CAP_BATTERY = 0x10,
};

enum AckStatus : uint8_t {
  ACK_OK = 0,
  ACK_REFUSED = 1,
  ACK_BAD_PAYLOAD = 2,
  ACK_NOT_OWNER = 3,
  ACK_UNKNOWN_SKILL = 4,
};

enum LogLevel : uint8_t { LOG_DEBUG = 0, LOG_INFO = 1, LOG_WARN = 2, LOG_ERROR = 3 };

// ---------------------------------------------------------------- framing
uint16_t crc16(const uint8_t* data, size_t len);

// Encode a frame into out (capacity cap). Returns the frame length, or 0 if the
// payload is too long or the buffer too small.
size_t encode(uint8_t* out, size_t cap, uint8_t type, uint8_t seq, uint8_t src,
              const uint8_t* payload, size_t len);

struct Frame {
  uint8_t type;
  uint8_t seq;
  uint8_t src;
  uint8_t len;
  const uint8_t* payload;  // points into the decoded buffer
};

enum DecodeResult : uint8_t {
  DEC_OK = 0,
  DEC_SHORT,
  DEC_BAD_MAGIC,
  DEC_LEN_MISMATCH,
  DEC_BAD_CRC,
};

DecodeResult decode(const uint8_t* buf, size_t n, Frame* out);

// COBS. cobs_encode writes the encoded bytes followed by the 0x00 delimiter
// (identical to protocol.py cobs_encode). Returns total length or 0 on overflow.
size_t cobs_encode(const uint8_t* in, size_t n, uint8_t* out, size_t cap);
// cobs_decode takes the encoded bytes WITHOUT the trailing delimiter.
// Returns decoded length or 0 on malformed input / overflow.
size_t cobs_decode(const uint8_t* in, size_t n, uint8_t* out, size_t cap);

// Streaming COBS receiver for serial links (fixed buffer, no heap).
class CobsReceiver {
 public:
  // Feed one byte. Returns decoded length (>0) when a complete frame is
  // available in frame(); 0 otherwise.
  size_t push(uint8_t b);
  const uint8_t* frame() const { return dec_; }
  void reset() { n_ = 0; overflow_ = false; }

 private:
  uint8_t enc_[MAX_COBS];
  uint8_t dec_[MAX_FRAME];
  size_t n_ = 0;
  bool overflow_ = false;
};

// ---------------------------------------------------------------- LE helpers
inline void put_u16(uint8_t* p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
inline void put_i16(uint8_t* p, int16_t v) { put_u16(p, (uint16_t)v); }
inline void put_u32(uint8_t* p, uint32_t v) {
  p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
inline void put_i32(uint8_t* p, int32_t v) { put_u32(p, (uint32_t)v); }
void put_f32(uint8_t* p, float v);
inline uint16_t get_u16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline int16_t get_i16(const uint8_t* p) { return (int16_t)get_u16(p); }
inline uint32_t get_u32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
inline int32_t get_i32(const uint8_t* p) { return (int32_t)get_u32(p); }
float get_f32(const uint8_t* p);

// Python-compatible conversions: int(round(x)) uses round-half-to-even.
int16_t clamp_i16(double x);
int32_t round_i32(double x);
uint16_t clamp_u16(double x);

// ---------------------------------------------------------------- payloads
// Each builder writes into p and returns the payload length.
constexpr size_t STATE_LEN = 35;
constexpr size_t INFO_LEN = 36;
constexpr size_t DRIVE_LEN = 6;
constexpr size_t DRIVE3_LEN = 8;
constexpr size_t MAX_JOINTS = 64;
constexpr size_t HELLO_LEN = 17;
constexpr size_t PARAM_LEN = 5;
constexpr size_t ACK_LEN = 3;
constexpr size_t STAND_LEN = 3;        // rear (legacy)
constexpr size_t STAND_WHICH_LEN = 4;  // + u8 which
constexpr size_t SKILL_LEN = 4;
constexpr size_t IMU_LEN = 21;
constexpr size_t ACTUATORS_LEN = 20;        // every robot
constexpr size_t ACTUATORS_FRONT_LEN = 24;  // + i16 front_stand_cdeg, i16 front_stand_cmd_cdeg

// client -> robot
size_t build_heartbeat(uint8_t* p, uint32_t t_ms);
size_t build_hello(uint8_t* p, uint8_t role, const char* name);
size_t build_drive(uint8_t* p, double v_mm_s, double w_mrad_s, int32_t ttl_ms);
size_t build_drive3(uint8_t* p, double vx_mm_s, double vy_mm_s, double w_mrad_s, int32_t ttl_ms);
size_t build_u8(uint8_t* p, uint8_t v);  // ARM / MODE / CLAIM / PARAM_GET
size_t build_param_set(uint8_t* p, uint8_t id, float value);
// Returns 0 if ssid/pass exceed 255 bytes or the total exceeds MAX_PAYLOAD.
size_t build_wifi_set(uint8_t* p, const char* ssid, const char* pass);
size_t build_emote_led(uint8_t* p, uint8_t r, uint8_t g, uint8_t b, uint8_t pattern);
// which 0 (rear) omits the trailing byte (3-byte legacy payload), else 4 bytes.
size_t build_stand(uint8_t* p, uint8_t mode, double angle_cdeg, uint8_t which = STAND_REAR);
size_t build_skill(uint8_t* p, uint8_t skill_id, uint8_t action, double arg);

// robot -> client
struct State {
  uint32_t t_ms = 0;
  double pitch_deg = 0;
  double pitch_rate_dps = 0;
  double yaw_rate_dps = 0;
  double v_left = 0;   // mm/s
  double v_right = 0;  // mm/s
  double x_mm = 0;
  double y_mm = 0;
  double heading_deg = 0;
  double vbat_mv = 0;
  uint8_t state = 0;
  uint8_t faults = 0;
  uint8_t owner = 0;
  double cmd_v = 0;  // mm/s
  double cmd_w = 0;  // mrad/s
  double loop_us = 0;
};
size_t build_state(uint8_t* p, const State& s);
bool parse_state(const uint8_t* p, size_t len, State* s);

size_t build_info(uint8_t* p, uint8_t board, uint8_t motor, uint8_t caps, const char* fw,
                  const char* name);
size_t build_param(uint8_t* p, uint8_t id, float value);
// Text is truncated to fit max_text bytes (and MAX_PAYLOAD-1).
size_t build_log(uint8_t* p, uint8_t level, const char* text, size_t max_text = MAX_PAYLOAD - 1);
size_t build_ack(uint8_t* p, uint8_t acked_type, uint8_t acked_seq, uint8_t status);
// JOINTS: u8 count + count x i16 mrad. count is capped at MAX_JOINTS.
size_t build_joints(uint8_t* p, const double* angles_rad, size_t count);

// IMU / ACTUATORS in engineering units (protocol.py Imu / Actuators).
struct Imu {
  uint32_t t_ms = 0;
  double ax = 0, ay = 0, az = 0;  // g
  double gx = 0, gy = 0, gz = 0;  // deg/s
  double pitch = 0, roll = 0;     // deg
  double accel_trust = 0;         // 0..1
};
size_t build_imu(uint8_t* p, const Imu& m);
bool parse_imu(const uint8_t* p, size_t len, Imu* m);

struct Actuators {
  uint32_t t_ms = 0;
  double thrust_l = 0, thrust_r = 0;  // m/s²
  double duty_l = 0, duty_r = 0;      // -1..1
  double stand_deg = 0, stand_cmd_deg = 0;
  uint8_t phase = 0;
  uint8_t skill_id = 0;
  double skill_t_ms = 0;
  // Front kickstand (24-byte payload). has_front = false -> the 20-byte payload of robots without one.
  bool has_front = false;
  double front_stand_deg = 0, front_stand_cmd_deg = 0;
};
size_t build_actuators(uint8_t* p, const Actuators& a);
// Accepts the 20-byte (has_front = false) and the 24-byte payload.
bool parse_actuators(const uint8_t* p, size_t len, Actuators* a);

// ---------------------------------------------------------------- parsers
struct Drive {
  int16_t v_mm_s;
  int16_t w_mrad_s;
  uint16_t ttl_ms;
};
bool parse_drive(const uint8_t* p, size_t len, Drive* d);
struct Drive3 {
  int16_t vx_mm_s;
  int16_t vy_mm_s;
  int16_t w_mrad_s;
  uint16_t ttl_ms;
};
bool parse_drive3(const uint8_t* p, size_t len, Drive3* d);
// angles_mrad must hold MAX_JOINTS entries.
bool parse_joints(const uint8_t* p, size_t len, int16_t* angles_mrad, size_t* count);
bool parse_heartbeat(const uint8_t* p, size_t len, uint32_t* t_ms);
// name_out must hold 17 bytes (NUL-terminated).
bool parse_hello(const uint8_t* p, size_t len, uint8_t* role, char* name_out);
bool parse_u8(const uint8_t* p, size_t len, uint8_t* v);
bool parse_param(const uint8_t* p, size_t len, uint8_t* id, float* value);  // PARAM / PARAM_SET
// ssid_out / pass_out must hold 33 / 65 bytes. Returns false on malformed payload
// or SSID > 32 / password > 64 bytes (802.11 limits).
bool parse_wifi_set(const uint8_t* p, size_t len, char* ssid_out, char* pass_out);
struct Emote {
  uint8_t r, g, b, pattern;
};
bool parse_emote(const uint8_t* p, size_t len, Emote* e);
struct Info {
  uint8_t proto, board, motor, caps;
  char fw[17];
  char name[17];
};
bool parse_info(const uint8_t* p, size_t len, Info* info);
struct Ack {
  uint8_t acked_type, acked_seq, status;
};
bool parse_ack(const uint8_t* p, size_t len, Ack* a);
struct Stand {
  uint8_t mode;
  int16_t angle_cdeg;
  uint8_t which;  // StandWhich, STAND_REAR for the 3-byte payload
};
// Accepts 3 bytes (which = rear) or 4 bytes.
bool parse_stand(const uint8_t* p, size_t len, Stand* s);
struct Skill {
  uint8_t skill_id, action;
  int16_t arg;
};
bool parse_skill(const uint8_t* p, size_t len, Skill* s);

}  // namespace fwp1
