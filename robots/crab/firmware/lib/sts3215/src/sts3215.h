// Feetech SCS/STS serial bus servo protocol (STS3215), packet layer + bus driver.
//
// Register map and packet format verified (Nov 2026) against two public sources:
//   [1] Feetech's own Arduino library FTServo_Arduino, src/SMS_STS.h (memory table),
//       src/INST.h (instructions), src/SCS.cpp (writeBuf / syncWrite / Read / Ping / Ack /
//       syncReadPacketTx framing and checksums), src/SMS_STS.cpp (WritePosEx / SyncWritePosEx
//       7-byte block at ACC=41, sign bit 15 for position/speed, bit 10 for load):
//       https://github.com/ftservo/FTServo_Arduino (branch master, files dated 2024.11-12)
//   [2] Hugging Face LeRobot v0.3.3, src/lerobot/motors/feetech/tables.py
//       STS_SMS_SERIES_CONTROL_TABLE (same addresses/sizes; STS3215 = 4096 steps/rev):
//       https://github.com/huggingface/lerobot/blob/v0.3.3/src/lerobot/motors/feetech/tables.py
//
// Packet: FF FF ID LEN INSTR PARAM... CHK, LEN = nparams + 2, CHK = ~(ID + LEN + INSTR + params)
// (low byte). Status reply: FF FF ID LEN ERR PARAM... CHK. Multi-byte registers are little
// endian on the STS series (SCS series is big endian: FTServo `End` = 0 for STS).
// Broadcast ID 0xFE never replies; SYNC WRITE always goes to 0xFE.
//
// Pure C++11, no Arduino, no heap. The Bus talks to a Port (half-duplex UART at 1 Mbaud on the
// robot, a simulated servo chain in the native tests).
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace sts {

// ---- instructions [1] INST.h
constexpr uint8_t INST_PING = 0x01;
constexpr uint8_t INST_READ = 0x02;
constexpr uint8_t INST_WRITE = 0x03;
constexpr uint8_t INST_REG_WRITE = 0x04;
constexpr uint8_t INST_REG_ACTION = 0x05;
constexpr uint8_t INST_RESET = 0x0A;
constexpr uint8_t INST_SYNC_READ = 0x82;
constexpr uint8_t INST_SYNC_WRITE = 0x83;

constexpr uint8_t BROADCAST_ID = 0xFE;

// ---- memory table [1] SMS_STS.h, [2] tables.py
// EPROM (write needs LOCK = 0 first)
constexpr uint8_t REG_MODEL_L = 3;            // 2 bytes, read-only
constexpr uint8_t REG_ID = 5;
constexpr uint8_t REG_BAUD_RATE = 6;          // 0 = 1 Mbaud
constexpr uint8_t REG_MIN_ANGLE_LIMIT_L = 9;  // 2 bytes
constexpr uint8_t REG_MAX_ANGLE_LIMIT_L = 11; // 2 bytes
constexpr uint8_t REG_OFS_L = 31;             // homing offset, 2 bytes (sign bit 11)
constexpr uint8_t REG_MODE = 33;              // 0 position servo, 1 wheel (constant speed)
// SRAM
constexpr uint8_t REG_TORQUE_ENABLE = 40;     // 0 off, 1 on, 128 = set current position as 2048
constexpr uint8_t REG_ACC = 41;               // unit 100 step/s^2, 0 = no ramp (max)
constexpr uint8_t REG_GOAL_POSITION_L = 42;   // 2 bytes
constexpr uint8_t REG_GOAL_TIME_L = 44;       // 2 bytes (unused on STS: 0)
constexpr uint8_t REG_GOAL_SPEED_L = 46;      // 2 bytes, step/s, 0 = max
constexpr uint8_t REG_TORQUE_LIMIT_L = 48;    // 2 bytes, 0..1000 (0.1 %)
constexpr uint8_t REG_LOCK = 55;              // EPROM lock: 0 unlocked, 1 locked
constexpr uint8_t REG_PRESENT_POSITION_L = 56;// 2 bytes, sign bit 15
constexpr uint8_t REG_PRESENT_SPEED_L = 58;   // 2 bytes, sign bit 15
constexpr uint8_t REG_PRESENT_LOAD_L = 60;    // 2 bytes, sign bit 10, 0.1 %
constexpr uint8_t REG_PRESENT_VOLTAGE = 62;   // 0.1 V
constexpr uint8_t REG_PRESENT_TEMPERATURE = 63;  // deg C
constexpr uint8_t REG_STATUS = 65;
constexpr uint8_t REG_MOVING = 66;
constexpr uint8_t REG_PRESENT_CURRENT_L = 69; // 2 bytes, sign bit 15

constexpr uint8_t FEEDBACK_LEN = 8;           // 56..63: position, speed, load, voltage, temperature
constexpr uint8_t POS_BLOCK_LEN = 7;          // 41..47: acc, goal pos, goal time, goal speed

constexpr int STEPS_PER_REV = 4096;           // STS3215: 0.088 deg / step
constexpr int CENTER = 2048;
constexpr int POS_MAX = 4095;
constexpr int SPEED_MAX = 3400;               // step/s (~5 rad/s); 0.222 s/60 deg @ 12 V = ~3070

constexpr size_t MAX_PACKET = 256;            // LEN is one byte

// ---- encodings
uint8_t checksum(const uint8_t* body, size_t n);  // ~sum(body) (body = ID .. last param)
// Sign-magnitude as used by STS (bit `sign_bit` = negative).
uint16_t encode_sm(int v, int sign_bit = 15);
int decode_sm(uint16_t raw, int sign_bit = 15);

// ---- packet builders: return the packet length (0 if it does not fit `cap`)
size_t build(uint8_t* out, size_t cap, uint8_t id, uint8_t instr, const uint8_t* params, size_t n);
size_t build_ping(uint8_t* out, size_t cap, uint8_t id);
size_t build_read(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, uint8_t len);
size_t build_write(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, const uint8_t* data, size_t n);
size_t build_write_byte(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, uint8_t v);
size_t build_torque_enable(uint8_t* out, size_t cap, uint8_t id, bool on);
// Generic SYNC WRITE: `count` blocks of `len` bytes (data = count*len, block k for ids[k]).
size_t build_sync_write(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                        size_t count, const uint8_t* data);
// SYNC WRITE of the 7-byte position block at ACC (41): acc, goal pos, goal time 0, goal speed
// (identical to FTServo SyncWritePosEx). speed/acc may be null (0 = servo maximum).
size_t build_sync_write_pos(uint8_t* out, size_t cap, const uint8_t* ids, size_t count,
                            const int16_t* pos, const uint16_t* speed, const uint8_t* acc);
size_t build_sync_read(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                       size_t count);

// ---- status (reply) packets
struct Status {
  uint8_t id;
  uint8_t error;  // servo status byte (0 = ok; bits: voltage, sensor, temperature, current, angle, overload)
  uint8_t n;      // parameter count
  uint8_t params[MAX_PACKET];
};

// Streaming parser: push bytes, returns true when a complete, checksum-valid status packet is in
// status(). Resynchronises on FF FF; counts checksum errors.
class StatusParser {
 public:
  bool push(uint8_t b);
  const Status& status() const { return st_; }
  void reset() { state_ = 0; }
  uint32_t crc_errors() const { return crc_errors_; }

 private:
  Status st_ = {};
  uint8_t state_ = 0, len_ = 0, idx_ = 0, sum_ = 0;
  uint32_t crc_errors_ = 0;
};

struct Feedback {
  int16_t position;    // steps (0..4095)
  int16_t speed;       // step/s
  int16_t load;        // 0.1 % of max torque, signed
  uint8_t voltage_dv;  // 0.1 V
  uint8_t temp_c;
};
// Decode the 8 bytes read from REG_PRESENT_POSITION_L.
bool decode_feedback(const uint8_t* p, size_t n, Feedback* fb);

// ---- joint angle <-> servo steps
// steps = CENTER + dir * q * 4096 / 2pi + offset, clamped to 0..4095
int16_t rad_to_steps(double q, int dir, int offset_steps);
double steps_to_rad(int steps, int dir, int offset_steps);
// Goal speed for moving dq rad in dt_s (with margin), step/s, clamped to [min_steps, SPEED_MAX].
uint16_t speed_for(double dq, double dt_s, double margin, uint16_t min_steps);

// ---- bus
class Port {
 public:
  virtual ~Port() {}
  virtual void write(const uint8_t* p, size_t n) = 0;  // returns once the bytes left the wire
  // Read one byte, waiting up to timeout_us. Returns -1 on timeout.
  virtual int read_byte(uint32_t timeout_us) = 0;
  virtual void flush_rx() = 0;
};

class Bus {
 public:
  explicit Bus(Port& port, uint32_t reply_timeout_us = 2000) : port_(port), timeout_us_(reply_timeout_us) {}

  bool ping(uint8_t id, uint8_t* error = nullptr);
  // READ len bytes from addr. Returns false on timeout / checksum / wrong id.
  bool read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* error = nullptr);
  bool write(uint8_t id, uint8_t addr, const uint8_t* data, size_t n);  // waits for the ack (unless broadcast)
  bool write_byte(uint8_t id, uint8_t addr, uint8_t v) { return write(id, addr, &v, 1); }
  bool torque(uint8_t id, bool on) { return write_byte(id, REG_TORQUE_ENABLE, on ? 1 : 0); }
  void torque_all(bool on);  // broadcast, no reply
  bool read_feedback(uint8_t id, Feedback* fb);
  // SYNC READ of the feedback block. ok[k] = servo ids[k] answered. Returns the number answered.
  int sync_read_feedback(const uint8_t* ids, size_t count, Feedback* fb, bool* ok);
  void sync_write_pos(const uint8_t* ids, size_t count, const int16_t* pos, const uint16_t* speed,
                      const uint8_t* acc);
  // EPROM tools (bring-up): change an ID, set the current position as the centre (2048).
  bool set_id(uint8_t id, uint8_t new_id);
  bool calibrate_center(uint8_t id) { return write_byte(id, REG_TORQUE_ENABLE, 128); }

  uint32_t timeouts() const { return timeouts_; }
  uint32_t crc_errors() const { return parser_.crc_errors(); }

 private:
  bool wait_status(uint8_t id, Status* st);
  Port& port_;
  uint32_t timeout_us_;
  StatusParser parser_;
  uint32_t timeouts_ = 0;
  uint8_t tx_[MAX_PACKET];
};

}  // namespace sts
