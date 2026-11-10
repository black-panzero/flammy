#include "sts3215.h"

#include <math.h>
#include <string.h>

namespace sts {

uint8_t checksum(const uint8_t* body, size_t n) {
  uint8_t s = 0;
  for (size_t i = 0; i < n; ++i) s = (uint8_t)(s + body[i]);
  return (uint8_t)~s;
}

uint16_t encode_sm(int v, int sign_bit) {
  const uint16_t mag_mask = (uint16_t)((1u << sign_bit) - 1u);
  if (v < 0) return (uint16_t)(((unsigned)(-v) & mag_mask) | (1u << sign_bit));
  return (uint16_t)((unsigned)v & mag_mask);
}

int decode_sm(uint16_t raw, int sign_bit) {
  const uint16_t bit = (uint16_t)(1u << sign_bit);
  if (raw & bit) return -(int)(raw & (uint16_t)~bit);
  return (int)raw;
}

size_t build(uint8_t* out, size_t cap, uint8_t id, uint8_t instr, const uint8_t* params, size_t n) {
  const size_t total = n + 6;
  if (n > 253 || total > cap) return 0;
  out[0] = 0xFF;
  out[1] = 0xFF;
  out[2] = id;
  out[3] = (uint8_t)(n + 2);
  out[4] = instr;
  if (n) memcpy(out + 5, params, n);
  out[5 + n] = checksum(out + 2, n + 3);
  return total;
}

size_t build_ping(uint8_t* out, size_t cap, uint8_t id) { return build(out, cap, id, INST_PING, nullptr, 0); }

size_t build_read(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, uint8_t len) {
  const uint8_t p[2] = {addr, len};
  return build(out, cap, id, INST_READ, p, 2);
}

size_t build_write(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, const uint8_t* data, size_t n) {
  uint8_t p[MAX_PACKET];
  if (n + 1 > 253) return 0;
  p[0] = addr;
  if (n) memcpy(p + 1, data, n);
  return build(out, cap, id, INST_WRITE, p, n + 1);
}

size_t build_write_byte(uint8_t* out, size_t cap, uint8_t id, uint8_t addr, uint8_t v) {
  return build_write(out, cap, id, addr, &v, 1);
}

size_t build_torque_enable(uint8_t* out, size_t cap, uint8_t id, bool on) {
  return build_write_byte(out, cap, id, REG_TORQUE_ENABLE, on ? 1 : 0);
}

size_t build_sync_write(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                        size_t count, const uint8_t* data) {
  // params: addr, len, then per servo: id, len bytes  ([1] SCS::syncWrite: LEN = (len+1)*n + 4)
  const size_t n = 2 + count * (len + 1u);
  if (n > 253 || n + 6 > cap) return 0;
  out[0] = 0xFF;
  out[1] = 0xFF;
  out[2] = BROADCAST_ID;
  out[3] = (uint8_t)(n + 2);
  out[4] = INST_SYNC_WRITE;
  out[5] = addr;
  out[6] = len;
  size_t k = 7;
  for (size_t i = 0; i < count; ++i) {
    out[k++] = ids[i];
    memcpy(out + k, data + i * len, len);
    k += len;
  }
  out[k] = checksum(out + 2, k - 2);
  return k + 1;
}

size_t build_sync_write_pos(uint8_t* out, size_t cap, const uint8_t* ids, size_t count,
                            const int16_t* pos, const uint16_t* speed, const uint8_t* acc) {
  uint8_t data[POS_BLOCK_LEN * 32];
  if (count > 32) return 0;
  for (size_t i = 0; i < count; ++i) {
    uint8_t* b = data + i * POS_BLOCK_LEN;
    const uint16_t p = encode_sm(pos[i]);
    const uint16_t v = speed ? speed[i] : 0;
    b[0] = acc ? acc[i] : 0;
    b[1] = (uint8_t)p;
    b[2] = (uint8_t)(p >> 8);
    b[3] = 0;  // goal time
    b[4] = 0;
    b[5] = (uint8_t)v;
    b[6] = (uint8_t)(v >> 8);
  }
  return build_sync_write(out, cap, REG_ACC, POS_BLOCK_LEN, ids, count, data);
}

size_t build_sync_read(uint8_t* out, size_t cap, uint8_t addr, uint8_t len, const uint8_t* ids,
                       size_t count) {
  // [1] SCS::syncReadPacketTx: FF FF FE (n+4) 82 addr len ids... chk
  uint8_t p[MAX_PACKET];
  if (count + 2 > 253) return 0;
  p[0] = addr;
  p[1] = len;
  memcpy(p + 2, ids, count);
  return build(out, cap, BROADCAST_ID, INST_SYNC_READ, p, count + 2);
}

// ------------------------------------------------------------------ status parser
bool StatusParser::push(uint8_t b) {
  switch (state_) {
    case 0:
      if (b == 0xFF) state_ = 1;
      return false;
    case 1:
      state_ = (b == 0xFF) ? 2 : 0;
      return false;
    case 2:
      if (b == 0xFF) return false;  // extra preamble byte
      st_.id = b;
      sum_ = b;
      state_ = 3;
      return false;
    case 3:
      if (b < 2) { state_ = 0; return false; }
      len_ = b;
      sum_ = (uint8_t)(sum_ + b);
      state_ = 4;
      return false;
    case 4:
      st_.error = b;
      sum_ = (uint8_t)(sum_ + b);
      st_.n = (uint8_t)(len_ - 2);
      idx_ = 0;
      state_ = st_.n ? 5 : 6;
      return false;
    case 5:
      st_.params[idx_++] = b;
      sum_ = (uint8_t)(sum_ + b);
      if (idx_ >= st_.n) state_ = 6;
      return false;
    case 6:
    default:
      state_ = 0;
      if ((uint8_t)~sum_ == b) return true;
      ++crc_errors_;
      return false;
  }
}

bool decode_feedback(const uint8_t* p, size_t n, Feedback* fb) {
  if (n < FEEDBACK_LEN) return false;
  fb->position = (int16_t)decode_sm((uint16_t)(p[0] | (p[1] << 8)), 15);
  fb->speed = (int16_t)decode_sm((uint16_t)(p[2] | (p[3] << 8)), 15);
  fb->load = (int16_t)decode_sm((uint16_t)(p[4] | (p[5] << 8)), 10);
  fb->voltage_dv = p[6];
  fb->temp_c = p[7];
  return true;
}

// ------------------------------------------------------------------ conversions
int16_t rad_to_steps(double q, int dir, int offset_steps) {
  double s = CENTER + dir * q * (STEPS_PER_REV / (2.0 * M_PI)) + offset_steps;
  long r = lround(s);
  if (r < 0) r = 0;
  if (r > POS_MAX) r = POS_MAX;
  return (int16_t)r;
}

double steps_to_rad(int steps, int dir, int offset_steps) {
  return (double)(steps - CENTER - offset_steps) * (2.0 * M_PI / STEPS_PER_REV) * (dir < 0 ? -1.0 : 1.0);
}

uint16_t speed_for(double dq, double dt_s, double margin, uint16_t min_steps) {
  double v = fabs(dq) / dt_s * (STEPS_PER_REV / (2.0 * M_PI)) * margin;
  if (v < min_steps) v = min_steps;
  if (v > SPEED_MAX) v = SPEED_MAX;
  return (uint16_t)lround(v);
}

// ------------------------------------------------------------------ bus
bool Bus::wait_status(uint8_t id, Status* st) {
  parser_.reset();
  for (;;) {
    const int c = port_.read_byte(timeout_us_);
    if (c < 0) { ++timeouts_; return false; }
    if (parser_.push((uint8_t)c)) {
      if (parser_.status().id != id) continue;  // stray reply: keep listening
      if (st) *st = parser_.status();
      return true;
    }
  }
}

bool Bus::ping(uint8_t id, uint8_t* error) {
  port_.flush_rx();
  const size_t n = build_ping(tx_, sizeof tx_, id);
  port_.write(tx_, n);
  Status st;
  if (!wait_status(id, &st)) return false;
  if (error) *error = st.error;
  return true;
}

bool Bus::read(uint8_t id, uint8_t addr, uint8_t len, uint8_t* out, uint8_t* error) {
  port_.flush_rx();
  const size_t n = build_read(tx_, sizeof tx_, id, addr, len);
  port_.write(tx_, n);
  Status st;
  if (!wait_status(id, &st) || st.n != len) return false;
  memcpy(out, st.params, len);
  if (error) *error = st.error;
  return true;
}

bool Bus::write(uint8_t id, uint8_t addr, const uint8_t* data, size_t len) {
  port_.flush_rx();
  const size_t n = build_write(tx_, sizeof tx_, id, addr, data, len);
  if (!n) return false;
  port_.write(tx_, n);
  if (id == BROADCAST_ID) return true;
  return wait_status(id, nullptr);
}

void Bus::torque_all(bool on) {
  const size_t n = build_torque_enable(tx_, sizeof tx_, BROADCAST_ID, on);
  port_.flush_rx();
  port_.write(tx_, n);
}

bool Bus::read_feedback(uint8_t id, Feedback* fb) {
  uint8_t b[FEEDBACK_LEN];
  if (!read(id, REG_PRESENT_POSITION_L, FEEDBACK_LEN, b)) return false;
  return decode_feedback(b, FEEDBACK_LEN, fb);
}

int Bus::sync_read_feedback(const uint8_t* ids, size_t count, Feedback* fb, bool* ok) {
  for (size_t k = 0; k < count; ++k) ok[k] = false;
  port_.flush_rx();
  const size_t n = build_sync_read(tx_, sizeof tx_, REG_PRESENT_POSITION_L, FEEDBACK_LEN, ids, count);
  port_.write(tx_, n);
  // Replies arrive in id order of the request; a silent servo costs one timeout.
  parser_.reset();
  int got = 0;
  size_t answered = 0;
  while (answered < count) {
    const int c = port_.read_byte(timeout_us_);
    if (c < 0) { ++timeouts_; break; }
    if (!parser_.push((uint8_t)c)) continue;
    const Status& st = parser_.status();
    for (size_t k = 0; k < count; ++k) {
      if (ids[k] == st.id && !ok[k] && st.n == FEEDBACK_LEN) {
        ok[k] = decode_feedback(st.params, st.n, &fb[k]);
        if (ok[k]) ++got;
        break;
      }
    }
    ++answered;
  }
  return got;
}

void Bus::sync_write_pos(const uint8_t* ids, size_t count, const int16_t* pos, const uint16_t* speed,
                         const uint8_t* acc) {
  const size_t n = build_sync_write_pos(tx_, sizeof tx_, ids, count, pos, speed, acc);
  if (n) port_.write(tx_, n);
}

bool Bus::set_id(uint8_t id, uint8_t new_id) {
  if (new_id >= BROADCAST_ID) return false;
  if (!write_byte(id, REG_LOCK, 0)) return false;          // unlock EPROM
  // The reply may come from either id (FTServo's ProgramEprom example ignores it), so the
  // write is confirmed by locking the EPROM again under the new id instead.
  write_byte(id, REG_ID, new_id);
  return write_byte(new_id, REG_LOCK, 1);
}

}  // namespace sts
