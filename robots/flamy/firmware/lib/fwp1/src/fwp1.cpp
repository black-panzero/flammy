#include "fwp1.h"

#include <math.h>
#include <string.h>

namespace fwp1 {

uint16_t crc16(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

size_t encode(uint8_t* out, size_t cap, uint8_t type, uint8_t seq, uint8_t src,
              const uint8_t* payload, size_t len) {
  if (len > MAX_PAYLOAD) return 0;
  const size_t total = HEADER + len + CRC_LEN;
  if (cap < total) return 0;
  out[0] = MAGIC;
  out[1] = VERSION;
  out[2] = type;
  out[3] = seq;
  out[4] = src;
  out[5] = (uint8_t)len;
  if (len) memmove(out + HEADER, payload, len);
  put_u16(out + HEADER + len, crc16(out, HEADER + len));
  return total;
}

DecodeResult decode(const uint8_t* buf, size_t n, Frame* out) {
  if (n < HEADER + CRC_LEN) return DEC_SHORT;
  if (buf[0] != MAGIC || buf[1] != VERSION) return DEC_BAD_MAGIC;
  const size_t len = buf[5];
  if (len > MAX_PAYLOAD || n != HEADER + len + CRC_LEN) return DEC_LEN_MISMATCH;
  if (get_u16(buf + HEADER + len) != crc16(buf, HEADER + len)) return DEC_BAD_CRC;
  out->type = buf[2];
  out->seq = buf[3];
  out->src = buf[4];
  out->len = (uint8_t)len;
  out->payload = buf + HEADER;
  return DEC_OK;
}

// Mirrors protocol.py cobs_encode exactly (including the new block started
// right after a full 254-byte run).
size_t cobs_encode(const uint8_t* in, size_t n, uint8_t* out, size_t cap) {
  if (cap < 2) return 0;
  size_t o = 0, idx = 0;
  uint8_t code = 1;
  out[o++] = 0;  // placeholder for first code
  for (size_t i = 0; i < n; ++i) {
    const uint8_t b = in[i];
    if (b == 0) {
      out[idx] = code;
      idx = o;
      if (o >= cap) return 0;
      out[o++] = 0;
      code = 1;
    } else {
      if (o >= cap) return 0;
      out[o++] = b;
      ++code;
      if (code == 0xFF) {
        out[idx] = code;
        idx = o;
        if (o >= cap) return 0;
        out[o++] = 0;
        code = 1;
      }
    }
  }
  out[idx] = code;
  if (o >= cap) return 0;
  out[o++] = 0;  // delimiter
  return o;
}

size_t cobs_decode(const uint8_t* in, size_t n, uint8_t* out, size_t cap) {
  size_t i = 0, o = 0;
  while (i < n) {
    const uint8_t code = in[i++];
    if (code == 0) return 0;  // zero is never valid inside a COBS block
    for (uint8_t k = 1; k < code; ++k) {
      if (i >= n || o >= cap) return 0;
      const uint8_t b = in[i++];
      if (b == 0) return 0;
      out[o++] = b;
    }
    if (code != 0xFF && i < n) {
      if (o >= cap) return 0;
      out[o++] = 0;
    }
  }
  return o;
}

size_t CobsReceiver::push(uint8_t b) {
  if (b != 0) {
    if (n_ < sizeof(enc_)) {
      enc_[n_++] = b;
    } else {
      overflow_ = true;
    }
    return 0;
  }
  // delimiter
  size_t out = 0;
  if (!overflow_ && n_ > 0) out = cobs_decode(enc_, n_, dec_, sizeof(dec_));
  n_ = 0;
  overflow_ = false;
  return out;
}

void put_f32(uint8_t* p, float v) {
  uint32_t u;
  static_assert(sizeof(float) == 4, "float must be IEEE-754 binary32");
  memcpy(&u, &v, 4);
  put_u32(p, u);
}

float get_f32(const uint8_t* p) {
  uint32_t u = get_u32(p);
  float v;
  memcpy(&v, &u, 4);
  return v;
}

// Python's round() is round-half-to-even; nearbyint() in the default FE_TONEAREST
// mode does the same.
int16_t clamp_i16(double x) {
  if (x != x) return 0;
  double r = nearbyint(x);
  if (r < -32768.0) return -32768;
  if (r > 32767.0) return 32767;
  return (int16_t)r;
}

int32_t round_i32(double x) {
  if (x != x) return 0;
  double r = nearbyint(x);
  if (r < -2147483648.0) return INT32_MIN;
  if (r > 2147483647.0) return INT32_MAX;
  return (int32_t)r;
}

// Python: max(0, min(65535, int(x))) -> int() truncates toward zero.
uint16_t clamp_u16(double x) {
  if (x != x) return 0;
  double t = trunc(x);
  if (t < 0) return 0;
  if (t > 65535.0) return 65535;
  return (uint16_t)t;
}

static void put_name16(uint8_t* p, const char* s) {
  memset(p, 0, 16);
  if (!s) return;
  size_t n = strlen(s);
  if (n > 16) n = 16;
  memcpy(p, s, n);
}

static void get_name16(const uint8_t* p, char* out) {
  size_t n = 0;
  while (n < 16 && p[n] != 0) ++n;
  memcpy(out, p, n);
  out[n] = 0;
}

size_t build_heartbeat(uint8_t* p, uint32_t t_ms) {
  put_u32(p, t_ms);
  return 4;
}

size_t build_hello(uint8_t* p, uint8_t role, const char* name) {
  p[0] = role;
  put_name16(p + 1, name);
  return HELLO_LEN;
}

size_t build_drive(uint8_t* p, double v_mm_s, double w_mrad_s, int32_t ttl_ms) {
  put_i16(p, clamp_i16(v_mm_s));
  put_i16(p + 2, clamp_i16(w_mrad_s));
  int32_t ttl = ttl_ms < 0 ? 0 : (ttl_ms > 1000 ? 1000 : ttl_ms);
  put_u16(p + 4, (uint16_t)ttl);
  return DRIVE_LEN;
}

size_t build_drive3(uint8_t* p, double vx_mm_s, double vy_mm_s, double w_mrad_s, int32_t ttl_ms) {
  put_i16(p, clamp_i16(vx_mm_s));
  put_i16(p + 2, clamp_i16(vy_mm_s));
  put_i16(p + 4, clamp_i16(w_mrad_s));
  int32_t ttl = ttl_ms < 0 ? 0 : (ttl_ms > 1000 ? 1000 : ttl_ms);
  put_u16(p + 6, (uint16_t)ttl);
  return DRIVE3_LEN;
}

size_t build_u8(uint8_t* p, uint8_t v) {
  p[0] = v;
  return 1;
}

size_t build_param_set(uint8_t* p, uint8_t id, float value) {
  p[0] = id;
  put_f32(p + 1, value);
  return PARAM_LEN;
}

size_t build_wifi_set(uint8_t* p, const char* ssid, const char* pass) {
  size_t s = strlen(ssid), w = strlen(pass);
  if (s > 255 || w > 255 || 2 + s + w > MAX_PAYLOAD) return 0;
  p[0] = (uint8_t)s;
  memcpy(p + 1, ssid, s);
  p[1 + s] = (uint8_t)w;
  memcpy(p + 2 + s, pass, w);
  return 2 + s + w;
}

size_t build_emote_led(uint8_t* p, uint8_t r, uint8_t g, uint8_t b, uint8_t pattern) {
  p[0] = r;
  p[1] = g;
  p[2] = b;
  p[3] = pattern;
  return 4;
}

size_t build_state(uint8_t* p, const State& s) {
  // Python: h = ((heading + 180) % 360) - 180 with floor-mod semantics.
  double h = fmod(s.heading_deg + 180.0, 360.0);
  if (h < 0) h += 360.0;
  h -= 180.0;
  put_u32(p + 0, s.t_ms);
  put_i16(p + 4, clamp_i16(s.pitch_deg * 100.0));
  put_i16(p + 6, clamp_i16(s.pitch_rate_dps * 10.0));
  put_i16(p + 8, clamp_i16(s.yaw_rate_dps * 10.0));
  put_i16(p + 10, clamp_i16(s.v_left));
  put_i16(p + 12, clamp_i16(s.v_right));
  put_i32(p + 14, round_i32(s.x_mm));
  put_i32(p + 18, round_i32(s.y_mm));
  put_i16(p + 22, clamp_i16(h * 100.0));
  put_u16(p + 24, clamp_u16(s.vbat_mv));
  p[26] = s.state;
  p[27] = s.faults;
  p[28] = s.owner;
  put_i16(p + 29, clamp_i16(s.cmd_v));
  put_i16(p + 31, clamp_i16(s.cmd_w));
  put_u16(p + 33, clamp_u16(s.loop_us));
  return STATE_LEN;
}

bool parse_state(const uint8_t* p, size_t len, State* s) {
  if (len != STATE_LEN) return false;
  s->t_ms = get_u32(p);
  s->pitch_deg = get_i16(p + 4) / 100.0;
  s->pitch_rate_dps = get_i16(p + 6) / 10.0;
  s->yaw_rate_dps = get_i16(p + 8) / 10.0;
  s->v_left = get_i16(p + 10);
  s->v_right = get_i16(p + 12);
  s->x_mm = get_i32(p + 14);
  s->y_mm = get_i32(p + 18);
  s->heading_deg = get_i16(p + 22) / 100.0;
  s->vbat_mv = get_u16(p + 24);
  s->state = p[26];
  s->faults = p[27];
  s->owner = p[28];
  s->cmd_v = get_i16(p + 29);
  s->cmd_w = get_i16(p + 31);
  s->loop_us = get_u16(p + 33);
  return true;
}

size_t build_info(uint8_t* p, uint8_t board, uint8_t motor, uint8_t caps, const char* fw,
                  const char* name) {
  p[0] = VERSION;
  p[1] = board;
  p[2] = motor;
  p[3] = caps;
  put_name16(p + 4, fw);
  put_name16(p + 20, name);
  return INFO_LEN;
}

size_t build_param(uint8_t* p, uint8_t id, float value) { return build_param_set(p, id, value); }

size_t build_log(uint8_t* p, uint8_t level, const char* text, size_t max_text) {
  if (max_text > MAX_PAYLOAD - 1) max_text = MAX_PAYLOAD - 1;
  size_t n = text ? strlen(text) : 0;
  if (n > max_text) n = max_text;
  p[0] = level;
  if (n) memcpy(p + 1, text, n);
  return 1 + n;
}

size_t build_ack(uint8_t* p, uint8_t acked_type, uint8_t acked_seq, uint8_t status) {
  p[0] = acked_type;
  p[1] = acked_seq;
  p[2] = status;
  return ACK_LEN;
}

size_t build_joints(uint8_t* p, const double* angles_rad, size_t count) {
  if (count > MAX_JOINTS) count = MAX_JOINTS;
  p[0] = (uint8_t)count;
  for (size_t i = 0; i < count; ++i) put_i16(p + 1 + 2 * i, clamp_i16(angles_rad[i] * 1000.0));
  return 1 + 2 * count;
}

bool parse_drive3(const uint8_t* p, size_t len, Drive3* d) {
  if (len != DRIVE3_LEN) return false;
  d->vx_mm_s = get_i16(p);
  d->vy_mm_s = get_i16(p + 2);
  d->w_mrad_s = get_i16(p + 4);
  d->ttl_ms = get_u16(p + 6);
  return true;
}

bool parse_joints(const uint8_t* p, size_t len, int16_t* angles_mrad, size_t* count) {
  if (len < 1) return false;
  const size_t n = p[0];
  if (n > MAX_JOINTS || len != 1 + 2 * n) return false;
  for (size_t i = 0; i < n; ++i) angles_mrad[i] = get_i16(p + 1 + 2 * i);
  *count = n;
  return true;
}

bool parse_drive(const uint8_t* p, size_t len, Drive* d) {
  if (len != DRIVE_LEN) return false;
  d->v_mm_s = get_i16(p);
  d->w_mrad_s = get_i16(p + 2);
  d->ttl_ms = get_u16(p + 4);
  return true;
}

bool parse_heartbeat(const uint8_t* p, size_t len, uint32_t* t_ms) {
  if (len != 4) return false;
  *t_ms = get_u32(p);
  return true;
}

bool parse_hello(const uint8_t* p, size_t len, uint8_t* role, char* name_out) {
  if (len != HELLO_LEN) return false;
  *role = p[0];
  get_name16(p + 1, name_out);
  return true;
}

bool parse_u8(const uint8_t* p, size_t len, uint8_t* v) {
  if (len != 1) return false;
  *v = p[0];
  return true;
}

bool parse_param(const uint8_t* p, size_t len, uint8_t* id, float* value) {
  if (len != PARAM_LEN) return false;
  *id = p[0];
  *value = get_f32(p + 1);
  return true;
}

bool parse_wifi_set(const uint8_t* p, size_t len, char* ssid_out, char* pass_out) {
  if (len < 2) return false;
  const size_t s = p[0];
  if (1 + s + 1 > len) return false;
  const size_t w = p[1 + s];
  if (2 + s + w != len) return false;
  if (s == 0 || s > 32 || w > 64) return false;
  memcpy(ssid_out, p + 1, s);
  ssid_out[s] = 0;
  memcpy(pass_out, p + 2 + s, w);
  pass_out[w] = 0;
  return true;
}

bool parse_emote(const uint8_t* p, size_t len, Emote* e) {
  if (len != 4) return false;
  e->r = p[0];
  e->g = p[1];
  e->b = p[2];
  e->pattern = p[3];
  return true;
}

bool parse_info(const uint8_t* p, size_t len, Info* info) {
  if (len != INFO_LEN) return false;
  info->proto = p[0];
  info->board = p[1];
  info->motor = p[2];
  info->caps = p[3];
  get_name16(p + 4, info->fw);
  get_name16(p + 20, info->name);
  return true;
}

bool parse_ack(const uint8_t* p, size_t len, Ack* a) {
  if (len != ACK_LEN) return false;
  a->acked_type = p[0];
  a->acked_seq = p[1];
  a->status = p[2];
  return true;
}

}  // namespace fwp1
