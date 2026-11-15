// FWP1 conformance: every vector in protocol/test_vectors.json must encode
// byte-for-byte from its decoded (semantic) fields and decode back, plus the
// CRC check value and the COBS example.
#include <unity.h>

#include <string>
#include <vector>

#include "fwp1.h"
#include "mini_json.h"
#include "repo_path.h"

using namespace fwp1;

static mj::Value g_root;
static bool g_loaded = false;

void setUp(void) {}
void tearDown(void) {}

static bool load() {
  if (g_loaded) return true;
  std::string path = repo::find("protocol/test_vectors.json");
  std::string text;
  if (path.empty() || !mj::read_file(path.c_str(), text)) return false;
  mj::Parser p(text);
  g_loaded = p.parse(g_root);
  return g_loaded;
}

static void test_vectors_file_loads(void) {
  TEST_ASSERT_TRUE_MESSAGE(load(), "cannot read/parse protocol/test_vectors.json");
  TEST_ASSERT_EQUAL_STRING("FWP1", g_root["protocol"].str.c_str());
  TEST_ASSERT_TRUE(g_root["vectors"].arr.size() >= 25);
}

static void test_crc_check_value(void) {
  TEST_ASSERT_TRUE(load());
  const uint8_t s[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  uint16_t crc = crc16(s, sizeof s);
  TEST_ASSERT_EQUAL_HEX16(0x29B1, crc);
  unsigned expect = (unsigned)strtoul(g_root["crc_check_123456789"].str.c_str(), nullptr, 16);
  TEST_ASSERT_EQUAL_HEX16(expect, crc);
}

static void test_cobs_example(void) {
  TEST_ASSERT_TRUE(load());
  auto in = mj::unhex(g_root["cobs_example"]["in_hex"].str);
  auto expect = mj::unhex(g_root["cobs_example"]["out_hex"].str);
  uint8_t out[64];
  size_t n = cobs_encode(in.data(), in.size(), out, sizeof out);
  TEST_ASSERT_EQUAL_STRING(g_root["cobs_example"]["out_hex"].str.c_str(), mj::hex(out, n).c_str());
  // decode (without the trailing delimiter)
  uint8_t dec[64];
  size_t m = cobs_decode(expect.data(), expect.size() - 1, dec, sizeof dec);
  TEST_ASSERT_EQUAL_INT(in.size(), m);
  TEST_ASSERT_EQUAL_MEMORY_MESSAGE(in.data(), dec, m, "cobs decode");
  // streaming receiver
  CobsReceiver rx;
  size_t got = 0;
  for (uint8_t b : expect) got = rx.push(b);
  TEST_ASSERT_EQUAL_INT(in.size(), got);
  TEST_ASSERT_EQUAL_MEMORY_MESSAGE(in.data(), rx.frame(), got, "cobs receiver");
}

static void test_cobs_roundtrip_all_vectors_and_edge_cases(void) {
  TEST_ASSERT_TRUE(load());
  std::vector<std::vector<uint8_t>> cases;
  for (auto& v : g_root["vectors"].arr) cases.push_back(mj::unhex(v["frame_hex"].str));
  std::vector<uint8_t> run254(254, 0x55), run255(255, 0x66), zeros(10, 0), max(240);
  for (size_t i = 0; i < max.size(); ++i) max[i] = (uint8_t)i;
  cases.push_back(run254);
  cases.push_back(run255);
  cases.push_back(zeros);
  cases.push_back(max);
  for (auto& c : cases) {
    uint8_t enc[300], dec[300];
    size_t n = cobs_encode(c.data(), c.size(), enc, sizeof enc);
    TEST_ASSERT_TRUE_MESSAGE(n > 0, "cobs encode overflow");
    TEST_ASSERT_EQUAL_INT(0, enc[n - 1]);
    for (size_t i = 0; i + 1 < n; ++i) TEST_ASSERT_TRUE_MESSAGE(enc[i] != 0, "zero inside COBS");
    size_t m = cobs_decode(enc, n - 1, dec, sizeof dec);
    TEST_ASSERT_EQUAL_INT(c.size(), m);
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(c.data(), dec, m, "cobs roundtrip");
  }
}

// Build the payload for a vector from its *decoded* fields (semantic encode).
static size_t build_from_decoded(const mj::Value& v, uint8_t* p, std::string& why) {
  const mj::Value& d = v["decoded"];
  const int type = (int)v["type"].num;
  switch (type) {
    case T_HEARTBEAT: return build_heartbeat(p, (uint32_t)d["t_ms"].num);
    case T_HELLO: return build_hello(p, (uint8_t)d["role"].num, d["name"].str.c_str());
    case T_DRIVE: return build_drive(p, d["v_mm_s"].num, d["w_mrad_s"].num, (int32_t)d["ttl_ms"].num);
    case T_DRIVE3:
      return build_drive3(p, d["vx_mm_s"].num, d["vy_mm_s"].num, d["w_mrad_s"].num, (int32_t)d["ttl_ms"].num);
    case T_JOINTS: {
      double a[MAX_JOINTS];
      size_t n = d["angles_rad"].arr.size();
      if (n > MAX_JOINTS || n != (size_t)d["count"].num) { why = "joints count"; return 0; }
      for (size_t i = 0; i < n; ++i) a[i] = d["angles_rad"].arr[i].num;
      return build_joints(p, a, n);
    }
    case T_ESTOP:
    case T_PARAM_SAVE: return 0;
    case T_ARM:
    case T_MODE:
    case T_CLAIM:
    case T_PARAM_GET: return build_u8(p, (uint8_t)d["value"].num);
    case T_PARAM_SET: return build_param_set(p, (uint8_t)d["id"].num, (float)d["value"].num);
    case T_PARAM: return build_param(p, (uint8_t)d["id"].num, (float)d["value"].num);
    case T_WIFI_SET: {
      // decoded dict has no fields: parse the payload, then rebuild it.
      auto pl = mj::unhex(v["payload_hex"].str);
      char ssid[33], pass[65];
      if (!parse_wifi_set(pl.data(), pl.size(), ssid, pass)) { why = "parse_wifi_set"; return 0; }
      return build_wifi_set(p, ssid, pass);
    }
    case T_EMOTE_LED: {
      auto pl = mj::unhex(v["payload_hex"].str);
      Emote e;
      if (!parse_emote(pl.data(), pl.size(), &e)) { why = "parse_emote"; return 0; }
      return build_emote_led(p, e.r, e.g, e.b, e.pattern);
    }
    case T_STATE: {
      State s;
      s.t_ms = (uint32_t)d["t_ms"].num;
      s.pitch_deg = d["pitch_deg"].num;
      s.pitch_rate_dps = d["pitch_rate_dps"].num;
      s.yaw_rate_dps = d["yaw_rate_dps"].num;
      s.v_left = d["v_left"].num;
      s.v_right = d["v_right"].num;
      s.x_mm = d["x_mm"].num;
      s.y_mm = d["y_mm"].num;
      s.heading_deg = d["heading_deg"].num;
      s.vbat_mv = d["vbat_mv"].num;
      s.state = (uint8_t)d["state"].num;
      s.faults = (uint8_t)d["faults"].num;
      s.owner = (uint8_t)d["owner"].num;
      s.cmd_v = d["cmd_v"].num;
      s.cmd_w = d["cmd_w"].num;
      s.loop_us = d["loop_us"].num;
      return build_state(p, s);
    }
    case T_INFO: {
      static const char* boards[] = {"ESP32", "ESP32-S2", "ESP32-S3", "ESP32-C3", "ESP32-C6"};
      uint8_t board = 255;
      for (uint8_t i = 0; i < 5; ++i)
        if (d["board"].str == boards[i]) board = i;
      uint8_t motor = d["motor"].str == "dc"          ? MOTOR_DC
                      : d["motor"].str == "servo_bus" ? MOTOR_SERVO_BUS
                      : d["motor"].str == "dc_multi"  ? MOTOR_DC_MULTI
                                                      : MOTOR_STEPPER;
      return build_info(p, board, motor, (uint8_t)d["caps"].num, d["fw"].str.c_str(), d["name"].str.c_str());
    }
    case T_LOG: return build_log(p, (uint8_t)d["level"].num, d["text"].str.c_str());
    case T_STAND: return build_stand(p, (uint8_t)d["mode"].num, d["angle_cdeg"].num, (uint8_t)d["which"].num);
    case T_SKILL: return build_skill(p, (uint8_t)d["skill_id"].num, (uint8_t)d["action"].num, d["arg"].num);
    case T_IMU: {
      Imu m;
      m.t_ms = (uint32_t)d["t_ms"].num;
      m.ax = d["ax"].num; m.ay = d["ay"].num; m.az = d["az"].num;
      m.gx = d["gx"].num; m.gy = d["gy"].num; m.gz = d["gz"].num;
      m.pitch = d["pitch"].num; m.roll = d["roll"].num; m.accel_trust = d["accel_trust"].num;
      return build_imu(p, m);
    }
    case T_ACTUATORS: {
      Actuators a;
      a.t_ms = (uint32_t)d["t_ms"].num;
      a.thrust_l = d["thrust_l"].num; a.thrust_r = d["thrust_r"].num;
      a.duty_l = d["duty_l"].num; a.duty_r = d["duty_r"].num;
      a.stand_deg = d["stand_deg"].num; a.stand_cmd_deg = d["stand_cmd_deg"].num;
      a.phase = (uint8_t)d["phase"].num; a.skill_id = (uint8_t)d["skill_id"].num;
      a.skill_t_ms = d["skill_t_ms"].num;
      a.has_front = d["front_stand_deg"].kind == mj::Value::NUM;  // null: robot without a front stand
      a.front_stand_deg = d["front_stand_deg"].num; a.front_stand_cmd_deg = d["front_stand_cmd_deg"].num;
      return build_actuators(p, a);
    }
    case T_ACK:
      return build_ack(p, (uint8_t)d["acked_type"].num, (uint8_t)d["acked_seq"].num, (uint8_t)d["status"].num);
  }
  why = "unknown type";
  return 0;
}

static void test_every_vector_encodes_byte_for_byte(void) {
  TEST_ASSERT_TRUE(load());
  int checked = 0;
  for (auto& v : g_root["vectors"].arr) {
    const std::string& name = v["name"].str;
    uint8_t payload[MAX_PAYLOAD];
    std::string why;
    size_t n = build_from_decoded(v, payload, why);
    TEST_ASSERT_TRUE_MESSAGE(why.empty(), (name + ": " + why).c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v["payload_hex"].str.c_str(), mj::hex(payload, n).c_str(),
                                     (name + " payload").c_str());
    uint8_t frame[MAX_FRAME];
    size_t fl = encode(frame, sizeof frame, (uint8_t)v["type"].num, (uint8_t)v["seq"].num,
                       (uint8_t)v["src"].num, payload, n);
    TEST_ASSERT_TRUE_MESSAGE(fl > 0, (name + " encode").c_str());
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v["frame_hex"].str.c_str(), mj::hex(frame, fl).c_str(),
                                     (name + " frame").c_str());
    ++checked;
  }
  TEST_ASSERT_EQUAL_INT(g_root["vectors"].arr.size(), checked);
}

static void test_every_vector_decodes(void) {
  TEST_ASSERT_TRUE(load());
  for (auto& v : g_root["vectors"].arr) {
    const std::string& name = v["name"].str;
    const char* nm = name.c_str();
    auto fr = mj::unhex(v["frame_hex"].str);
    Frame f;
    TEST_ASSERT_EQUAL_INT_MESSAGE(DEC_OK, decode(fr.data(), fr.size(), &f), nm);
    TEST_ASSERT_EQUAL_INT_MESSAGE((int)v["type"].num, f.type, nm);
    TEST_ASSERT_EQUAL_INT_MESSAGE((int)v["seq"].num, f.seq, nm);
    TEST_ASSERT_EQUAL_INT_MESSAGE((int)v["src"].num, f.src, nm);
    TEST_ASSERT_EQUAL_STRING_MESSAGE(v["payload_hex"].str.c_str(), mj::hex(f.payload, f.len).c_str(), nm);
    const mj::Value& d = v["decoded"];
    switch (f.type) {
      case T_HEARTBEAT: {
        uint32_t t;
        TEST_ASSERT_TRUE(parse_heartbeat(f.payload, f.len, &t));
        TEST_ASSERT_EQUAL_INT_MESSAGE((long long)d["t_ms"].num, t, nm);
      } break;
      case T_HELLO: {
        uint8_t role;
        char name16[17];
        TEST_ASSERT_TRUE(parse_hello(f.payload, f.len, &role, name16));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["role"].num, role, nm);
        TEST_ASSERT_EQUAL_STRING_MESSAGE(d["name"].str.c_str(), name16, nm);
      } break;
      case T_DRIVE: {
        Drive dr;
        TEST_ASSERT_TRUE(parse_drive(f.payload, f.len, &dr));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["v_mm_s"].num, dr.v_mm_s, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["w_mrad_s"].num, dr.w_mrad_s, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["ttl_ms"].num, dr.ttl_ms, nm);
      } break;
      case T_DRIVE3: {
        Drive3 dr;
        TEST_ASSERT_TRUE(parse_drive3(f.payload, f.len, &dr));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["vx_mm_s"].num, dr.vx_mm_s, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["vy_mm_s"].num, dr.vy_mm_s, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["w_mrad_s"].num, dr.w_mrad_s, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["ttl_ms"].num, dr.ttl_ms, nm);
        Drive bad;
        TEST_ASSERT_FALSE(parse_drive(f.payload, f.len, &bad));  // 8-byte payload is not a DRIVE
      } break;
      case T_JOINTS: {
        int16_t mrad[MAX_JOINTS];
        size_t n = 0;
        TEST_ASSERT_TRUE(parse_joints(f.payload, f.len, mrad, &n));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["count"].num, (int)n, nm);
        for (size_t i = 0; i < n; ++i)
          TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-9, d["angles_rad"].arr[i].num, mrad[i] / 1000.0, nm);
        TEST_ASSERT_FALSE(parse_joints(f.payload, f.len - 1, mrad, &n));  // truncated
      } break;
      case T_ARM:
      case T_MODE:
      case T_CLAIM:
      case T_PARAM_GET: {
        uint8_t x;
        TEST_ASSERT_TRUE(parse_u8(f.payload, f.len, &x));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["value"].num, x, nm);
      } break;
      case T_PARAM_SET:
      case T_PARAM: {
        uint8_t id;
        float val;
        TEST_ASSERT_TRUE(parse_param(f.payload, f.len, &id, &val));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["id"].num, id, nm);
        TEST_ASSERT_FLOAT_WITHIN_MESSAGE(1e-6, d["value"].num, val, nm);
      } break;
      case T_WIFI_SET: {
        char ssid[33], pass[65];
        TEST_ASSERT_TRUE(parse_wifi_set(f.payload, f.len, ssid, pass));
        TEST_ASSERT_EQUAL_STRING("HomeNet", ssid);
        TEST_ASSERT_EQUAL_STRING("s3cret!", pass);
      } break;
      case T_STATE: {
        State s;
        TEST_ASSERT_TRUE(parse_state(f.payload, f.len, &s));
        TEST_ASSERT_EQUAL_INT_MESSAGE((long long)d["t_ms"].num, s.t_ms, nm);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["pitch_deg"].num, s.pitch_deg);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["pitch_rate_dps"].num, s.pitch_rate_dps);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["yaw_rate_dps"].num, s.yaw_rate_dps);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["v_left"].num, s.v_left);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["v_right"].num, s.v_right);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["x_mm"].num, s.x_mm);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["y_mm"].num, s.y_mm);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["heading_deg"].num, s.heading_deg);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["vbat_mv"].num, s.vbat_mv);
        TEST_ASSERT_EQUAL_INT((int)d["state"].num, s.state);
        TEST_ASSERT_EQUAL_INT((int)d["faults"].num, s.faults);
        TEST_ASSERT_EQUAL_INT((int)d["owner"].num, s.owner);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["cmd_v"].num, s.cmd_v);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["cmd_w"].num, s.cmd_w);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["loop_us"].num, s.loop_us);
      } break;
      case T_INFO: {
        Info in;
        TEST_ASSERT_TRUE(parse_info(f.payload, f.len, &in));
        TEST_ASSERT_EQUAL_INT((int)d["proto"].num, in.proto);
        TEST_ASSERT_EQUAL_INT((int)d["caps"].num, in.caps);
        TEST_ASSERT_EQUAL_INT(BOARD_ESP32S3, in.board);
        TEST_ASSERT_EQUAL_INT(MOTOR_STEPPER, in.motor);
        TEST_ASSERT_EQUAL_STRING(d["fw"].str.c_str(), in.fw);
        TEST_ASSERT_EQUAL_STRING(d["name"].str.c_str(), in.name);
      } break;
      case T_LOG: {
        TEST_ASSERT_EQUAL_INT((int)d["level"].num, f.payload[0]);
        std::string text((const char*)f.payload + 1, f.len - 1);
        TEST_ASSERT_EQUAL_STRING(d["text"].str.c_str(), text.c_str());
      } break;
      case T_STAND: {
        Stand st;
        TEST_ASSERT_TRUE(parse_stand(f.payload, f.len, &st));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["mode"].num, st.mode, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["angle_cdeg"].num, st.angle_cdeg, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["which"].num, st.which, nm);
        TEST_ASSERT_FALSE(parse_stand(f.payload, 2, &st));
        TEST_ASSERT_FALSE(parse_stand(f.payload, 5, &st));
        if (f.len == STAND_LEN) TEST_ASSERT_EQUAL_INT_MESSAGE(STAND_REAR, st.which, nm);  // legacy 3 bytes
      } break;
      case T_SKILL: {
        Skill sk;
        TEST_ASSERT_TRUE(parse_skill(f.payload, f.len, &sk));
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["skill_id"].num, sk.skill_id, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["action"].num, sk.action, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)d["arg"].num, sk.arg, nm);
      } break;
      case T_IMU: {
        Imu m;
        TEST_ASSERT_TRUE(parse_imu(f.payload, f.len, &m));
        TEST_ASSERT_EQUAL_INT_MESSAGE((long long)d["t_ms"].num, m.t_ms, nm);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["ax"].num, m.ax);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["az"].num, m.az);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["gy"].num, m.gy);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["pitch"].num, m.pitch);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["roll"].num, m.roll);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["accel_trust"].num, m.accel_trust);
      } break;
      case T_ACTUATORS: {
        Actuators a;
        TEST_ASSERT_TRUE(parse_actuators(f.payload, f.len, &a));
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["thrust_l"].num, a.thrust_l);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["duty_l"].num, a.duty_l);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["stand_deg"].num, a.stand_deg);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["stand_cmd_deg"].num, a.stand_cmd_deg);
        TEST_ASSERT_EQUAL_INT((int)d["phase"].num, a.phase);
        TEST_ASSERT_EQUAL_INT((int)d["skill_id"].num, a.skill_id);
        TEST_ASSERT_FLOAT_WITHIN(1e-9, d["skill_t_ms"].num, a.skill_t_ms);
        const bool front = d["front_stand_deg"].kind == mj::Value::NUM;
        TEST_ASSERT_EQUAL_INT_MESSAGE(front ? 1 : 0, a.has_front ? 1 : 0, nm);
        TEST_ASSERT_EQUAL_INT_MESSAGE(front ? (int)ACTUATORS_FRONT_LEN : (int)ACTUATORS_LEN, f.len, nm);
        if (front) {
          TEST_ASSERT_FLOAT_WITHIN(1e-9, d["front_stand_deg"].num, a.front_stand_deg);
          TEST_ASSERT_FLOAT_WITHIN(1e-9, d["front_stand_cmd_deg"].num, a.front_stand_cmd_deg);
        } else {
          TEST_ASSERT_FLOAT_WITHIN(1e-9, 0.0, a.front_stand_deg);
        }
        TEST_ASSERT_FALSE(parse_actuators(f.payload, f.len - 1, &a));
        TEST_ASSERT_FALSE(parse_actuators(f.payload, 22, &a));
      } break;
      case T_ACK: {
        Ack a;
        TEST_ASSERT_TRUE(parse_ack(f.payload, f.len, &a));
        TEST_ASSERT_EQUAL_INT((int)d["acked_type"].num, a.acked_type);
        TEST_ASSERT_EQUAL_INT((int)d["acked_seq"].num, a.acked_seq);
        TEST_ASSERT_EQUAL_INT((int)d["status"].num, a.status);
      } break;
      default: break;
    }
  }
}

static void test_decode_rejects_corruption(void) {
  TEST_ASSERT_TRUE(load());
  auto fr = mj::unhex(g_root["vectors"].arr[2]["frame_hex"].str);  // drive
  Frame f;
  auto bad = fr;
  bad[7] ^= 0x01;
  TEST_ASSERT_EQUAL_INT(DEC_BAD_CRC, decode(bad.data(), bad.size(), &f));
  bad = fr;
  bad[0] = 0xF2;
  TEST_ASSERT_EQUAL_INT(DEC_BAD_MAGIC, decode(bad.data(), bad.size(), &f));
  TEST_ASSERT_EQUAL_INT(DEC_LEN_MISMATCH, decode(fr.data(), fr.size() - 1, &f));
  TEST_ASSERT_EQUAL_INT(DEC_SHORT, decode(fr.data(), 5, &f));
  // payload too long
  uint8_t big[MAX_PAYLOAD + 1] = {0}, out[MAX_FRAME + 8];
  TEST_ASSERT_EQUAL_INT(0, encode(out, sizeof out, T_LOG, 0, SRC_ROBOT, big, sizeof big));
  TEST_ASSERT_EQUAL_INT(MAX_FRAME, encode(out, sizeof out, T_LOG, 0, SRC_ROBOT, big, MAX_PAYLOAD));
}

static void test_python_rounding_semantics(void) {
  // int(round(x)) is half-to-even; int() truncates.
  TEST_ASSERT_EQUAL_INT(2, clamp_i16(2.5));
  TEST_ASSERT_EQUAL_INT(4, clamp_i16(3.5));
  TEST_ASSERT_EQUAL_INT(-2, clamp_i16(-2.5));
  TEST_ASSERT_EQUAL_INT(32767, clamp_i16(1e9));
  TEST_ASSERT_EQUAL_INT(-32768, clamp_i16(-1e9));
  TEST_ASSERT_EQUAL_INT(65535, clamp_u16(70000));
  TEST_ASSERT_EQUAL_INT(5003, clamp_u16(5003.9));
  // heading wrap: 190 deg -> -170 deg
  State s;
  s.heading_deg = 190.0;
  uint8_t p[STATE_LEN];
  build_state(p, s);
  TEST_ASSERT_EQUAL_INT(-17000, get_i16(p + 22));
  // DRIVE ttl clamp to 1000
  uint8_t d[DRIVE_LEN];
  build_drive(d, 0, 0, 5000);
  TEST_ASSERT_EQUAL_INT(1000, get_u16(d + 4));
  uint8_t d3[DRIVE3_LEN];
  build_drive3(d3, 0, 0, 0, -5);
  TEST_ASSERT_EQUAL_INT(0, get_u16(d3 + 6));
  // JOINTS: count capped at 64, mrad rounding half-to-even
  double many[80] = {0};
  many[0] = 0.0025;  // 2.5 mrad -> 2
  uint8_t jp[1 + 2 * 80];
  TEST_ASSERT_EQUAL_INT(1 + 2 * MAX_JOINTS, build_joints(jp, many, 80));
  TEST_ASSERT_EQUAL_INT(MAX_JOINTS, jp[0]);
  TEST_ASSERT_EQUAL_INT(2, get_i16(jp + 1));
}

// WIFI_SET with an empty SSID (and empty password) = forget the stored network.
static void test_wifi_set_forget(void) {
  uint8_t p[8];
  char ssid[33], pass[65];
  const size_t n = build_wifi_set(p, "", "");
  TEST_ASSERT_EQUAL_INT(2, (int)n);
  TEST_ASSERT_TRUE(parse_wifi_set(p, n, ssid, pass));
  TEST_ASSERT_EQUAL_STRING("", ssid);
  TEST_ASSERT_EQUAL_STRING("", pass);
  const uint8_t bad[] = {0, 1, 'x'};  // empty SSID with a password: malformed
  TEST_ASSERT_FALSE(parse_wifi_set(bad, sizeof bad, ssid, pass));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_vectors_file_loads);
  RUN_TEST(test_crc_check_value);
  RUN_TEST(test_cobs_example);
  RUN_TEST(test_cobs_roundtrip_all_vectors_and_edge_cases);
  RUN_TEST(test_every_vector_encodes_byte_for_byte);
  RUN_TEST(test_every_vector_decodes);
  RUN_TEST(test_decode_rejects_corruption);
  RUN_TEST(test_python_rounding_semantics);
  RUN_TEST(test_wifi_set_forget);
  return UNITY_END();
}
