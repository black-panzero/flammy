// Feetech STS packets: bytes against hand-checked examples (Feetech protocol manual examples
// PING / READ, and FTServo_Arduino SCS::writeBuf / syncWrite / syncReadPacketTx framing, all
// checksums worked by hand), sign-magnitude encodings, the status parser, angle conversions, and
// the Bus driver against a simulated chain of 18 servos (memory table per servo).
#include <unity.h>

#include "near.h"

#include <math.h>
#include <string.h>
#include <deque>
#include <map>
#include <vector>

#include "crab_ik.h"
#include "sts3215.h"

using namespace sts;

void setUp(void) {}
void tearDown(void) {}

#define EXPECT_BYTES(exp, got, n)                                     \
  do {                                                                \
    TEST_ASSERT_EQUAL_INT_MESSAGE(sizeof(exp), (n), "packet length"); \
    TEST_ASSERT_EQUAL_MEMORY_MESSAGE(exp, got, sizeof(exp), #exp);    \
  } while (0)

static void test_ping_and_read_examples(void) {
  uint8_t b[64];
  // Feetech manual: PING ID 1 -> FF FF 01 02 01 FB
  const uint8_t ping[] = {0xFF, 0xFF, 0x01, 0x02, 0x01, 0xFB};
  EXPECT_BYTES(ping, b, build_ping(b, sizeof b, 1));
  // READ ID 1, present position (56 = 0x38), 2 bytes -> FF FF 01 04 02 38 02 BE
  const uint8_t rd[] = {0xFF, 0xFF, 0x01, 0x04, 0x02, 0x38, 0x02, 0xBE};
  EXPECT_BYTES(rd, b, build_read(b, sizeof b, 1, REG_PRESENT_POSITION_L, 2));
}

static void test_write_examples(void) {
  uint8_t b[64];
  // torque enable ID 1: FF FF 01 04 03 28 01 CE
  const uint8_t te[] = {0xFF, 0xFF, 0x01, 0x04, 0x03, 0x28, 0x01, 0xCE};
  EXPECT_BYTES(te, b, build_torque_enable(b, sizeof b, 1, true));
  // FTServo WritePosEx(1, 2048, 1000, 50): WRITE at ACC(41): acc, pos LE, time 0, speed LE
  const uint8_t wp[] = {0xFF, 0xFF, 0x01, 0x0A, 0x03, 0x29, 0x32, 0x00, 0x08, 0x00, 0x00, 0xE8, 0x03, 0xA3};
  const uint8_t blk[] = {50, 0x00, 0x08, 0, 0, 0xE8, 0x03};
  EXPECT_BYTES(wp, b, build_write(b, sizeof b, 1, REG_ACC, blk, sizeof blk));
}

static void test_sync_write_and_read_examples(void) {
  uint8_t b[256];
  // SYNC WRITE positions 2048 / 1024 to ids 1, 2 (speed 0 = max, acc 0):
  // LEN = (7+1)*2+4 = 0x14
  const uint8_t sw[] = {0xFF, 0xFF, 0xFE, 0x14, 0x83, 0x29, 0x07,
                        0x01, 0x00, 0x00, 0x08, 0x00, 0x00, 0x00, 0x00,
                        0x02, 0x00, 0x00, 0x04, 0x00, 0x00, 0x00, 0x00, 0x2B};
  const uint8_t ids[] = {1, 2};
  const int16_t pos[] = {2048, 1024};
  EXPECT_BYTES(sw, b, build_sync_write_pos(b, sizeof b, ids, 2, pos, nullptr, nullptr));
  // SYNC READ 8 bytes from 56 of ids 1, 2: FF FF FE 06 82 38 08 01 02 36
  const uint8_t sr[] = {0xFF, 0xFF, 0xFE, 0x06, 0x82, 0x38, 0x08, 0x01, 0x02, 0x36};
  EXPECT_BYTES(sr, b, build_sync_read(b, sizeof b, REG_PRESENT_POSITION_L, FEEDBACK_LEN, ids, 2));
  // full crab frame: 18 servos fit one packet (152 bytes = 1.52 ms at 1 Mbaud)
  uint8_t ids18[18];
  int16_t p18[18];
  uint16_t v18[18];
  for (int i = 0; i < 18; ++i) { ids18[i] = (uint8_t)(i + 1); p18[i] = 2048; v18[i] = 100; }
  const size_t n = build_sync_write_pos(b, sizeof b, ids18, 18, p18, v18, nullptr);
  TEST_ASSERT_EQUAL_INT(152, n);
  TEST_ASSERT_EQUAL_INT(148, b[3]);
  TEST_ASSERT_EQUAL_INT(checksum(b + 2, n - 3), b[n - 1]);
}

static void test_sign_magnitude(void) {
  TEST_ASSERT_EQUAL_INT(0x8000 | 100, encode_sm(-100));
  TEST_ASSERT_EQUAL_INT(-100, decode_sm(0x8000 | 100));
  TEST_ASSERT_EQUAL_INT(-5, decode_sm(0x0400 | 5, 10));  // load: bit 10
  TEST_ASSERT_EQUAL_INT(1000, decode_sm(1000, 10));
  const uint8_t fb[] = {0x00, 0x08, 0x2C, 0x81, 0x05, 0x04, 121, 37};
  Feedback f;
  TEST_ASSERT_TRUE(decode_feedback(fb, sizeof fb, &f));
  TEST_ASSERT_EQUAL_INT(2048, f.position);
  TEST_ASSERT_EQUAL_INT(-300, f.speed);
  TEST_ASSERT_EQUAL_INT(-5, f.load);
  TEST_ASSERT_EQUAL_INT(121, f.voltage_dv);
  TEST_ASSERT_EQUAL_INT(37, f.temp_c);
}

static void test_status_parser(void) {
  StatusParser p;
  // garbage, a corrupt packet, then a valid read reply (pos 2048): FF FF 01 04 00 00 08 F2
  const uint8_t s[] = {0x12, 0xFF, 0x00, 0xFF, 0xFF, 0x01, 0x02, 0x00, 0x00,
                       0xFF, 0xFF, 0x01, 0x04, 0x00, 0x00, 0x08, 0xF2};
  int got = 0;
  for (uint8_t c : s)
    if (p.push(c)) {
      ++got;
      TEST_ASSERT_EQUAL_INT(1, p.status().id);
      TEST_ASSERT_EQUAL_INT(0, p.status().error);
      TEST_ASSERT_EQUAL_INT(2, p.status().n);
      TEST_ASSERT_EQUAL_INT(0x00, p.status().params[0]);
      TEST_ASSERT_EQUAL_INT(0x08, p.status().params[1]);
    }
  TEST_ASSERT_EQUAL_INT(1, got);
  TEST_ASSERT_EQUAL_INT(1, (int)p.crc_errors());
  // ping reply FF FF 01 02 00 FC
  const uint8_t pr[] = {0xFF, 0xFF, 0x01, 0x02, 0x00, 0xFC};
  bool ok = false;
  for (uint8_t c : pr) ok = p.push(c);
  TEST_ASSERT_TRUE(ok);
  TEST_ASSERT_EQUAL_INT(0, p.status().n);
}

static void test_angle_conversion(void) {
  TEST_ASSERT_EQUAL_INT(2048, rad_to_steps(0.0, 1, 0));
  TEST_ASSERT_EQUAL_INT(3072, rad_to_steps(M_PI / 2, 1, 0));
  TEST_ASSERT_EQUAL_INT(1024, rad_to_steps(M_PI / 2, -1, 0));
  TEST_ASSERT_EQUAL_INT(2058, rad_to_steps(0.0, 1, 10));
  TEST_ASSERT_EQUAL_INT(4095, rad_to_steps(4.0, 1, 0));  // clamped
  TEST_ASSERT_EQUAL_INT(0, rad_to_steps(-4.0, 1, 0));
  for (double q = -2.4; q <= 2.4; q += 0.1)
    for (int dir = -1; dir <= 1; dir += 2)
      EXPECT_NEAR(M_PI / 4096 + 1e-12, q, steps_to_rad(rad_to_steps(q, dir, -7), dir, -7));
  TEST_ASSERT_EQUAL_INT(SPEED_MAX, speed_for(1.0, 0.02, 1.25, 50));
  TEST_ASSERT_EQUAL_INT(50, speed_for(0.0, 0.02, 1.25, 50));
  TEST_ASSERT_EQUAL_INT((int)lround(0.05 / 0.02 * 4096 / (2 * M_PI) * 1.25), speed_for(-0.05, 0.02, 1.25, 50));
}

// ---------------------------------------------------------------- simulated servo chain
struct FakeServo {
  uint8_t mem[128];
  bool present = true;
};

class FakeBus : public Port {
 public:
  std::map<uint8_t, FakeServo> servos;
  std::deque<uint8_t> rx;
  std::vector<std::vector<uint8_t>> sent;

  void add(uint8_t id, int pos) {
    FakeServo s;
    memset(s.mem, 0, sizeof s.mem);
    s.mem[REG_ID] = id;
    s.mem[REG_LOCK] = 1;
    s.mem[REG_PRESENT_POSITION_L] = (uint8_t)pos;
    s.mem[REG_PRESENT_POSITION_L + 1] = (uint8_t)(pos >> 8);
    s.mem[REG_PRESENT_VOLTAGE] = 120;
    s.mem[REG_PRESENT_TEMPERATURE] = 30;
    servos[id] = s;
  }
  void reply(uint8_t id, const uint8_t* p, size_t n) {
    uint8_t b[300];
    size_t len = build(b, sizeof b, id, 0 /* error byte in the instr slot */, p, n);
    rx.insert(rx.end(), b, b + len);
  }
  void write(const uint8_t* p, size_t n) override {
    sent.emplace_back(p, p + n);
    TEST_ASSERT_TRUE(n >= 6 && p[0] == 0xFF && p[1] == 0xFF);
    TEST_ASSERT_EQUAL_INT(p[n - 1], checksum(p + 2, n - 3));
    const uint8_t id = p[2], ins = p[4];
    const uint8_t* prm = p + 5;
    const size_t np = p[3] - 2;
    if (ins == INST_SYNC_WRITE) {
      const uint8_t addr = prm[0], L = prm[1];
      for (size_t k = 2; k + L < np + 1; k += L + 1) {
        auto it = servos.find(prm[k]);
        if (it != servos.end() && it->second.present) memcpy(it->second.mem + addr, prm + k + 1, L);
      }
      return;
    }
    if (ins == INST_SYNC_READ) {
      const uint8_t addr = prm[0], L = prm[1];
      for (size_t k = 2; k < np; ++k) {
        auto it = servos.find(prm[k]);
        if (it != servos.end() && it->second.present) reply(prm[k], it->second.mem + addr, L);
      }
      return;
    }
    if (id == BROADCAST_ID) {
      if (ins == INST_WRITE)
        for (auto& kv : servos) memcpy(kv.second.mem + prm[0], prm + 1, np - 1);
      return;
    }
    auto it = servos.find(id);
    if (it == servos.end() || !it->second.present) return;
    FakeServo& s = it->second;
    if (ins == INST_PING) reply(id, nullptr, 0);
    if (ins == INST_READ) reply(id, s.mem + prm[0], prm[1]);
    if (ins == INST_WRITE) {
      memcpy(s.mem + prm[0], prm + 1, np - 1);
      reply(id, nullptr, 0);
      if (prm[0] == REG_ID && s.mem[REG_ID] != id) {  // re-key
        FakeServo moved = s;
        servos.erase(it);
        servos[moved.mem[REG_ID]] = moved;
      }
    }
  }
  int read_byte(uint32_t) override {
    if (rx.empty()) return -1;
    int c = rx.front();
    rx.pop_front();
    return c;
  }
  void flush_rx() override { rx.clear(); }
};

static void test_bus_ping_read_write(void) {
  FakeBus fb;
  Bus bus(fb);
  fb.add(1, 2000);
  fb.add(7, 3000);
  TEST_ASSERT_TRUE(bus.ping(1));
  TEST_ASSERT_TRUE(bus.ping(7));
  TEST_ASSERT_FALSE(bus.ping(2));
  TEST_ASSERT_EQUAL_INT(1, (int)bus.timeouts());
  Feedback f;
  TEST_ASSERT_TRUE(bus.read_feedback(7, &f));
  TEST_ASSERT_EQUAL_INT(3000, f.position);
  TEST_ASSERT_EQUAL_INT(120, f.voltage_dv);
  TEST_ASSERT_TRUE(bus.torque(1, true));
  TEST_ASSERT_EQUAL_INT(1, fb.servos[1].mem[REG_TORQUE_ENABLE]);
  bus.torque_all(false);
  TEST_ASSERT_EQUAL_INT(0, fb.servos[1].mem[REG_TORQUE_ENABLE]);
  TEST_ASSERT_TRUE(bus.set_id(7, 12));
  TEST_ASSERT_TRUE(bus.ping(12));
  TEST_ASSERT_FALSE(bus.ping(7));
  TEST_ASSERT_EQUAL_INT(1, fb.servos[12].mem[REG_LOCK]);
}

static void test_bus_sync_18(void) {
  FakeBus fb;
  Bus bus(fb);
  uint8_t ids[18];
  int16_t pos[18];
  uint16_t spd[18];
  for (int i = 0; i < 18; ++i) {
    ids[i] = (uint8_t)(i + 1);
    fb.add(ids[i], 2048);
    pos[i] = (int16_t)(1000 + 100 * i);
    spd[i] = (uint16_t)(200 + i);
  }
  bus.sync_write_pos(ids, 18, pos, spd, nullptr);
  for (int i = 0; i < 18; ++i) {
    const uint8_t* m = fb.servos[ids[i]].mem;
    TEST_ASSERT_EQUAL_INT(pos[i], m[REG_GOAL_POSITION_L] | (m[REG_GOAL_POSITION_L + 1] << 8));
    TEST_ASSERT_EQUAL_INT(spd[i], m[REG_GOAL_SPEED_L] | (m[REG_GOAL_SPEED_L + 1] << 8));
    // the fake "moves" instantly
    memcpy(fb.servos[ids[i]].mem + REG_PRESENT_POSITION_L, m + REG_GOAL_POSITION_L, 2);
  }
  fb.servos[9].present = false;  // one servo silent
  Feedback f[18];
  bool ok[18];
  TEST_ASSERT_EQUAL_INT(17, bus.sync_read_feedback(ids, 18, f, ok));
  for (int i = 0; i < 18; ++i) {
    TEST_ASSERT_TRUE(ok[i] == (ids[i] != 9));
    if (ok[i]) TEST_ASSERT_EQUAL_INT(pos[i], f[i].position);
  }
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_ping_and_read_examples);
  RUN_TEST(test_write_examples);
  RUN_TEST(test_sync_write_and_read_examples);
  RUN_TEST(test_sign_magnitude);
  RUN_TEST(test_status_parser);
  RUN_TEST(test_angle_conversion);
  RUN_TEST(test_bus_ping_read_write);
  RUN_TEST(test_bus_sync_18);
  return UNITY_END();
}
