// Gait parity with the sim: replay every scenario of test/data/gait_reference.json (written by
// test/gen_gait_reference.py from crab_sim.GaitEngine) and compare feet, joints, phase, height,
// cycle and twist. Plus property checks of the engine itself.
#include <unity.h>

#include "near.h"

#include <math.h>
#include <stdio.h>
#include <string>

#include "crab_gait.h"
#include "mini_json.h"
#include "repo_path.h"

using namespace crab;

static Kinematics K;
static mj::Value g_root;
static bool g_loaded = false;

constexpr double TOL_FEET_M = 1e-6;  // 1 micron
constexpr double TOL_Q_RAD = 1e-6;

void setUp(void) {}
void tearDown(void) {}

static bool load() {
  if (g_loaded) return true;
  std::string path = repo::find("robots/crab/firmware/test/data/gait_reference.json"), text;
  if (path.empty() || !mj::read_file(path.c_str(), text)) return false;
  mj::Parser p(text);
  g_loaded = p.parse(g_root);
  return g_loaded;
}

static GaitConfig cfg_of(const mj::Value& c) {
  GaitConfig g;
  g.step_height_mm = c["step_height_mm"].num;
  g.stride_mm = c["stride_mm"].num;
  g.body_height_mm = c["body_height_mm"].num;
  g.cycle_s = c["cycle_s"].num;
  return g;
}

static double g_worst_feet = 0, g_worst_q = 0;
static int g_records = 0;
static bool g_replay_ok = false;  // set at the end of replay(); a failed assert returns early

static void replay(const mj::Value& sc) {
  g_replay_ok = false;
  const double dt = g_root["dt"].num;
  const int every = (int)g_root["record_every"].num;
  GaitEngine g(K, g_root["foot_radius_m"].num);
  g.force_gait((int)sc["gait"].num);
  g.reset(sc["h0"].num);
  const auto& recs = sc["records"].arr;
  size_t ri = 0;
  int tick = 0;
  double wf = 0, wq = 0;
  for (const mj::Value& s : sc["segments"].arr) {
    const int n = (int)lround(s["t"].num / dt);
    const GaitConfig cfg = cfg_of(s["cfg"]);
    for (int k = 0; k < n; ++k) {
      if (s["gait"].kind == mj::Value::NUM) g.set_gait((int)s["gait"].num);
      Vec3 feet[LEGS];
      g.update(dt, s["vx"].num, s["vy"].num, s["w"].num, cfg, s["pitch"].num, s["roll"].num,
               s["level_gain"].num, feet);
      ++tick;
      if (tick % every) continue;
      TEST_ASSERT_TRUE_MESSAGE(ri < recs.size(), "more ticks than records");
      const mj::Value& r = recs[ri++];
      TEST_ASSERT_EQUAL_INT((int)r["tick"].num, tick);
      char msg[160];
      snprintf(msg, sizeof msg, "%s tick %d", sc["name"].str.c_str(), tick);
      TEST_ASSERT_TRUE_MESSAGE(g.frozen() == r["frozen"].b, msg);
      TEST_ASSERT_EQUAL_INT_MESSAGE((int)r["gait"].num, g.gait(), msg);
      EXPECT_NEAR_MSG(1e-9, r["phase"].num, g.phase(), msg);
      EXPECT_NEAR_MSG(1e-9, r["height"].num, g.height(), msg);
      EXPECT_NEAR_MSG(1e-9, r["cycle"].num, g.cycle_eff(), msg);
      for (int j = 0; j < 3; ++j) EXPECT_NEAR_MSG(1e-9, r["twist"].arr[j].num, g.twist()[j], msg);
      for (int i = 0; i < LEGS; ++i) {
        const double e[3] = {feet[i].x - r["feet"].arr[3 * i].num, feet[i].y - r["feet"].arr[3 * i + 1].num,
                             feet[i].z - r["feet"].arr[3 * i + 2].num};
        for (double v : e) if (fabs(v) > wf) wf = fabs(v);
      }
      double q[JOINTS];
      const bool ok = K.ik_all(feet, q);
      TEST_ASSERT_TRUE_MESSAGE(ok == r["ok"].b, msg);
      for (int j = 0; j < JOINTS; ++j) if (fabs(q[j] - r["q"].arr[j].num) > wq) wq = fabs(q[j] - r["q"].arr[j].num);
      ++g_records;
    }
  }
  TEST_ASSERT_EQUAL_INT((int)recs.size(), (int)ri);
  printf("  %-40s %3zu records: feet max %.3g mm, joints max %.3g mrad\n", sc["name"].str.c_str(), recs.size(),
         wf * 1e3, wq * 1e3);
  if (wf > g_worst_feet) g_worst_feet = wf;
  if (wq > g_worst_q) g_worst_q = wq;
  TEST_ASSERT_TRUE(wf < TOL_FEET_M);
  TEST_ASSERT_TRUE(wq < TOL_Q_RAD);
  g_replay_ok = true;
}

static void test_reference_loads(void) {
  TEST_ASSERT_TRUE_MESSAGE(load(), "cannot read test/data/gait_reference.json (run test/gen_gait_reference.py)");
  TEST_ASSERT_TRUE(g_root["scenarios"].arr.size() >= 7);
  EXPECT_NEAR(1e-12, 0.01, g_root["dt"].num);
}

static void test_parity_all_scenarios(void) {
  TEST_ASSERT_TRUE(load());
  for (const mj::Value& sc : g_root["scenarios"].arr) {
    replay(sc);
    TEST_ASSERT_TRUE_MESSAGE(g_replay_ok, sc["name"].str.c_str());
  }
  printf("  TOTAL %d records: feet max %.3g mm, joints max %.3g mrad\n", g_records, g_worst_feet * 1e3, g_worst_q * 1e3);
}

static void test_gait_tables(void) {
  EXPECT_NEAR(1e-12, 0.5, GAITS[GAIT_TRIPOD].duty);
  EXPECT_NEAR(1e-12, 2.0 / 3.0, GAITS[GAIT_RIPPLE].duty);
  EXPECT_NEAR(1e-12, 5.0 / 6.0, GAITS[GAIT_WAVE].duty);
  // never two neighbouring legs in swing together (ripple / wave): sample the cycle
  for (int gi = 1; gi <= 2; ++gi) {
    for (int k = 0; k < 600; ++k) {
      const double ph = k / 600.0;
      for (int i = 0; i < LEGS; ++i) {
        const int j = (i + 1) % LEGS;
        const bool si = fmod(ph + GAITS[gi].offset[i], 1.0) >= GAITS[gi].duty;
        const bool sj = fmod(ph + GAITS[gi].offset[j], 1.0) >= GAITS[gi].duty;
        TEST_ASSERT_FALSE_MESSAGE(si && sj, GAITS[gi].name);
      }
    }
  }
}

static void test_stride_limit_and_smooth_stop(void) {
  GaitEngine g(K);
  g.reset(0.11);
  GaitConfig c;
  double vx = 0.5, vy = 0.0, w = 0.0;
  const double cyc = g.limit_twist(vx, vy, w, c.stride_mm / 1000.0, c.cycle_s, 0.5);
  EXPECT_NEAR(1e-12, MIN_CYCLE_S, cyc);
  EXPECT_NEAR(1e-9, 0.06 / (0.5 * 0.4), vx);  // stance stroke = stride exactly
  // walk, then command zero: the gait settles the feet on the neutral circle and freezes
  Vec3 f[LEGS];
  for (int k = 0; k < 200; ++k) g.update(0.01, 0.1, 0.0, 0.0, c, 0, 0, 0, f);
  TEST_ASSERT_FALSE(g.frozen());
  int k = 0;
  for (; k < 500 && !g.frozen(); ++k) g.update(0.01, 0, 0, 0, c, 0, 0, 0, f);
  TEST_ASSERT_TRUE(g.frozen());
  for (int i = 0; i < LEGS; ++i) {
    EXPECT_NEAR(0.004, g.neutral()[i].x, f[i].x);
    EXPECT_NEAR(0.004, g.neutral()[i].y, f[i].y);
    EXPECT_NEAR(1e-12, g.neutral()[i].z, f[i].z);  // all feet down
  }
  printf("  smooth stop: frozen %d ticks after the zero command\n", k);
}

static void test_pending_gait_applies_at_stop(void) {
  GaitEngine g(K);
  g.reset(0.11);
  GaitConfig c;
  Vec3 f[LEGS];
  for (int k = 0; k < 50; ++k) g.update(0.01, 0.08, 0, 0, c, 0, 0, 0, f);
  g.set_gait(GAIT_WAVE);
  TEST_ASSERT_EQUAL_INT(GAIT_TRIPOD, g.gait());
  TEST_ASSERT_EQUAL_INT(GAIT_WAVE, g.pending_gait());
  for (int k = 0; k < 500 && g.pending_gait() >= 0; ++k) g.update(0.01, 0, 0, 0, c, 0, 0, 0, f);
  TEST_ASSERT_EQUAL_INT(GAIT_WAVE, g.gait());
  TEST_ASSERT_TRUE(g.frozen());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_reference_loads);
  RUN_TEST(test_parity_all_scenarios);
  RUN_TEST(test_gait_tables);
  RUN_TEST(test_stride_limit_and_smooth_stop);
  RUN_TEST(test_pending_gait_applies_at_stop);
  return UNITY_END();
}
