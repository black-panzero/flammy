// Crab moves parity with the sim: replay every scenario of test/data/moves_reference.json (written by
// test/gen_moves_reference.py from robots/crab/sim/crab_moves.py) and compare the runner state, the
// running id, the foot targets and the LOG event lines. Plus the supervisor's SKILL rules for moves
// and property checks (reachable, in limits, every pose move ends on the stance).
#include <unity.h>

#include "near.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include <string>

#include "crab_moves.h"
#include "crab_state.h"
#include "mini_json.h"
#include "repo_path.h"

using namespace crab;

static Kinematics K;
static mj::Value g_root;
static bool g_loaded = false;
constexpr double TOL_FEET_M = 1e-6;

void setUp(void) {}
void tearDown(void) {}

static bool load() {
  if (g_loaded) return true;
  std::string path = repo::find("robots/crab/firmware/test/data/moves_reference.json"), text;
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

static void test_catalogue_matches_sim(void) {
  TEST_ASSERT_TRUE_MESSAGE(load(), "moves_reference.json not found / invalid");
  const auto& ms = g_root["moves"].arr;
  TEST_ASSERT_EQUAL_INT(20, (int)ms.size());
  for (const mj::Value& m : ms) {
    const moves::MoveDef* d = moves::find((uint8_t)m["id"].num);
    TEST_ASSERT_TRUE(d != nullptr);
    TEST_ASSERT_EQUAL_STRING(m["name"].str.c_str(), d->name);
    TEST_ASSERT_EQUAL_INT(m["kind"].str == "gait" ? moves::GAIT : moves::POSE, d->kind);
    EXPECT_NEAR_MSG(1e-12, m["duration_s"].num, d->duration_s, d->name);
  }
  TEST_ASSERT_TRUE(moves::find(31) == nullptr);
  TEST_ASSERT_TRUE(moves::find(52) == nullptr);
}

static void test_replay_scenarios(void) {
  TEST_ASSERT_TRUE(load());
  const double dt = g_root["dt"].num;
  const int every = (int)g_root["record_every"].num;
  const GaitConfig cfg = cfg_of(g_root["cfg"]);
  const double max_turn = g_root["cfg"]["max_turn_mrad_s"].num;
  double worst = 0;
  int nrec = 0, nev = 0;
  for (const mj::Value& sc : g_root["scenarios"].arr) {
    GaitEngine g(K, g_root["foot_radius_m"].num);
    g.reset(cfg.body_height_mm / 1000.0);
    moves::MoveRunner r(g);
    const auto& recs = sc["records"].arr;
    const auto& evs = sc["events"].arr;
    size_t ri = 0, ei = 0;
    const int ticks = (int)sc["ticks"].num;
    for (int tick = 1; tick <= ticks; ++tick) {
      for (const mj::Value& c : sc["cmds"].arr) {
        if ((int)c["tick"].num != tick) continue;
        if (c["op"].str == "start") r.start((uint8_t)c["id"].num, (int16_t)c["arg"].num);
        else r.stop(c["why"].str.c_str());
      }
      Vec3 feet[LEGS];
      if (!(r.busy() && r.update(dt, cfg, max_turn, 0.0, 0.0, 0.0, feet)))
        g.update(dt, 0.0, 0.0, 0.0, cfg, 0.0, 0.0, 0.0, feet);
      char ev[moves::MoveRunner::EVENT_LEN], msg[160];
      while (r.pop_event(ev)) {
        snprintf(msg, sizeof msg, "%.40s tick %d: event '%.60s'", sc["name"].str.c_str(), tick, ev);
        TEST_ASSERT_TRUE_MESSAGE(ei < evs.size(), msg);
        TEST_ASSERT_EQUAL_INT_MESSAGE((int)evs[ei]["tick"].num, tick, msg);
        TEST_ASSERT_TRUE_MESSAGE(evs[ei]["text"].str == ev, msg);
        ++ei; ++nev;
      }
      if (tick % every) continue;
      const mj::Value& rec = recs[ri++];
      snprintf(msg, sizeof msg, "%.40s tick %d", sc["name"].str.c_str(), tick);
      TEST_ASSERT_EQUAL_INT_MESSAGE((int)rec["state"].num, (int)r.state(), msg);
      TEST_ASSERT_EQUAL_INT_MESSAGE((int)rec["id"].num, (int)r.id(), msg);
      const auto& fr = rec["feet"].arr;
      for (int i = 0; i < LEGS; ++i) {
        const double d[3] = {feet[i].x - fr[3 * i].num, feet[i].y - fr[3 * i + 1].num, feet[i].z - fr[3 * i + 2].num};
        for (double v : d) if (fabs(v) > worst) worst = fabs(v);
        EXPECT_NEAR_MSG(TOL_FEET_M, fr[3 * i].num, feet[i].x, msg);
        EXPECT_NEAR_MSG(TOL_FEET_M, fr[3 * i + 1].num, feet[i].y, msg);
        EXPECT_NEAR_MSG(TOL_FEET_M, fr[3 * i + 2].num, feet[i].z, msg);
      }
      ++nrec;
    }
    TEST_ASSERT_EQUAL_INT_MESSAGE((int)evs.size(), (int)ei, sc["name"].str.c_str());
  }
  printf("moves parity: %d records, %d events, worst foot error %.3g m\n", nrec, nev, worst);
}

static void test_pose_moves_reachable_and_end_on_stance(void) {
  Vec3 base[LEGS];
  K.neutral(0.22, 0.11, base);
  for (uint8_t id = moves::MOVE_FIRST; id <= moves::MOVE_LAST; ++id) {
    const moves::MoveDef* m = moves::find(id);
    if (m->kind != moves::POSE) continue;
    for (double t = 0.0; t <= m->duration_s + 1e-9; t += 0.01) {
      double b[6], L[LEGS][3], q[JOINTS];
      Vec3 out[LEGS];
      moves::pose(id, t, b, L);
      moves::compose(base, b, L, out);
      char msg[80];
      snprintf(msg, sizeof msg, "%s t=%.2f", m->name, t);
      TEST_ASSERT_TRUE_MESSAGE(K.ik_all(out, q), msg);
      for (int i = 0; i < LEGS; ++i) TEST_ASSERT_TRUE_MESSAGE(K.within_limits(q + 3 * i), msg);
    }
    double b[6], L[LEGS][3];
    moves::pose(id, m->duration_s, b, L);
    for (double v : b) TEST_ASSERT_TRUE(v == 0.0);
  }
}

static void test_supervisor_move_rules(void) {
  Supervisor s;
  SupConfig c;
  uint8_t hello[4] = {32, 1, 0, 0}, stop[4] = {32, 0, 0, 0}, unknown[4] = {60, 1, 0, 0};
  TEST_ASSERT_EQUAL_INT(ACK_REFUSED, s.on_frame(10, proto::SRC_STUDIO, proto::T_SKILL, hello, 4, c).status);  // sitting
  TEST_ASSERT_EQUAL_INT(ACK_UNKNOWN_SKILL, s.on_frame(10, proto::SRC_STUDIO, proto::T_SKILL, unknown, 4, c).status);
  uint8_t arm = 1;
  s.on_frame(11, proto::SRC_STUDIO, proto::T_ARM, &arm, 1, c);
  s.stood_up();
  TEST_ASSERT_EQUAL_INT(S_ACTIVE, s.state());
  TEST_ASSERT_EQUAL_INT(ACK_NOT_OWNER, s.on_frame(12, proto::SRC_PHONE, proto::T_SKILL, hello, 4, c).status);
  TEST_ASSERT_EQUAL_INT(ACK_OK, s.on_frame(12, proto::SRC_STUDIO, proto::T_SKILL, hello, 4, c).status);
  uint8_t id, act;
  int16_t arg;
  TEST_ASSERT_TRUE(s.take_move_request(&id, &act, &arg));
  TEST_ASSERT_EQUAL_INT(32, id);
  TEST_ASSERT_EQUAL_INT(1, act);
  TEST_ASSERT_FALSE(s.take_move_request(&id, &act, &arg));
  TEST_ASSERT_EQUAL_INT(ACK_OK, s.on_frame(13, proto::SRC_STUDIO, proto::T_SKILL, stop, 4, c).status);
  TEST_ASSERT_TRUE(s.take_move_request(&id, &act, &arg));
  TEST_ASSERT_EQUAL_INT(0, act);
  TEST_ASSERT_FALSE(s.skill_busy());  // moves never occupy the setup-skill slot
  TEST_ASSERT_FALSE(s.drive_moving());
  uint8_t d3[8] = {80, 0, 0, 0, 0, 0, 200, 0};  // vx 80 mm/s, ttl 200 ms
  s.on_frame(14, proto::SRC_STUDIO, proto::T_DRIVE3, d3, 8, c);
  TEST_ASSERT_TRUE(s.drive_moving());
}

static void test_motion_plays_and_cancels(void) {
  GaitEngine g(K);
  Motion m(K, g);
  double q0[JOINTS] = {0};
  m.begin(q0);
  m.request(REQ_STAND, q0, 0);
  const double zero[3] = {0, 0, 0};
  GaitConfig cfg;
  for (int k = 0; k < 300 && m.mode() != MO_ACTIVE; ++k) m.step(0.01, cfg, 0, zero, 0, 0, q0);
  TEST_ASSERT_EQUAL_INT(MO_ACTIVE, m.mode());
  m.start_move(44, 0);
  for (int k = 0; k < 100; ++k) m.step(0.01, cfg, 0, zero, 0, 0, q0);
  TEST_ASSERT_EQUAL_INT(44, m.moves().id());
  m.request(REQ_SIT, q0, 0);  // disarm: blend back, then sit
  TEST_ASSERT_EQUAL_INT(moves::MoveRunner::RETURN, m.moves().state());
  for (int k = 0; k < 600 && m.mode() != MO_LIMP; ++k) m.step(0.01, cfg, 0, zero, 0, 0, q0);
  TEST_ASSERT_EQUAL_INT(MO_LIMP, m.mode());
  TEST_ASSERT_FALSE(m.moves().busy());
  char ev[moves::MoveRunner::EVENT_LEN];
  TEST_ASSERT_TRUE(m.moves().pop_event(ev));
  TEST_ASSERT_EQUAL_STRING("move clap start", ev);
  TEST_ASSERT_TRUE(m.moves().pop_event(ev));
  TEST_ASSERT_EQUAL_STRING("move clap stopped: disarmed", ev);
  m.start_move(32, 0);  // not standing: ignored
  TEST_ASSERT_FALSE(m.moves().busy());
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_catalogue_matches_sim);
  RUN_TEST(test_replay_scenarios);
  RUN_TEST(test_pose_moves_reachable_and_end_on_stance);
  RUN_TEST(test_supervisor_move_rules);
  RUN_TEST(test_motion_plays_and_cancels);
  return UNITY_END();
}
