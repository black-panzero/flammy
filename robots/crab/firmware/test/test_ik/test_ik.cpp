// IK / FK: geometry agrees with the CAD export and the URDF, analytic IK round-trips FK within
// 0.5 mm over the workspace, and matches the sim's CrabKinematics sample by sample.
#include <unity.h>

#include "near.h"

#include <math.h>
#include <stdio.h>
#include <string>

#include "crab_ik.h"
#include "mini_json.h"
#include "repo_path.h"

using namespace crab;

static Kinematics K;

void setUp(void) {}
void tearDown(void) {}

static double dist(const Vec3& a, const Vec3& b) {
  return sqrt((a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
}

static void test_geometry_matches_mass_properties(void) {
  std::string path = repo::find("robots/crab/cad/mass_properties.json"), text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "mass_properties.json");
  mj::Value root;
  mj::Parser p(text);
  TEST_ASSERT_TRUE(p.parse(root));
  const mj::Value& k = root["kinematics"];
  const Geometry& g = K.geometry();
  for (int i = 0; i < LEGS; ++i) EXPECT_NEAR(1e-9, k["leg_angles_deg"].arr[i].num, g.leg_angles_deg[i]);
  EXPECT_NEAR(1e-9, k["coxa_joint_xyz_m"].arr[0].num, g.coxa_r);
  EXPECT_NEAR(1e-9, k["coxa_joint_xyz_m"].arr[2].num, g.coxa_z);
  EXPECT_NEAR(1e-9, k["femur_joint_xyz_m"].arr[0].num, g.coxa_len);
  EXPECT_NEAR(1e-9, k["femur_joint_xyz_m"].arr[2].num, g.femur_dz);
  EXPECT_NEAR(1e-9, k["tibia_joint_xyz_m"].arr[0].num, g.femur_len);
  EXPECT_NEAR(1e-9, k["foot_xyz_m"].arr[0].num, g.tibia_len);
  EXPECT_NEAR(1e-9, k["foot_radius_m"].num, g.foot_r);
}

// Every <limit lower=.. upper=..> of legN_{coxa,femur,tibia} in crab.urdf equals Geometry lo/hi.
static void test_limits_match_urdf(void) {
  std::string path = repo::find("robots/crab/urdf/crab.urdf"), text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "crab.urdf");
  const char* names[3] = {"coxa", "femur", "tibia"};
  int checked = 0;
  for (int leg = 0; leg < LEGS; ++leg) {
    for (int j = 0; j < 3; ++j) {
      char key[64];
      snprintf(key, sizeof key, "<joint name=\"leg%d_%s\" type=\"revolute\">", leg, names[j]);
      size_t at = text.find(key);
      TEST_ASSERT_TRUE_MESSAGE(at != std::string::npos, key);
      size_t lim = text.find("<limit", at);
      size_t lo = text.find("lower=\"", lim), hi = text.find("upper=\"", lim);
      TEST_ASSERT_TRUE(lim != std::string::npos && lo != std::string::npos && hi != std::string::npos);
      EXPECT_NEAR(1e-9, atof(text.c_str() + lo + 7), K.geometry().lo[j]);
      EXPECT_NEAR(1e-9, atof(text.c_str() + hi + 7), K.geometry().hi[j]);
      ++checked;
    }
  }
  TEST_ASSERT_EQUAL_INT(18, checked);
}

// Grid over the joint space (knee-down branch, tibia > 0): FK -> IK -> FK within 0.5 mm, and IK
// recovers the joint angles.
static void test_roundtrip_joint_grid(void) {
  const Geometry& g = K.geometry();
  double worst = 0, worst_q = 0;
  int n = 0, skipped = 0;
  for (int leg = 0; leg < LEGS; ++leg)
    for (int a = 0; a <= 8; ++a)
      for (int b = 0; b <= 12; ++b)
        for (int c = 0; c <= 12; ++c) {
          double q[3] = {g.lo[0] + (g.hi[0] - g.lo[0]) * a / 8.0, g.lo[1] + (g.hi[1] - g.lo[1]) * b / 12.0,
                         0.02 + (g.hi[2] - 0.02) * c / 12.0};
          // IK branch: foot in front of the coxa axis (r > 0), knee down (tibia > 0).
          const double r = g.coxa_len + g.femur_len * cos(q[1]) + g.tibia_len * cos(q[1] - q[2]);
          if (r <= 0.0) { ++skipped; continue; }
          Vec3 p = K.fk(leg, q);
          double qi[3];
          TEST_ASSERT_TRUE(K.ik(leg, p, qi));
          double e = dist(K.fk(leg, qi), p);
          if (e > worst) worst = e;
          for (int j = 0; j < 3; ++j) if (fabs(qi[j] - q[j]) > worst_q) worst_q = fabs(qi[j] - q[j]);
          ++n;
        }
  printf("  joint grid: %d poses (%d behind the coxa axis skipped), max |FK(IK(p)) - p| = %.3g mm, max |dq| = %.3g rad\n", n, skipped, worst * 1e3, worst_q);
  TEST_ASSERT_TRUE(worst < 0.5e-3);
  TEST_ASSERT_TRUE(worst_q < 1e-6);
}

// Cartesian workspace box around the standing foot circle: every reachable target round-trips.
static void test_roundtrip_cartesian_workspace(void) {
  double worst = 0;
  int reach = 0, total = 0;
  for (int leg = 0; leg < LEGS; ++leg) {
    const double c = K.leg_cos(leg), s = K.leg_sin(leg);
    for (double r = 0.13; r <= 0.30 + 1e-9; r += 0.01)
      for (double t = -0.08; t <= 0.08 + 1e-9; t += 0.02)
        for (double z = -0.16; z <= 0.0 + 1e-9; z += 0.01) {
          Vec3 p = {r * c - t * s, r * s + t * c, z};
          double q[3];
          ++total;
          if (!K.ik(leg, p, q)) continue;
          ++reach;
          double e = dist(K.fk(leg, q), p);
          if (e > worst) worst = e;
        }
  }
  printf("  cartesian: %d/%d targets reachable, max error %.3g mm\n", reach, total, worst * 1e3);
  TEST_ASSERT_TRUE(reach > total / 2);
  TEST_ASSERT_TRUE(worst < 0.5e-3);
}

static void test_neutral_stance_in_limits(void) {
  for (double H = 0.062; H <= 0.160 + 1e-9; H += 0.002) {
    Vec3 f[LEGS];
    double q[JOINTS];
    K.neutral(0.22, H, f);
    TEST_ASSERT_TRUE(K.ik_all(f, q));
    for (int i = 0; i < LEGS; ++i) TEST_ASSERT_TRUE(K.within_limits(&q[3 * i]));
    for (int i = 0; i < LEGS; ++i) EXPECT_NEAR(1e-12, 0.0, q[3 * i]);  // coxa radial
  }
}

static void test_unreachable_flag_and_clamp(void) {
  double q[3];
  Vec3 far = {0.6 * K.leg_cos(0), 0.6 * K.leg_sin(0), -0.05};
  TEST_ASSERT_FALSE(K.ik(0, far, q));
  EXPECT_NEAR(1e-12, 0.0, q[2]);  // fully stretched (cos clamped to 1)
  double all[JOINTS];
  for (int k = 0; k < JOINTS; ++k) all[k] = 5.0;
  K.clamp_to_limits(all);
  EXPECT_NEAR(1e-12, 0.8, all[0]);
  EXPECT_NEAR(1e-12, 1.75, all[1]);
  EXPECT_NEAR(1e-12, 2.4, all[2]);
}

// The sim's CrabKinematics.fk / ik on 200 random poses (test/data/gait_reference.json "ik").
static void test_parity_with_sim(void) {
  std::string path = repo::find("robots/crab/firmware/test/data/gait_reference.json"), text;
  TEST_ASSERT_TRUE_MESSAGE(!path.empty() && mj::read_file(path.c_str(), text), "gait_reference.json (run test/gen_gait_reference.py)");
  mj::Value root;
  mj::Parser p(text);
  TEST_ASSERT_TRUE(p.parse(root));
  double ep = 0, eq = 0;
  for (const mj::Value& s : root["ik"].arr) {
    const int leg = (int)s["leg"].num;
    double q[3] = {s["q"].arr[0].num, s["q"].arr[1].num, s["q"].arr[2].num};
    Vec3 pref = {s["p"].arr[0].num, s["p"].arr[1].num, s["p"].arr[2].num};
    Vec3 pf = K.fk(leg, q);
    if (dist(pf, pref) > ep) ep = dist(pf, pref);
    double qi[3];
    bool ok = K.ik(leg, pref, qi);
    TEST_ASSERT_TRUE(ok == s["ok"].b);
    for (int j = 0; j < 3; ++j) if (fabs(qi[j] - s["q_ik"].arr[j].num) > eq) eq = fabs(qi[j] - s["q_ik"].arr[j].num);
  }
  printf("  sim parity (%zu samples): fk max %.3g mm, ik max %.3g rad\n", root["ik"].arr.size(), ep * 1e3, eq);
  TEST_ASSERT_TRUE(ep < 1e-6);
  TEST_ASSERT_TRUE(eq < 1e-8);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_geometry_matches_mass_properties);
  RUN_TEST(test_limits_match_urdf);
  RUN_TEST(test_roundtrip_joint_grid);
  RUN_TEST(test_roundtrip_cartesian_workspace);
  RUN_TEST(test_neutral_stance_in_limits);
  RUN_TEST(test_unreachable_flag_and_clamp);
  RUN_TEST(test_parity_with_sim);
  return UNITY_END();
}
