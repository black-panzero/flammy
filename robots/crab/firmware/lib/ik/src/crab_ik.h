// Crab leg geometry + analytic 3-DOF IK / FK (coxa yaw, femur pitch, tibia pitch).
//
// 1:1 port of CrabKinematics in robots/crab/sim/crab_sim.py (the "virtual firmware").
// Geometry constants come from robots/crab/cad/mass_properties.json `kinematics` and the
// joint limits from robots/crab/urdf/crab.urdf; test/test_ik checks both files still agree.
//
// Frames: base_link at the body centre, x forward, y left, z up (metres, radians).
// Leg i sits at LEG_ANGLES_DEG[i]; joint zero = leg straight and flat; femur + lifts,
// tibia + folds the shank down, coxa + is CCW seen from above.
//
// Pure C++11, no Arduino, no heap. double precision on purpose: the ESP32-S3 does
// doubles in software, but 6 legs x a few trig calls at 100 Hz is well under 1 ms, and
// it keeps the port bit-comparable with the Python sim.
#pragma once

#include <math.h>
#include <stdint.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace crab {

constexpr int LEGS = 6;
constexpr int JOINTS_PER_LEG = 3;
constexpr int JOINTS = LEGS * JOINTS_PER_LEG;  // 18, manifest order leg0 coxa/femur/tibia, leg1 ...

struct Vec3 {
  double x, y, z;
};

struct Geometry {
  double leg_angles_deg[LEGS];
  double coxa_r;     // coxa axis distance from the body centre (coxa_joint_xyz_m[0])
  double coxa_z;     // coxa joint height (coxa_joint_xyz_m[2])
  double coxa_len;   // coxa axis -> femur axis, horizontal (femur_joint_xyz_m[0])
  double femur_dz;   // femur axis below the coxa joint (femur_joint_xyz_m[2])
  double femur_len;  // femur axis -> knee (tibia_joint_xyz_m[0])
  double tibia_len;  // knee -> foot-cap centre (foot_xyz_m[0])
  double foot_r;     // foot sphere radius
  // Joint limits (URDF), rad: coxa, femur, tibia
  double lo[JOINTS_PER_LEG];
  double hi[JOINTS_PER_LEG];

  static Geometry defaults();  // values from mass_properties.json / crab.urdf
};

class Kinematics {
 public:
  explicit Kinematics(const Geometry& g = Geometry::defaults());

  const Geometry& geometry() const { return g_; }
  double leg_cos(int i) const { return cos_[i]; }
  double leg_sin(int i) const { return sin_[i]; }

  // Foot-cap centre p (base frame, m) -> q[3] = (coxa, femur, tibia) rad.
  // Returns the reachable flag (law-of-cosines argument within [-1, 1]); q is always
  // written (the cosine is clamped), exactly like the sim.
  bool ik(int leg, const Vec3& p, double q[3]) const;
  Vec3 fk(int leg, const double q[3]) const;

  // Foot-cap centres on a circle of radius_m, body centre height_m above flat ground.
  void neutral(double radius_m, double height_m, Vec3 feet[LEGS]) const;

  // All six legs; q[18] in manifest order. Returns true only if every leg is reachable.
  bool ik_all(const Vec3 feet[LEGS], double q[JOINTS]) const;

  // Clamp a full joint vector to the URDF limits (in place).
  void clamp_to_limits(double q[JOINTS]) const;
  bool within_limits(const double q[JOINTS_PER_LEG]) const;

 private:
  Geometry g_;
  double cos_[LEGS], sin_[LEGS];
  double coxa_x_[LEGS], coxa_y_[LEGS];
};

// Small helpers shared with the gait / state code (same semantics as crab_sim.py).
inline double clampd(double x, double lo, double hi) { return x < lo ? lo : (x > hi ? hi : x); }
inline double approach(double x, double target, double step) {
  return x < target ? (x + step < target ? x + step : target) : (x - step > target ? x - step : target);
}
inline double smoothstep(double s) {
  s = clampd(s, 0.0, 1.0);
  return s * s * (3.0 - 2.0 * s);
}

}  // namespace crab
