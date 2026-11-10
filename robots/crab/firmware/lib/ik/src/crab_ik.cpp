#include "crab_ik.h"

#include <math.h>

namespace crab {

Geometry Geometry::defaults() {
  Geometry g = {
      {30.0, 90.0, 150.0, 210.0, 270.0, 330.0},
      0.07,     // coxa_r
      -0.029,   // coxa_z
      0.045,    // coxa_len
      -0.0165,  // femur_dz
      0.08,     // femur_len
      0.112,    // tibia_len (knee -> foot-cap centre)
      0.008,    // foot_r
      {-0.8, -1.4, -0.6},
      {0.8, 1.75, 2.4},
  };
  return g;
}

Kinematics::Kinematics(const Geometry& g) : g_(g) {
  for (int i = 0; i < LEGS; ++i) {
    const double a = g_.leg_angles_deg[i] * M_PI / 180.0;
    cos_[i] = cos(a);
    sin_[i] = sin(a);
    coxa_x_[i] = g_.coxa_r * cos_[i];
    coxa_y_[i] = g_.coxa_r * sin_[i];
  }
}

bool Kinematics::ik(int i, const Vec3& p, double q[3]) const {
  const double dx = p.x - coxa_x_[i], dy = p.y - coxa_y_[i];
  const double c = cos_[i], s = sin_[i];
  const double lx = c * dx + s * dy, ly = -s * dx + c * dy;
  const double q1 = atan2(ly, lx);
  const double h = hypot(lx, ly) - g_.coxa_len;
  const double v = p.z - g_.coxa_z - g_.femur_dz;
  const double fl = g_.femur_len, tl = g_.tibia_len;
  const double D2 = h * h + v * v;
  const double cb = (D2 - fl * fl - tl * tl) / (2 * fl * tl);
  const bool ok = cb >= -1.0 && cb <= 1.0;
  const double b = acos(clampd(cb, -1.0, 1.0));
  const double a = atan2(v, h) + atan2(tl * sin(b), fl + tl * cos(b));
  q[0] = q1;
  q[1] = a;
  q[2] = b;
  return ok;
}

Vec3 Kinematics::fk(int i, const double q[3]) const {
  const double q1 = q[0], a = q[1], b = q[2];
  const double r = g_.coxa_len + g_.femur_len * cos(a) + g_.tibia_len * cos(a - b);
  const double z = g_.coxa_z + g_.femur_dz + g_.femur_len * sin(a) + g_.tibia_len * sin(a - b);
  const double th = g_.leg_angles_deg[i] * M_PI / 180.0 + q1;
  Vec3 out = {coxa_x_[i] + r * cos(th), coxa_y_[i] + r * sin(th), z};
  return out;
}

void Kinematics::neutral(double radius_m, double height_m, Vec3 feet[LEGS]) const {
  const double z = -(height_m - g_.foot_r);
  for (int i = 0; i < LEGS; ++i) feet[i] = Vec3{radius_m * cos_[i], radius_m * sin_[i], z};
}

bool Kinematics::ik_all(const Vec3 feet[LEGS], double q[JOINTS]) const {
  bool ok = true;
  for (int i = 0; i < LEGS; ++i) ok &= ik(i, feet[i], &q[3 * i]);
  return ok;
}

void Kinematics::clamp_to_limits(double q[JOINTS]) const {
  for (int k = 0; k < JOINTS; ++k) q[k] = clampd(q[k], g_.lo[k % 3], g_.hi[k % 3]);
}

bool Kinematics::within_limits(const double q[JOINTS_PER_LEG]) const {
  for (int j = 0; j < JOINTS_PER_LEG; ++j)
    if (q[j] < g_.lo[j] || q[j] > g_.hi[j]) return false;
  return true;
}

}  // namespace crab
