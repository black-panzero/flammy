#include "crab_gait.h"

#include <math.h>

namespace crab {

// duty factor, phase offset per leg (leg order = manifest), exactly crab_sim.GAITS
const GaitDef GAITS[3] = {
    // tripod: legs 0,2,4 (30/150/270 deg) and 1,3,5 alternate
    {"tripod", 0.5, {0.0, 0.5, 0.0, 0.5, 0.0, 0.5}},
    // ripple: two legs in the air, never neighbours (slots 0,2,5,3,1,4 sixths around the body)
    {"ripple", 2.0 / 3.0, {0 / 6.0, 2 / 6.0, 5 / 6.0, 3 / 6.0, 1 / 6.0, 4 / 6.0}},
    // wave: one leg at a time, same non-neighbour order
    {"wave", 5.0 / 6.0, {0 / 6.0, 2 / 6.0, 5 / 6.0, 3 / 6.0, 1 / 6.0, 4 / 6.0}},
};

namespace {
// Python's x % 1.0 for any finite x (result in [0, 1)).
inline double mod1(double x) {
  double r = fmod(x, 1.0);
  if (r < 0) r += 1.0;
  return r;
}
// Python round() (half to even) for the gait index.
inline int py_round(double x) {
  double r = nearbyint(x);  // default FE_TONEAREST = banker's rounding
  return (int)r;
}
}  // namespace

GaitEngine::GaitEngine(const Kinematics& kin, double foot_radius_m) : kin_(kin), R_(foot_radius_m) {
  reset(0.11);
}

void GaitEngine::reset(double height_m, const Vec3* feet) {
  height_ = height_m;
  kin_.neutral(R_, height_m, p0_);
  for (int i = 0; i < LEGS; ++i) {
    feet_[i] = feet ? feet[i] : p0_[i];
    lift_off_[i] = feet_[i];
    swing_[i] = false;
  }
  phase_ = 0.0;
  lift_scale_ = 0.0;
  frozen_ = true;
  level_[0] = level_[1] = 0.0;
  twist_[0] = twist_[1] = twist_[2] = 0.0;
  cycle_eff_ = 0.9;
}

void GaitEngine::set_gait(int g) {
  g = (int)clampd(py_round((double)g), 0, 2);
  if (g == gait_) {
    pending_ = -1;
  } else if (frozen_) {
    gait_ = g;
    pending_ = -1;
  } else {
    pending_ = g;
  }
}

void GaitEngine::force_gait(int g) { gait_ = (int)clampd(g, 0, 2); }

double GaitEngine::limit_twist(double& vx, double& vy, double& w, double stride_m, double cycle_s,
                               double duty) const {
  double vmax = 0.0;
  for (int i = 0; i < LEGS; ++i) {
    const double ux = vx - w * p0_[i].y, uy = vy + w * p0_[i].x;
    const double n = sqrt(ux * ux + uy * uy);
    if (n > vmax) vmax = n;
  }
  const double dmax = vmax * duty * cycle_s;
  double cyc = cycle_s;
  if (dmax > stride_m) {
    cyc = cycle_s * stride_m / dmax;
    if (cyc < MIN_CYCLE_S) cyc = MIN_CYCLE_S;
    const double dmax2 = dmax * cyc / cycle_s;
    if (dmax2 > stride_m) {
      const double k = stride_m / dmax2;
      vx *= k;
      vy *= k;
      w *= k;
    }
  }
  return cyc;
}

void GaitEngine::update(double dt, double vx, double vy, double w, const GaitConfig& cfg,
                        double pitch, double roll, double level_gain, Vec3 out[LEGS]) {
  const GaitDef* gd = &GAITS[gait_];
  double duty = gd->duty;
  // body height: slew to the parameter (40 mm/s)
  height_ = approach(height_, cfg.body_height_mm / 1000.0, 0.04 * dt);
  kin_.neutral(R_, height_, p0_);
  const double z_st = p0_[0].z;
  const double cyc = limit_twist(vx, vy, w, cfg.stride_mm / 1000.0, cfg.cycle_s, duty);
  cycle_eff_ = cyc;
  const bool cmd_zero = fabs(vx) < 1e-4 && fabs(vy) < 1e-4 && fabs(w) < 1e-3;
  double dev = 0.0;
  for (int i = 0; i < LEGS; ++i) {
    const double ex = feet_[i].x - p0_[i].x, ey = feet_[i].y - p0_[i].y;
    const double d = sqrt(ex * ex + ey * ey);
    if (d > dev) dev = d;
  }
  const bool settled = cmd_zero && dev < 0.004;
  if (settled) {
    lift_scale_ = lift_scale_ - dt / 0.25;
    if (lift_scale_ < 0.0) lift_scale_ = 0.0;
    if (lift_scale_ <= 0.0) frozen_ = true;
  } else {
    if (frozen_) frozen_ = false;
    lift_scale_ = lift_scale_ + dt / 0.12;
    if (lift_scale_ > 1.0) lift_scale_ = 1.0;
  }
  if (frozen_ && pending_ >= 0) {
    gait_ = pending_;
    pending_ = -1;
    gd = &GAITS[gait_];
    duty = gd->duty;
  }
  if (!frozen_) phase_ = mod1(phase_ + dt / cyc);
  const double h = cfg.step_height_mm / 1000.0 * lift_scale_;
  const double T_st = duty * cyc;
  for (int i = 0; i < LEGS; ++i) {
    const double ph = mod1(phase_ + gd->offset[i]);
    const bool sw = (ph >= duty) && !frozen_;
    const double x = feet_[i].x, y = feet_[i].y;
    if (!sw) {
      if (!frozen_) {  // stance: the foot stays on the ground while the body moves
        feet_[i].x = x - (vx - w * y) * dt;
        feet_[i].y = y - (vy + w * x) * dt;
      }
      feet_[i].z = z_st;
    } else {
      if (!swing_[i]) lift_off_[i] = feet_[i];
      const double s = (ph - duty) / (1.0 - duty);
      // touchdown target: half a stance stroke ahead of neutral
      const double tx = p0_[i].x + 0.5 * T_st * (vx - w * p0_[i].y);
      const double ty = p0_[i].y + 0.5 * T_st * (vy + w * p0_[i].x);
      const double sx = smoothstep((s - 0.08) / 0.84);
      feet_[i].x = lift_off_[i].x + (tx - lift_off_[i].x) * sx;
      feet_[i].y = lift_off_[i].y + (ty - lift_off_[i].y) * sx;
      feet_[i].z = z_st + h * sin(M_PI * s);
    }
    swing_[i] = sw;
  }
  if (frozen_) {
    twist_[0] = twist_[1] = twist_[2] = 0.0;
  } else {
    twist_[0] = vx;
    twist_[1] = vy;
    twist_[2] = w;
  }
  // attitude levelling (integral on the IMU pitch / roll), applied as per-leg height offsets
  if (level_gain > 0) {
    level_[0] = clampd(level_[0] + level_gain * pitch * dt, -LEVEL_LIMIT_RAD, LEVEL_LIMIT_RAD);
    level_[1] = clampd(level_[1] + level_gain * roll * dt, -LEVEL_LIMIT_RAD, LEVEL_LIMIT_RAD);
  } else {
    double k = 1.0 - 2.0 * dt;
    if (k < 0.0) k = 0.0;
    level_[0] *= k;
    level_[1] *= k;
  }
  const double sp = sin(level_[0]), sr = sin(level_[1]);
  for (int i = 0; i < LEGS; ++i) {
    out[i] = feet_[i];
    out[i].z += -out[i].x * sp + out[i].y * sr;
  }
}

}  // namespace crab
