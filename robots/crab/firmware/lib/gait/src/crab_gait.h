// Crab gait engine: tripod / ripple / wave body-frame foot trajectories for a body twist
// (vx, vy m/s, w rad/s), swing with step height, stride-limited cycle adaptation, smooth stop
// (feet settle on the neutral circle, then the gait freezes), attitude levelling from the IMU.
//
// 1:1 port of GaitEngine in robots/crab/sim/crab_sim.py. test/test_gait replays
// test/data/gait_reference.json (written by test/gen_gait_reference.py from the sim) and checks
// every foot position. Pure C++11, no Arduino, no heap.
#pragma once

#include "crab_ik.h"

namespace crab {

constexpr double STAND_FOOT_RADIUS_M = 0.220;  // nominal foot circle from the body centre
constexpr double MIN_CYCLE_S = 0.4;            // stride limiting never shortens the cycle below this
constexpr double LEVEL_LIMIT_RAD = 12.0 * M_PI / 180.0;

enum GaitId : uint8_t { GAIT_TRIPOD = 0, GAIT_RIPPLE = 1, GAIT_WAVE = 2 };

struct GaitDef {
  const char* name;
  double duty;          // stance fraction of the cycle
  double offset[LEGS];  // phase offset per leg (manifest leg order)
};
extern const GaitDef GAITS[3];

// Parameters 33..36 in their manifest units.
struct GaitConfig {
  double step_height_mm = 35;
  double stride_mm = 60;
  double body_height_mm = 110;
  double cycle_s = 0.9;
};

class GaitEngine {
 public:
  explicit GaitEngine(const Kinematics& kin, double foot_radius_m = STAND_FOOT_RADIUS_M);

  // Restart at body height height_m with the feet on the neutral circle (or at `feet`).
  void reset(double height_m, const Vec3* feet = nullptr);

  // Request gait g (0..2). Applied at once while frozen, else at the next stop.
  void set_gait(int g);
  // Direct assignment (the sim's `gait.gait = x`, used at stand-up).
  void force_gait(int g);
  int gait() const { return gait_; }
  int pending_gait() const { return pending_; }  // -1 none
  const char* name() const { return GAITS[gait_].name; }

  // Scale the cycle (down to MIN_CYCLE_S) and then the twist so that no foot travels more than
  // stride_m during stance. In/out: vx, vy, w; returns the cycle to use.
  double limit_twist(double& vx, double& vy, double& w, double stride_m, double cycle_s,
                     double duty) const;

  // Advance by dt. attitude = measured (pitch, roll) rad for levelling. Writes the six foot
  // targets (base frame, m) with the levelling offsets applied.
  void update(double dt, double vx, double vy, double w, const GaitConfig& cfg, double pitch,
              double roll, double level_gain, Vec3 out[LEGS]);

  double height() const { return height_; }
  double phase() const { return phase_; }
  bool frozen() const { return frozen_; }
  bool in_swing(int leg) const { return swing_[leg]; }
  double lift_scale() const { return lift_scale_; }
  double cycle_eff() const { return cycle_eff_; }
  const double* twist() const { return twist_; }  // realised (vx, vy, w)
  const Vec3* feet() const { return feet_; }      // un-levelled foot state
  const Vec3* neutral() const { return p0_; }
  double foot_radius() const { return R_; }
  double level_pitch() const { return level_[0]; }
  double level_roll() const { return level_[1]; }

 private:
  const Kinematics& kin_;
  double R_;
  int gait_ = 0;
  int pending_ = -1;
  double height_ = 0.11;
  Vec3 p0_[LEGS];
  Vec3 feet_[LEGS];
  Vec3 lift_off_[LEGS];
  bool swing_[LEGS];
  double phase_ = 0;
  double lift_scale_ = 0;
  bool frozen_ = true;
  double level_[2] = {0, 0};
  double twist_[3] = {0, 0, 0};
  double cycle_eff_ = 0.9;
};

}  // namespace crab
