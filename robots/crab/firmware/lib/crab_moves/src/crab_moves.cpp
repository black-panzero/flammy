// Port of robots/crab/sim/crab_moves.py; keep the two in step (test/test_moves checks it).
#include "crab_moves.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace crab {
namespace moves {

namespace {

constexpr double TAU = 2.0 * M_PI;
constexpr int FL = 0, FR = 5;  // front-left (30 deg), front-right (330 deg)
constexpr double LEG_ANGLES_DEG[LEGS] = {30.0, 90.0, 150.0, 210.0, 270.0, 330.0};
constexpr double DEG = M_PI / 180.0;

const MoveDef TABLE[] = {
    {32, "hello", POSE, 3.6},       {33, "nod_yes", POSE, 2.4}, {34, "shake_no", POSE, 2.4},
    {35, "bow", POSE, 3.2},         {36, "sway", POSE, 4.0},    {37, "bounce", POSE, 3.0},
    {38, "hula", POSE, 4.0},        {39, "shimmy", POSE, 2.5},  {40, "scared", POSE, 3.0},
    {41, "stretch", POSE, 3.6},     {42, "look_around", POSE, 4.4}, {43, "tap", POSE, 3.2},
    {44, "clap", POSE, 3.6},        {45, "victory", POSE, 3.0}, {46, "spin", GAIT, 9.0},
    {47, "shuffle", GAIT, 5.4},     {48, "sleepy", POSE, 5.5},  {49, "shiver", POSE, 2.6},
    {50, "leg_wave", POSE, 4.2},    {51, "stomp", POSE, 3.2},
};
constexpr int N_MOVES = sizeof(TABLE) / sizeof(TABLE[0]);

struct Seg {
  double v, d;
};
const Seg SHUFFLE_SEGS[] = {{SHUFFLE_V, 1.2}, {-SHUFFLE_V, 2.4}, {SHUFFLE_V, 1.2}, {0.0, 0.6}};
constexpr int N_SHUFFLE = sizeof(SHUFFLE_SEGS) / sizeof(SHUFFLE_SEGS[0]);

double bump(double t, double t0, double t1, double rin, double rout) {
  return smoothstep((t - t0) / rin) * smoothstep((t1 - t) / rout);
}
double bump(double t, double t0, double t1, double r) { return bump(t, t0, t1, r, r); }
double pulse(double t, double tc, double up, double down) {
  if (t <= tc) return smoothstep((t - (tc - up)) / up);
  return 1.0 - smoothstep((t - tc) / down);
}
double osc(double t, double f, double ph = 0.0) { return sin(TAU * f * t + ph); }
double hump(double t, double f) { return 0.5 - 0.5 * cos(TAU * f * t); }
void radial(double L[LEGS][3], int i, double out_mm, double up_mm) {
  const double a = LEG_ANGLES_DEG[i] * DEG;
  L[i][0] += out_mm * cos(a);
  L[i][1] += out_mm * sin(a);
  L[i][2] += up_mm;
}
bool is(const char* a, const char* b) { return strcmp(a, b) == 0; }

}  // namespace

const MoveDef* find(uint8_t id) {
  for (int k = 0; k < N_MOVES; ++k)
    if (TABLE[k].id == id) return &TABLE[k];
  return nullptr;
}

void pose(uint8_t id, double t, double b[6], double L[LEGS][3]) {
  for (int k = 0; k < 6; ++k) b[k] = 0.0;
  for (int i = 0; i < LEGS; ++i) L[i][0] = L[i][1] = L[i][2] = 0.0;
  const MoveDef* m = find(id);
  if (!m || m->kind != POSE) return;
  const double T = m->duration_s;
  if (t <= 0.0 || t >= T) return;
  const double e = bump(t, 0.0, T, 0.4);
  const char* n = m->name;
  if (is(n, "hello")) {
    const double lean = bump(t, 0.0, T, 0.5);
    b[0] = -18.0 * lean; b[1] = -10.0 * lean; b[2] = 4.0 * lean;
    const double lf = bump(t, 0.5, T - 0.3, 0.45);
    radial(L, FL, 25.0 * lf, 95.0 * lf);
    L[FL][1] += 35.0 * lf * osc(t - 0.5, 1.6);
    b[5] = 6.0 * lean;
  } else if (is(n, "nod_yes")) {
    b[4] = 9.0 * e * hump(t - 0.2, 1.4);
    b[2] = -4.0 * e * hump(t - 0.2, 1.4);
  } else if (is(n, "shake_no")) {
    b[5] = 13.0 * e * osc(t - 0.2, 1.5);
    b[1] = 4.0 * e * osc(t - 0.2, 1.5);
  } else if (is(n, "bow")) {
    const double k = bump(t, 0.2, T - 0.2, 0.8, 0.9);
    b[0] = 12.0 * k; b[2] = -18.0 * k; b[4] = 15.0 * k;
  } else if (is(n, "sway")) {
    const double s = osc(t, 1.0);
    b[3] = 8.0 * e * s; b[1] = -18.0 * e * s;
    b[2] = -6.0 * e * hump(t, 2.0);
    b[5] = 4.0 * e * osc(t, 0.5);
  } else if (is(n, "bounce")) {
    b[2] = 15.0 * e * osc(t, 2.2);
    b[4] = -2.0 * e * osc(t, 2.2);
  } else if (is(n, "hula")) {
    const double c = cos(TAU * 0.9 * t), s = sin(TAU * 0.9 * t);
    b[0] = 22.0 * e * c; b[1] = 22.0 * e * s;
    b[4] = 4.0 * e * c; b[3] = -4.0 * e * s;
  } else if (is(n, "shimmy")) {
    b[1] = 10.0 * e * osc(t, 4.0);
    b[3] = 3.0 * e * osc(t, 4.0);
    b[5] = 4.0 * e * osc(t, 4.0, M_PI / 2.0);
  } else if (is(n, "scared")) {
    const double d = bump(t, 0.0, T, 0.35, 1.0);
    b[0] = -15.0 * d; b[2] = -40.0 * d;
    b[3] = 2.0 * d * osc(t, 7.0);
    b[5] = 1.5 * d * osc(t, 9.0);
    b[4] = -4.0 * d;
  } else if (is(n, "stretch")) {
    const double k = bump(t, 0.2, T - 0.3, 0.9, 0.8);
    b[2] = 38.0 * k; b[4] = -8.0 * k;
    b[0] = -6.0 * k;
  } else if (is(n, "look_around")) {
    b[5] = 18.0 * (bump(t, 0.2, 1.9, 0.4) - bump(t, 2.4, 4.1, 0.4));
    b[4] = -6.0 * bump(t, 0.2, 4.2, 0.4);
    b[2] = 6.0 * bump(t, 0.2, 4.2, 0.4);
  } else if (is(n, "tap")) {
    const double lf = bump(t, 0.3, T - 0.3, 0.3);
    b[0] = -8.0 * lf; b[1] = 8.0 * lf;
    radial(L, FR, 15.0 * lf, 0.0);
    L[FR][2] += 28.0 * lf * hump(t - 0.3, 2.5);
    b[3] = 1.5 * lf;
  } else if (is(n, "clap")) {
    const double lean = bump(t, 0.0, T, 0.5);
    b[0] = -40.0 * lean; b[4] = -6.0 * lean;
    const double lf = bump(t, 0.5, T - 0.4, 0.4);
    const double pinch = lf * (30.0 + 45.0 * hump(t - 0.5, 1.8));
    const int legs[2] = {FL, FR};
    const double sgn[2] = {-1.0, 1.0};
    for (int k = 0; k < 2; ++k) {
      L[legs[k]][0] += 25.0 * lf;
      L[legs[k]][1] += sgn[k] * pinch;
      L[legs[k]][2] += 70.0 * lf;
    }
  } else if (is(n, "victory")) {
    const double lean = bump(t, 0.0, T, 0.45);
    b[0] = -40.0 * lean; b[4] = -8.0 * lean; b[2] = 6.0 * lean;
    const double lf = bump(t, 0.4, T - 0.35, 0.35);
    const int legs[2] = {FL, FR};
    const double ph[2] = {0.0, M_PI};
    for (int k = 0; k < 2; ++k) {
      radial(L, legs[k], 20.0 * lf, 100.0 * lf);
      L[legs[k]][2] += 15.0 * lf * osc(t, 3.0, ph[k]);
    }
  } else if (is(n, "sleepy")) {
    const double d = bump(t, 0.2, T - 0.2, 1.5, 1.2);
    b[2] = -32.0 * d + 4.0 * d * osc(t, 0.4);
    b[4] = 5.0 * d;
    b[5] = 3.0 * d * osc(t, 0.25);
  } else if (is(n, "shiver")) {
    b[2] = -10.0 * e;
    b[3] = 2.0 * e * osc(t, 9.0);
    b[5] = 1.5 * e * osc(t, 11.0);
  } else if (is(n, "leg_wave")) {
    for (int i = 0; i < LEGS; ++i) {
      const double t0 = 0.3 + 0.6 * i;
      const double li = bump(t, t0, t0 + 0.55, 0.2);
      radial(L, i, 15.0 * li, 45.0 * li);
      const double a = LEG_ANGLES_DEG[i] * DEG;
      b[0] -= 15.0 * li * cos(a);
      b[1] -= 15.0 * li * sin(a);
    }
  } else if (is(n, "stomp")) {
    const double lean = bump(t, 0.0, T, 0.4);
    b[0] = -15.0 * lean;
    b[2] = -5.0 * lean;
    const double tl[3] = {0.75, 1.75, 2.75}, tr[2] = {1.25, 2.25};
    for (int side = 0; side < 2; ++side) {
      const int i = side == 0 ? FL : FR;
      const double* tcs = side == 0 ? tl : tr;
      const int nt = side == 0 ? 3 : 2;
      double p = 0.0;
      for (int k = 0; k < nt; ++k) {
        const double v = pulse(t, tcs[k], 0.3, 0.18);
        if (v > p) p = v;
      }
      L[i][2] += 45.0 * p * lean;
      b[4] += 2.5 * p * lean;
    }
  }
}

void compose(const Vec3 base[LEGS], const double b[6], const double L[LEGS][3], Vec3 out[LEGS]) {
  const double roll = b[3] * DEG, pitch = b[4] * DEG, yaw = b[5] * DEG;
  const double cr = cos(roll), sr = sin(roll), cp = cos(pitch), sp = sin(pitch), cy = cos(yaw), sy = sin(yaw);
  const double R[3][3] = {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                          {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                          {-sp, cp * sr, cp * cr}};
  const double tx = b[0] / 1000.0, ty = b[1] / 1000.0, tz = b[2] / 1000.0;
  for (int i = 0; i < LEGS; ++i) {
    const double px = base[i].x + L[i][0] / 1000.0 - tx;
    const double py = base[i].y + L[i][1] / 1000.0 - ty;
    const double pz = base[i].z + L[i][2] / 1000.0 - tz;
    out[i].x = R[0][0] * px + R[1][0] * py + R[2][0] * pz;
    out[i].y = R[0][1] * px + R[1][1] * py + R[2][1] * pz;
    out[i].z = R[0][2] * px + R[1][2] * py + R[2][2] * pz;
  }
}

// ------------------------------------------------------------------ runner
void MoveRunner::reset() {
  state_ = IDLE;
  mid_ = 0;
  arg_ = 0;
  t_ = 0;
  have_last_ = false;
  pending_ = false;
  twist_[0] = twist_[1] = twist_[2] = 0;
  turned_ = 0;
  ev_head_ = ev_n_ = 0;
}

const char* MoveRunner::name() const {
  const MoveDef* m = find(mid_);
  return m ? m->name : "";
}

void MoveRunner::event(const char* what, const char* why) {
  char* s = ev_[(ev_head_ + ev_n_) % EVENTS];
  if (why) snprintf(s, EVENT_LEN, "move %s %s: %s", name(), what, why);
  else snprintf(s, EVENT_LEN, "move %s %s", name(), what);
  if (ev_n_ < EVENTS) ++ev_n_;
  else ev_head_ = (ev_head_ + 1) % EVENTS;  // full: drop the oldest
}

bool MoveRunner::pop_event(char out[EVENT_LEN]) {
  if (ev_n_ == 0) return false;
  memcpy(out, ev_[ev_head_], EVENT_LEN);
  ev_head_ = (ev_head_ + 1) % EVENTS;
  --ev_n_;
  return true;
}

void MoveRunner::begin(uint8_t id, int16_t arg) {
  mid_ = id;
  arg_ = arg;
  state_ = SETTLE;
  t_ = 0;
  twist_[0] = twist_[1] = twist_[2] = 0;
  turned_ = 0;
  event("start");
}

void MoveRunner::finish_idle() {
  state_ = IDLE;
  if (pending_) {
    pending_ = false;
    begin(pend_id_, pend_arg_);
  }
}

void MoveRunner::start(uint8_t id, int16_t arg) {
  if (!known(id)) return;
  if (state_ == IDLE) {
    begin(id, arg);
    return;
  }
  pending_ = true;
  pend_id_ = id;
  pend_arg_ = arg;
  if (state_ != RETURN) stop("next move");
}

void MoveRunner::stop(const char* why) {
  const bool next = strcmp(why, "next move") == 0;
  if (state_ == IDLE) {
    pending_ = false;
    return;
  }
  if (state_ == RETURN) {
    if (!next) pending_ = false;
    return;
  }
  event("stopped", why);
  if (!next) pending_ = false;
  const MoveDef* m = find(mid_);
  if (state_ == RUN && m && m->kind == POSE && have_last_) {
    state_ = RETURN;
    t_ = 0;
    for (int i = 0; i < LEGS; ++i) from_[i] = last_[i];
  } else {
    finish_idle();
  }
}

void MoveRunner::abort() {
  if (state_ == SETTLE || state_ == RUN) event("stopped", "aborted");
  state_ = IDLE;
  pending_ = false;
}

bool MoveRunner::gait_twist(double dt, double max_turn_mrad_s) {
  const MoveDef* m = find(mid_);
  if (is(m->name, "spin")) {
    const double ang = (arg_ ? (double)arg_ : SPIN_DEFAULT_DEG) * DEG;
    const double wmax = max_turn_mrad_s / 1000.0;
    const double remaining = fabs(ang) - fabs(turned_);
    const double w = fabs(twist_[2]);
    const double wt = remaining > 0.5 * w * w / ANG_ACCEL + w * dt ? wmax : 0.0;
    twist_[2] = approach(twist_[2], copysign(wt, ang), ANG_ACCEL * dt);
    const double limit = 3.0 + 2.0 * fabs(ang) / (wmax > 0.1 ? wmax : 0.1);
    return remaining <= 0.0 || (wt == 0.0 && twist_[2] == 0.0) || t_ >= limit;
  }
  if (is(m->name, "shuffle")) {
    double acc = 0.0, target = 0.0, total = 0.0;
    for (int k = 0; k < N_SHUFFLE; ++k) total += SHUFFLE_SEGS[k].d;
    for (int k = 0; k < N_SHUFFLE; ++k) {
      if (t_ < acc + SHUFFLE_SEGS[k].d) {
        target = SHUFFLE_SEGS[k].v;
        break;
      }
      acc += SHUFFLE_SEGS[k].d;
    }
    twist_[1] = approach(twist_[1], target, LIN_ACCEL * dt);
    return t_ >= total;
  }
  return true;
}

bool MoveRunner::update(double dt, const GaitConfig& cfg, double max_turn_mrad_s, double pitch,
                        double roll, double level_gain, Vec3 out[LEGS]) {
  if (state_ == SETTLE) {
    gait_.update(dt, 0.0, 0.0, 0.0, cfg, pitch, roll, 0.0, out);
    t_ += dt;
    if (gait_.frozen() || t_ >= SETTLE_TIMEOUT_S) {
      state_ = RUN;
      t_ = 0;
      for (int i = 0; i < LEGS; ++i) base_[i] = out[i];
    }
    for (int i = 0; i < LEGS; ++i) last_[i] = out[i];
    have_last_ = true;
    return true;
  }
  if (state_ == RUN) {
    const MoveDef* m = find(mid_);
    t_ += dt;
    if (m->kind == POSE) {
      double b[6], L[LEGS][3];
      pose(mid_, t_, b, L);
      compose(base_, b, L, out);
      for (int i = 0; i < LEGS; ++i) last_[i] = out[i];
      if (t_ >= m->duration_s) {
        event("done");
        finish_idle();
      }
      return true;
    }
    const bool done = gait_twist(dt, max_turn_mrad_s);
    gait_.update(dt, twist_[0], twist_[1], twist_[2], cfg, pitch, roll, level_gain, out);
    turned_ += gait_.twist()[2] * dt;
    for (int i = 0; i < LEGS; ++i) last_[i] = out[i];
    if (done) {
      event("done");
      finish_idle();
    }
    return true;
  }
  if (state_ == RETURN) {
    t_ += dt;
    const double s = smoothstep(t_ / RETURN_S);
    for (int i = 0; i < LEGS; ++i) {
      out[i].x = from_[i].x + (base_[i].x - from_[i].x) * s;
      out[i].y = from_[i].y + (base_[i].y - from_[i].y) * s;
      out[i].z = from_[i].z + (base_[i].z - from_[i].z) * s;
      last_[i] = out[i];
    }
    if (t_ >= RETURN_S) finish_idle();
    return true;
  }
  return false;
}

}  // namespace moves
}  // namespace crab
