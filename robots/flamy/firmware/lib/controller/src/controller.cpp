#include "controller.h"

#include <math.h>

namespace control {

void BalanceController::reset() { reset(0.0f); }

void BalanceController::reset(float v_wheel_mm_s) {
  v_wheel_ = v_wheel_mm_s;
  speed_i_ = 0;
  pitch_i_ = 0;
  target_pitch_ = 0;
  speed_dt_acc_ = 0;
  yaw_i_ = 0;
  tick_ = 0;  // first step() runs the speed loop immediately
  duty_lp_ = 0;
  rate_lp_ = 0;
  cmd_prev_ = 0;
  cmd_acc_lp_ = 0;
}

// Direct law: PID on the tilt -> motor duty (controller.h). pitch_i_ is ∫e dt [deg·s], v_wheel_ = duty * v_full.
// A geared DC motor is a speed source (duty sets wheel speed), and only wheel ACCELERATION rights the body, so
// the integral is the term that balances: l·θ'' = g·θ - v' with v = Kp·θ + Ki·∫θ + Kd·θ' is stable only for
// Ki > g (as wheel speed per rad·s). Without it the robot leans, drives at a matching speed and tips over.
Output BalanceController::step_direct(const Gains& g, const Input& in, float dt) {
  Output o;
  const float v_full = g.v_full_mm_s > 1.0f ? g.v_full_mm_s : 1.0f;
  // Speed regulation (PI on the speed error -> target lean): the one path from the drive command to the wheels.
  // There are no encoders, so the speed is estimated from the duty. Standing, it is what stops the robot (the
  // stored upright point is never exactly where it balances, and the tilt integral turns that fraction of a
  // degree into full throttle); its integral trims the upright point by itself. Driving, the command is the
  // speed it regulates to: under speed it leans the body into the travel, over speed (the stick let go, or a
  // reversal) it leans it back, at once. This is the hoverboard order: the lean comes first and the wheels follow
  // it, because a balancing body only gains speed while it leans (speed gained = lean authority x lean x time).
  //
  // What was here until 0.9.3 and why it went (pendulum models, test_controller.cpp):
  //   - a lean proportional to the command and a wheel feedforward on top. The tilt integral cancels a
  //     feedforward (recording 20261204-173447: 700 mm/s asked, mean duty +0.19 forward and -0.08 back), and the
  //     extra lean kept accelerating the robot past the commanded speed;
  //   - "never lean back against the travel while a command is held". With the stick let go the command ramps
  //     down for a second or two, the robot kept its speed, the speed integral wound up, and the stop came as
  //     one lurch that reversed the robot (it fell on a forward, stop, back, stop run even with ideal motors).
  const float v_err = duty_lp_ * v_full - in.cmd_v_mm_s;
  if (g.ki_speed > 0.0f) {
    // anti-windup: the integral holds while the regulation is at its limit in that direction
    const float raw = g.kp_speed * v_err + g.ki_speed * speed_i_;
    if (!((raw >= DIRECT_MAX_LEAN_DEG && v_err > 0.0f) || (raw <= -DIRECT_MAX_LEAN_DEG && v_err < 0.0f)))
      speed_i_ += v_err * dt;
    const float i_lim = DIRECT_MAX_LEAN_DEG / g.ki_speed;
    speed_i_ = clampf(speed_i_, -i_lim, i_lim);
  } else {
    speed_i_ = 0;
  }
  // Take-off and stop (0.9.6): a balancing body gains speed only while it leans, lean = acceleration / lean
  // authority. The speed loop alone finds that lean late: it waits for the speed error, and on the shell (weight at
  // the axle, authority about 1.6 m/s2 per rad) the recordings of 2026-12-05 show the wheels driving 1.8 s (forward)
  // and 2.2 s (back) after the stick, and the robot coasting on after the stick is let go. So the lean the commanded
  // acceleration needs is put on the target at once, k_accel_lean deg per mm/s2 (about 57.3 / authority / 1000),
  // forward while the command rises and back while it falls. It acts on the target, not on the duty, so the tilt
  // integral tracks it instead of cancelling it, and it is zero at a steady command: the speed loop still sets the
  // speed (the pre-0.9.4 command lean was proportional to the command itself and ran the robot past it).
  float acc_lean = 0.0f;
  if (g.k_accel_lean > 0.0f && dt > 0.0f) {
    cmd_acc_lp_ += ((in.cmd_v_mm_s - cmd_prev_) / dt - cmd_acc_lp_) * clampf(dt / DIRECT_CMD_ACC_TAU_S, 0.0f, 1.0f);
    acc_lean = g.k_accel_lean * cmd_acc_lp_;
  } else {
    cmd_acc_lp_ = 0;
  }
  cmd_prev_ = in.cmd_v_mm_s;
  const float reg = clampf(g.kp_speed * v_err + g.ki_speed * speed_i_ - acc_lean, -DIRECT_MAX_LEAN_DEG, DIRECT_MAX_LEAN_DEG);
  target_pitch_ = g.pitch_trim_deg - reg;
  o.target_pitch_deg = target_pitch_;

  const float e = in.pitch_deg - target_pitch_;
  // Damping on a low-passed gyro rate: the raw rate carries the gearbox backlash rattle (about 10 Hz), and the
  // D term fed it straight back to the motors (recording 20261115-043744: 12 duty reversals a second).
  rate_lp_ += (in.pitch_rate_dps - rate_lp_) * clampf(dt / DIRECT_RATE_TAU_S, 0.0f, 1.0f);
  const float pd = g.bal_kp * e + g.bal_kd * rate_lp_;
  if (g.bal_ki > 0.0f) {
    // anti-windup: the integral may use the full duty range, and stops growing while the output is saturated
    const float raw = pd + g.bal_ki * pitch_i_;
    if (!((raw >= 1.0f && e > 0.0f) || (raw <= -1.0f && e < 0.0f))) pitch_i_ += e * dt;
    const float i_lim = 1.0f / g.bal_ki;
    pitch_i_ = clampf(pitch_i_, -i_lim, i_lim);
  } else {
    pitch_i_ = 0;
  }
  const float duty = clampf(pd + g.bal_ki * pitch_i_, -1.0f, 1.0f);
  duty_lp_ += (duty - duty_lp_) * clampf(dt / DIRECT_V_EST_TAU_S, 0.0f, 1.0f);
  v_wheel_ = duty * v_full;
  o.a_cmd = 0.0f;
  o.v_wheel_mm_s = v_wheel_;

  // yaw split, as in the acceleration law, with the room the balance duty leaves
  const float yaw_err = in.cmd_w_mrad_s * 0.001f - in.yaw_rate_dps * DEG2RAD;
  float yaw_i = 0;
  if (g.kp_yaw > 0.0f) {
    const float i_lim = YAW_I_MAX_RAD_S * YAW_TI_S / g.kp_yaw;
    yaw_i = clampf(yaw_i_ + yaw_err * dt, -i_lim, i_lim);
  }
  // With no turn command the integral drains (about 1 s): a wheel held by friction or a weak motor left it wound,
  // and the two wheels then pushed against each other for the rest of the run (recording 20261116-135015: a
  // 430 mm/s differential for 16 s with no turn asked and none happening).
  if (in.cmd_w_mrad_s == 0.0f) yaw_i *= 1.0f - clampf(dt / DIRECT_YAW_I_LEAK_S, 0.0f, 1.0f);
  o.dv_mm_s = yaw_differential(g, in.cmd_w_mrad_s, in.yaw_rate_dps, yaw_i);
  const float room = v_full > fabsf(v_wheel_) ? v_full - fabsf(v_wheel_) : 0.0f;
  if (fabsf(o.dv_mm_s) > room) {
    o.dv_mm_s = clampf(o.dv_mm_s, -room, room);
    if (yaw_i * yaw_err < 0.0f || fabsf(yaw_i) < fabsf(yaw_i_)) yaw_i_ = yaw_i;
  } else {
    yaw_i_ = yaw_i;
  }
  o.v_left_mm_s = clampf(v_wheel_ - o.dv_mm_s, -v_full, v_full);
  o.v_right_mm_s = clampf(v_wheel_ + o.dv_mm_s, -v_full, v_full);
  return o;
}

float yaw_differential(const Gains& g, float cmd_w_mrad_s, float yaw_rate_dps, float yaw_i_rad) {
  const float w_cmd = cmd_w_mrad_s * 0.001f;     // rad/s
  const float w_meas = yaw_rate_dps * DEG2RAD;  // rad/s
  const float w = g.k_yaw * w_cmd + g.kp_yaw * ((w_cmd - w_meas) + yaw_i_rad / YAW_TI_S);
  return w * g.track_mm * 0.5f;  // mm/s
}

// Move up to max_deg of what the speed integral has learned into the upright point (the caller adds the returned
// angle to pitch_trim_deg). The target does not change; the integral gets its range back.
float BalanceController::take_speed_trim(const Gains& g, float max_deg) {
  if (!(g.ki_speed > 0.0f)) return 0.0f;
  const float c = clampf(-g.ki_speed * speed_i_, -max_deg, max_deg);
  speed_i_ += c / g.ki_speed;
  return c;
}

Output BalanceController::step(const Gains& g, const Input& in, float dt) {
  Output o;
  if (!(dt > 0.0f)) dt = 0.005f;
  if (g.direct) return step_direct(g, in, dt);
  const float max_tilt = fabsf(g.max_tilt_deg);
  const float vmax = fabsf(g.max_speed_mm_s);

  // 2. Speed loop (PI) at 50 Hz.
  speed_dt_acc_ += dt;
  if (tick_ == 0) {
    const float sdt = speed_dt_acc_;
    speed_dt_acc_ = 0;
    const float err = in.cmd_v_mm_s - in.v_meas_mm_s;
    speed_i_ += err * sdt;
    // Anti-windup: the integral term alone may not exceed the tilt clamp.
    if (g.ki_speed > 0.0f) {
      const float i_lim = max_tilt / g.ki_speed;
      speed_i_ = clampf(speed_i_, -i_lim, i_lim);
    } else {
      speed_i_ = 0;
    }
    const float tp = g.kp_speed * err + g.ki_speed * speed_i_;
    target_pitch_ = clampf(tp, -max_tilt, max_tilt) + g.pitch_trim_deg;
  }
  tick_ = (tick_ + 1) % SPEED_LOOP_DECIMATION;
  o.target_pitch_deg = target_pitch_;

  // 3. Pitch loop.
  const float e = in.pitch_deg - target_pitch_;
  if (g.ki_pitch > 0.0f) {
    pitch_i_ += e * dt;
    const float i_lim = 10.0f / g.ki_pitch;  // integral term limited to 10 m/s²
    pitch_i_ = clampf(pitch_i_, -i_lim, i_lim);
  } else {
    pitch_i_ = 0;
  }
  o.a_cmd = g.kp_pitch * e + g.ki_pitch * pitch_i_ + g.kd_pitch * in.pitch_rate_dps;

  // 4. Integrate into the common wheel speed (m/s² -> mm/s), 6. clamp.
  v_wheel_ += o.a_cmd * 1000.0f * dt;
  v_wheel_ = clampf(v_wheel_, -vmax, vmax);
  o.v_wheel_mm_s = v_wheel_;

  // 5. Yaw split: feedforward + PI on the gyro turn rate.
  const float yaw_err = in.cmd_w_mrad_s * 0.001f - in.yaw_rate_dps * DEG2RAD;
  float yaw_i = 0;
  if (g.kp_yaw > 0.0f) {
    const float i_lim = YAW_I_MAX_RAD_S * YAW_TI_S / g.kp_yaw;
    yaw_i = clampf(yaw_i_ + yaw_err * dt, -i_lim, i_lim);
  }
  o.dv_mm_s = yaw_differential(g, in.cmd_w_mrad_s, in.yaw_rate_dps, yaw_i);
  // 6. Balance comes first: the differential only gets the wheel speed the common speed leaves free, so a fast
  //    drive with a fast turn never clips one wheel (that would change the mean speed under the pitch loop).
  //    While it is limited the integral may only unwind.
  const float room = vmax > fabsf(v_wheel_) ? vmax - fabsf(v_wheel_) : 0.0f;
  if (fabsf(o.dv_mm_s) > room) {
    o.dv_mm_s = clampf(o.dv_mm_s, -room, room);
    if (yaw_i * yaw_err < 0.0f || fabsf(yaw_i) < fabsf(yaw_i_)) yaw_i_ = yaw_i;
  } else {
    yaw_i_ = yaw_i;
  }
  o.v_left_mm_s = clampf(v_wheel_ - o.dv_mm_s, -vmax, vmax);
  o.v_right_mm_s = clampf(v_wheel_ + o.dv_mm_s, -vmax, vmax);
  return o;
}

}  // namespace control
