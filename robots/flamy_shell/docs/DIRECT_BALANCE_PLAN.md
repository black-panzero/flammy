# Direct balance law for the encoderless TT DC Flamys

Status: implemented 2026-11-15 (see [BRINGUP_LOG.md](BRINGUP_LOG.md)). Applies to Flamy 1 (`flamy_dc`) and Flamy 3
(`flamy_shell`, `flamy_shell_mag`): TT gear motors, no encoders.

## Why

The original balance law (protocol/PROTOCOL.md) turns the tilt error into wheel **acceleration**, integrates it into
a wheel speed, and runs an outer speed loop on the measured wheel speed. On these robots:

- there are no encoders, so the "measured" speed is the commanded speed echoed back: the speed loop reacts to its
  own output;
- a constant tilt error ramps the speed to its limit (1.6 deg of error reached 500 mm/s in 0.18 s on the bench);
- once at the limit the speed loop moves the target angle by 8 deg, so the wheels stay pinned until the tilt
  crosses that (recordings 20261115-010006 and -010120);
- the gains come from an LQR on the simulator model; TT motors, their gearbox backlash and the L298N are not that
  model.

Every published two-wheel TT balancer we found (ShillehTek Nano + L298N + TT 1:48, lukagabric/Franko, Cornell
ECE 4760, RCmags) uses a PID on the tilt angle that sets motor **power** directly.

## The law (`bal_mode` = 1)

```
v_err  = v_est - cmd_v                  v_est = low-passed duty * no-load speed (no encoders)
target = pitch_trim - clamp(kp_speed * v_err + ki_speed * int(v_err), +-5 deg)
e      = pitch - target
I     += e * dt            (full duty range; stops growing while the output is saturated)
duty   = bal_kp * e + bal_ki * I + bal_kd * pitch_rate            clamp +-1
left / right = duty -+ yaw differential (unchanged PI on the gyro turn rate)
```

- **The integral is the term that balances.** A geared DC motor is a speed source: duty sets wheel speed, and only
  wheel acceleration rights the body. With `l*theta'' = g*theta - v'` and `v = Kp*theta + Ki*int(theta) + Kd*theta'`
  the loop is stable only for `Ki > g` (as wheel speed per rad-second): about 0.13 duty/(deg s) here. The first
  version shipped with `bal_ki` 0 and a 0.25 duty cap; the robot leaned, drove at a matching speed and tipped
  (recording 20261115-024237, 11 episodes).
- **Bench behaviour.** Held away from its upright point the integral winds the wheels up to full speed. That is
  inherent to a law that can balance. Use the Tilt test on the bench; arm on the floor.
- **Deadband.** From 0.9.4 the motor backend maps the command onto the range in which the motor turns:
  duty = `deadband_dc` + (1 - `deadband_dc`) x command. `deadband_dc` must be close to the real start duty
  (Flamy 3 on the L298N: 0.60-0.65); Studio > Live > Motor start test measures and sets it.
- **Speed regulation.** The stored upright point is never exactly the balance point, and the tilt integral turns
  a fraction of a degree into full throttle (recording 20261115-031108: +0.7 deg, 16 % to 100 % duty in 3 s).
  The PI on the estimated speed leans the target against the motion and trims the upright point by itself. On the
  pendulum model with a 1 to 3 deg wrong upright point it stops within 0.2-0.5 m; without it, it runs away.
  Values on the robot: `kp_speed` 0.0258 (profile default), `ki_speed` 0.008 (set by hand; the profile default
  0.0011 is stable but slow).
- **Driving (from 0.9.4).** DRIVE is only the speed the regulation holds: lean = -(kp_speed x (speed - command)
  + ki_speed x integral), limited to 12 deg, in both directions at any time. No feedforward duty (the tilt integral
  cancelled it) and no separate command lean. The earlier forms (command lean + feedforward + "never lean back
  while a command is held") fell on forward-stop-back-stop in the model and never drove the robot
  (BRINGUP_LOG.md, 2026-12-04).
- **Fall cut-off, arming, parking tail, skills:** unchanged (the supervisor is untouched).

## Parameters (new, ids 38-41)

| id | name | default | range | meaning |
|---|---|---|---|---|
| 38 | bal_mode | 1 on the TT DC builds, else 0 | 0..1 | 0 = acceleration law (steppers / encoders), 1 = direct |
| 39 | bal_kp | 0.08 | 0..1 | duty per degree of tilt |
| 40 | bal_ki | 0.5 | 0..5 | duty per degree-second; must stay above about 0.13 |
| 41 | bal_kd | 0.0025 | 0..0.1 | duty per degree/second |

Starting values are close to ShillehTek's (Kp 20, Ki 150, Kd 0.6 on a 255 PWM scale = 0.08 / 0.59 / 0.0024). Tune on the
robot from Studio (Tune > Balance (direct)): Kp until it holds and starts to oscillate, back off 30 %, then Kd to
damp, then Ki to stop slow drift.

## Work items

1. Firmware: params 38-41, `BalanceController` direct branch, `control.cpp` wiring, unit tests.
2. Mirrors: `protocol.py`, PROTOCOL.md, iOS `ParamTable.swift`, robot manifests (Tune group).
3. Flash the board, set `deadband_dc` for the L298N, bench check with the Tilt test and a short armed run.
4. Not done here: the simulators still model the acceleration law; the residual 36 ms ticks while the tail servo
   moves.

## Test order on the robot

1. Calibrate the IMU (robot still), then Set upright here at the balance point (the MPU may be mounted any way
   round), then lean it forward and press Set forward.
2. Tilt test, wheels in the air: lean forward, both wheels forward.
4. Floor: hold it upright, arm, let go gently. Each run is recorded with a report.
