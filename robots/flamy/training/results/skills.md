# Flamy skills: learned vs hand-written baseline

## Update 2026-11-13: MG90S kickstand (read this first)

The kickstand servo is now an MG90S (0.216 N m) and the stand is a parking leg: no stand push, no catch, one rest
pose (13 deg lean back). The body is 35 g lighter. Everything below the line "Generated 2026-11-10" was measured on
the old robot with the 1.96 N m servo and is kept as history only: its get_up, rest_down and catch rows no longer
describe the robot. Re-run on the new model (CMA-ES, 50 episodes per scenario, same seeds for baseline and candidate):

| skill | search | built-in success | learned success | verdict | shipped |
|---|---|---|---|---|---|
| get_up | 8 gen x 8 pop, 576 episodes, 168 s in all | 65.5 % | 76.5 % | beats | promoted v2 (gains), job t12-20261113-get_up |
| rest_down | 8 gen x 6 pop, 165 s in all | 96.0 % | 95.0 % | worse | built-in ships; the v1 package is removed |
| catch | not trained | | | | removed: a parking leg cannot catch a fall |
| balance | 8 gen x 8 pop, 614 s in all | 50.0 % | 2.4 % | worse | not promoted (see the last note) |

Per scenario:

| scenario (n=50) | built-in | learned |
|---|---|---|
| get_up_rest@flat (parked on the leg, wheels stand it up) | 100 %, 1.37 s | 100 %, 1.37 s |
| get_up_rest@rough | 100 %, 1.54 s | 100 %, 1.54 s |
| get_up_nose@flat (face down, wheel throw) | 14 % | 54 % |
| get_up_guard@flat (nose + holder; success = gives up cleanly or gets up, phone clear) | 48 % | 52 % |
| rest_down@flat | 100 %, 3.1 s | 100 %, 2.9 s |
| rest_down@rough | 92 % | 90 % |

Notes:
- Peak stand-servo torque in every get_up / rest_down episode is at most 0.216 N m, the MG90S stall, reached for a
  moment while the leg swings freely. The parked load goes into the leg's hard stop (`cad/stand_parking_study.py`
  separates the two).
- get-up from the back is not a scenario any more: it fails by design (FALLEN, "help me up").
- `phone_clear` in the nose and guard scenarios is now measured on a phone box that lies landscape like the phone
  (the exporter had it portrait): it reads -2 to -11 mm there, i.e. on the nose + holder pose the holder's lips are on
  the floor and the box reaches it. That pose is a forward fall; nothing about it changed with the servo.
- Installed skills as loaded by FlamySim (`skills_installed_check.json`, 30 episodes per scenario, 2026-11-13):
  get_up v2: rest 100 / 100 %, nose 57 %, guard 53 %; rest_down (built-in): 100 / 97 %; turn_left, turn_right v1:
  100 % on flat and rough; drive_straight (built-in): 83 % flat, 33 % rocks.
- **balance v1 is worse than the built-in gains on the current model**: push recovery 33 % (flat and rough) and
  tracking 40 % with the package, against 86 / 90 / 74 % with the default gains (50 episodes). The same package on the
  model as it was before the servo swap gives 40 / 40 / 65 % (20 episodes), so this predates the swap: the 92 % in the
  table below is from the lighter head of 2026-11-10. It is still installed. A new search (t12-20261113-balance)
  found nothing usable. Removing `balance` from `skills/index.yaml` would put the default gains back.

---


Generated 2026-11-10 18:33 by `robots/flamy/training/skillpack.py` (MuJoCo 3.17.0, virtual firmware sim/flamy_sim.py, domain randomisation per episode; see robots/flamy/docs/SKILLS.md). Same seeds for baseline and candidate.

| skill | algo | search | eval episodes | baseline success | learned success | baseline return | learned return | verdict | shipped |
|---|---|---|---|---|---|---|---|---|---|
| balance | cma-es 4-D | 8 gen x 8 pop, 360 episodes, 123 s | 250 | 39.6 % | 52.0 % | -25.49 | -2.18 | beats | promoted v1 (gains) |
| get_up | cma-es 4-D | 8 gen x 8 pop, 576 episodes, 130 s | 200 | 91.5 % | 94.5 % | 64.34 | 70.30 | beats | candidate only, built-in ships (runtime cannot apply gains overrides yet) |
| rest_down | cma-es 3-D | 8 gen x 6 pop, 336 episodes, 97 s | 100 | 98.0 % | 100.0 % | 71.42 | 83.87 | beats | candidate only, built-in ships (runtime cannot apply gains overrides yet) |
| catch | cma-es 3-D | 8 gen x 6 pop, 336 episodes, 79 s | 100 | 69.0 % | 69.0 % | 58.28 | 58.28 | matches | built-in (search found nothing better) |
| turn_left | cma-es 5-D | 10 gen x 8 pop, 360 episodes, 94 s | 100 | 100.0 % | 100.0 % | -10.78 | -6.97 | beats | promoted v1 (mlp) |
| turn_right | cma-es 5-D | 10 gen x 8 pop, 360 episodes, 153 s | 100 | 100.0 % | 100.0 % | -10.85 | -7.35 | beats | promoted v1 (mlp) |
| drive_straight | cma-es 2-D | 8 gen x 6 pop, 224 episodes, 66 s | 100 | 24.0 % | 22.0 % | -26.29 | -27.71 | worse | built-in (candidate worse) |

## Notes

- "success" is strict per scenario (see envs.py): balance_push = no fall and settled (|pitch-base| < 1.5 deg, |v| < 0.06 m/s for 0.3 s) within 3 s of a 2-5 N shove; balance_track = no fall and rms speed error < 10 % + 2 cm/s over 2 s of a 0.2-0.4 m/s command; get-up/rest/catch = end state + rest angle + phone never touching the terrain.
- balance_track on the 8 deg ramp: no falls, but the speed loop lags the setpoint by 0.1-0.5 m/s up the slope (0 % by the strict tracking criterion for both gain sets). On the 15 mm step: about 20 % fall and the rest stall at the step edge at 0.2-0.4 m/s. Both are limits of the current PD/PI structure, not of the learned gains.
- catch: about 10 % of 15-30 N backward shoves on flat (and about half on rough, where the bumps also hit the phone) swing the body past -100 deg before the stand is out, so the phone touches the ground or the body flips onto the nose and guard. The CMA-ES over the catch schedule found no better constants: a faster stand (servo speed) or catching earlier than fall_angle 40 deg is what would help.
- drive_straight: the stop decision uses wheel odometry. Balancing lean and slip spread the true distance by about +-5 cm, so the 5 cm success window is often missed by both versions. No package can drive it yet (the runtime has no act for the balancing speed setpoint).
- get_up_guard (nose + phone guard, ~80 deg): the wheels are off the floor and it is not recoverable. Success = ending in FALLEN with the phone clear (or, when the pose rolled back onto the nose while settling, getting up). The 1/50 failure: IDLE deploys the stand while face-down, which levers the body to ~37 deg exactly when ARM arrives. The supervisor then enters ARMED_WAIT, the body falls back onto the nose (47 deg), and it sits in ARMED_WAIT forever (supervisor finding for A2).
- Final check with the promoted packages loaded by FlamySim itself from robots/flamy/skills/ (no injection), 50 episodes per scenario: balance: balance_push@flat 92 %, balance_push@rough 88 %, balance_track@flat 80 %, balance_track@ramp 0 %, balance_track@step 0 %; turn_left: turn_left@flat 100 %, turn_left@rough 100 %; turn_right: turn_right@flat 100 %, turn_right@rough 100 %. Full cycle in plain FlamySim (turn L 90, turn R 135, catch, get up, rest down): 5/6 random seeds, all turns within 1 deg; the failing seed is a built-in catch failure.

## Per scenario

### balance

best parameters: `{"kp_pitch": 0.9643, "kd_pitch": 0.1214, "kp_speed": 0.036, "ki_speed": 0.0006}`  
baseline: `{"kp_pitch": 1.4066, "kd_pitch": 0.0558, "kp_speed": 0.0183, "ki_speed": 0.0014}`

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| balance_push@flat (n=50) | baseline | 70 % | push_dev_deg 7.6732 | settle_s 2.0216 | drift_m 0.3211 |  |
| balance_push@flat (n=50) | learned | 92 % | push_dev_deg 8.135 | settle_s 1.8088 | drift_m 0.3568 |  |
| balance_push@rough (n=50) | baseline | 80 % | push_dev_deg 7.626 | settle_s 1.8958 | drift_m 0.2795 |  |
| balance_push@rough (n=50) | learned | 88 % | push_dev_deg 8.125 | settle_s 2.0167 | drift_m 0.3165 |  |
| balance_track@flat (n=50) | baseline | 48 % | v_err 0.0527 | stop_v 0.0399 | pitch_std_deg 2.06 |  |
| balance_track@flat (n=50) | learned | 80 % | v_err 0.0345 | stop_v 0.0322 | pitch_std_deg 2.6982 |  |
| balance_track@ramp (n=50) | baseline | 0 % | v_err 0.2511 | stop_v 0.0456 | pitch_std_deg 2.2702 |  |
| balance_track@ramp (n=50) | learned | 0 % | v_err 0.1773 | stop_v 0.051 | pitch_std_deg 3.2074 |  |
| balance_track@step (n=50) | baseline | 0 % | v_err 0.846 | stop_v 1.0 | pitch_std_deg 11.8432 |  |
| balance_track@step (n=50) | learned | 0 % | v_err 0.5643 | stop_v 0.1877 | pitch_std_deg 5.3379 |  |

### get_up

best parameters: `{"GETUP_HANDOVER_DEG": 4.8123, "SWING_ACCEL": 19.6315, "SWING_CATCH_DEG": 10.893, "GETUP_SETTLE_S": 0.1922}`  
baseline: `{"GETUP_HANDOVER_DEG": 7.0, "SWING_ACCEL": 20.0, "SWING_CATCH_DEG": 15.0, "GETUP_SETTLE_S": 0.25}`

> not runnable by the current skill runtime: skill_runtime.PackageSkill treats kind 'gains' on a non-balance skill as an instant DONE; it needs built-in constant overrides (see docs/SKILLS.md) before this can ship

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| get_up_rest@flat (n=50) | baseline | 100 % | t_up_s 1.5261 | peak_servo_max_nm 2.03 | drift_m 0.1295 | phone_clear_min_mm 60.6 |
| get_up_rest@flat (n=50) | learned | 100 % | t_up_s 1.3902 | peak_servo_max_nm 2.03 | drift_m 0.1179 | phone_clear_min_mm 60.6 |
| get_up_rest@rough (n=50) | baseline | 100 % | t_up_s 1.5299 | peak_servo_max_nm 2.057 | drift_m 0.113 | phone_clear_min_mm 65.9 |
| get_up_rest@rough (n=50) | learned | 100 % | t_up_s 1.406 | peak_servo_max_nm 2.057 | drift_m 0.0995 | phone_clear_min_mm 65.9 |
| get_up_nose@flat (n=50) | baseline | 68 % | t_up_s 4.1427 | drift_m 0.9374 | phone_clear_min_mm 11.6 |  |
| get_up_nose@flat (n=50) | learned | 80 % | t_up_s 3.099 | drift_m 0.739 | phone_clear_min_mm 10.7 |  |
| get_up_guard@flat (n=50) | baseline | 98 % | drift_m 0.0293 | phone_clear_min_mm 21.0 |  |  |
| get_up_guard@flat (n=50) | learned | 98 % | drift_m 0.0268 | phone_clear_min_mm 21.0 |  |  |

### rest_down

best parameters: `{"REST_TOUCH_DEG": 4.1411, "REST_LEAN_DEG": 7.7562, "REST_LEAN_S": 0.2005}`  
baseline: `{"REST_TOUCH_DEG": 8.0, "REST_LEAN_DEG": 4.0, "REST_LEAN_S": 0.6}`

> not runnable by the current skill runtime: skill_runtime.PackageSkill treats kind 'gains' on a non-balance skill as an instant DONE; it needs built-in constant overrides (see docs/SKILLS.md) before this can ship

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| rest_down@flat (n=50) | baseline | 96 % | t_rest_s 4.6674 | peak_servo_max_nm 1.81 | drift_m 0.2611 | phone_clear_min_mm 71.7 |
| rest_down@flat (n=50) | learned | 100 % | t_rest_s 3.5207 | peak_servo_max_nm 1.812 | drift_m 0.0661 | phone_clear_min_mm 71.7 |
| rest_down@rough (n=50) | baseline | 100 % | t_rest_s 3.7426 | peak_servo_max_nm 1.834 | drift_m 0.1978 | phone_clear_min_mm 75.7 |
| rest_down@rough (n=50) | learned | 100 % | t_rest_s 2.9592 | peak_servo_max_nm 1.898 | drift_m 0.067 | phone_clear_min_mm 75.3 |

### catch

best parameters: `{"CATCH_FAST_MAX_ALPHA": 45.0, "CATCH_SLOW_DPS": 40.0, "CATCH_HOLD_S": 0.6}`  
baseline: `{"CATCH_FAST_MAX_ALPHA": 45.0, "CATCH_SLOW_DPS": 40.0, "CATCH_HOLD_S": 0.6}`

> not runnable by the current skill runtime: skill_runtime.PackageSkill treats kind 'gains' on a non-balance skill as an instant DONE; it needs built-in constant overrides (see docs/SKILLS.md) before this can ship

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| catch@flat (n=50) | baseline | 88 % | t_rest_s 2.0491 | peak_servo_max_nm 2.055 | drift_m 0.3818 | phone_clear_min_mm -8.1 |
| catch@flat (n=50) | learned | 88 % | t_rest_s 2.0491 | peak_servo_max_nm 2.055 | drift_m 0.3818 | phone_clear_min_mm -8.1 |
| catch@rough (n=50) | baseline | 50 % | t_rest_s 1.5989 | peak_servo_max_nm 2.057 | drift_m 0.3209 | phone_clear_min_mm -23.2 |
| catch@rough (n=50) | learned | 50 % | t_rest_s 1.5989 | peak_servo_max_nm 2.057 | drift_m 0.3209 | phone_clear_min_mm -23.2 |

### turn_left

best parameters: `{"K": 7.8036, "W": 2.9123, "lead": 0.0048, "tol_deg": 2.3564, "rtol": 0.0621}`  
baseline: `{"K": 3.0, "W": 1.6, "lead": 0.0, "tol_deg": 2.0, "rtol": 0.6}`

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| turn_left@flat (n=50) | baseline | 100 % | err_deg -2.0458 | overshoot_deg 0.0 | t_done_s 2.0165 | drift_m 0.1293 |
| turn_left@flat (n=50) | learned | 100 % | err_deg -0.5158 | overshoot_deg 0.0006 | t_done_s 1.3128 | drift_m 0.1113 |
| turn_left@rough (n=50) | baseline | 100 % | err_deg -2.0288 | overshoot_deg 0.0 | t_done_s 2.0385 | drift_m 0.1368 |
| turn_left@rough (n=50) | learned | 100 % | err_deg -0.7334 | overshoot_deg 0.1022 | t_done_s 1.2654 | drift_m 0.124 |

### turn_right

best parameters: `{"K": 7.1962, "W": 2.788, "lead": 0.0211, "tol_deg": 0.8623, "rtol": 0.0954}`  
baseline: `{"K": 3.0, "W": 1.6, "lead": 0.0, "tol_deg": 2.0, "rtol": 0.6}`

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| turn_right@flat (n=50) | baseline | 100 % | err_deg -2.137 | overshoot_deg 0.0 | t_done_s 2.0137 | drift_m 0.1292 |
| turn_right@flat (n=50) | learned | 100 % | err_deg -0.8276 | overshoot_deg 0.0 | t_done_s 1.3656 | drift_m 0.1136 |
| turn_right@rough (n=50) | baseline | 100 % | err_deg -1.9824 | overshoot_deg 0.0074 | t_done_s 2.0252 | drift_m 0.143 |
| turn_right@rough (n=50) | learned | 100 % | err_deg -0.731 | overshoot_deg 0.0696 | t_done_s 1.3413 | drift_m 0.1289 |

### drive_straight

best parameters: `{"DRIVE_SPEED": 0.3014, "DRIVE_GAIN": 5.8895}`  
baseline: `{"DRIVE_SPEED": 0.25, "DRIVE_GAIN": 2.0}`

> not runnable by the current skill runtime: skill_runtime.PackageSkill treats kind 'gains' on a non-balance skill as an instant DONE; it needs built-in constant overrides (see docs/SKILLS.md) before this can ship

| scenario | policy | success | metric 1 | metric 2 | metric 3 | metric 4 |
|---|---|---|---|---|---|---|
| drive_straight@flat (n=50) | baseline | 34 % | err_m 0.0043 | lateral_m 0.0014 | t_done_s 3.1445 |  |
| drive_straight@flat (n=50) | learned | 28 % | err_m 0.0739 | lateral_m 0.0016 | t_done_s 2.0711 |  |
| drive_straight@rocks (n=50) | baseline | 14 % | err_m -0.0275 | lateral_m 0.0116 | t_done_s 4.897 |  |
| drive_straight@rocks (n=50) | learned | 16 % | err_m 0.0262 | lateral_m 0.0159 | t_done_s 3.9416 |  |

