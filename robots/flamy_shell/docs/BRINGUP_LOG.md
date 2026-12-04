# Flamy 3 bring-up log

Newest entry last. One entry per working session: where we are, what happened, what was changed, what is next.
Hardware on the bench: ESP32 DevKit V1 (ESP32-D0WD-V3, 4 MB, CP2102), L298N, 2 x TT 1:48, MPU-6050, 7.5 V pack.
Run recordings and their reports: `studio/data/workspaces/flamy_shell/recordings/` (not in git).

## 2026-11-14: board up, firmware flashed

- The board did not enumerate (charge-only cable). With a data cable: CP2102 on `/dev/ttyUSB0`.
- Flashed `flamy_shell_esp32dev`. Boot log: MPU-6050 found at 0x68, soft-AP `Flamy-5C20`.
- L298N instead of the DRV8833: IN1-IN4 on GPIO 25/26/32/33, ENA+ENB on GPIO 27, same firmware.

## 2026-11-14/15: connect pipeline

- Problem: after flashing there was no way to connect. Studio was running the sim, Setup only took an IP, and the
  Arm switch did nothing silently.
- Changes: robot link over USB serial; Studio connects by itself after a flash; Robot Wi-Fi card on Setup
  (save / forget network, nearby networks); Arm explains refusals.
- Wi-Fi: the join failed because the name typed was `Code.Zer.0`; the network is `Code_Zer.0`. Still to do.

## 2026-11-15: arming and wheels

- Problem: Live did nothing, Calibrate was blocked. Cause: a failed get-up left the robot in `fallen`, and a
  disarmed `fallen` could not get back to `idle`. Fixed in the supervisor (+ unit test).
- Problem: wheels test stopped after 2 s with "motor driver fault". The USB link at 115200 baud dropped the
  reason. Link raised to 921600 baud.
- Problem: the MPU stopped answering after a restart (loose wire). Reseated by hand; firmware now warns on slow or
  failed IMU reads.
- Added: Set upright here (pitch trim from the current pitch), Tilt test, automatic recording + report of every
  armed run.
- Found with the loop profiler: the 200 Hz control loop was running at 25 Hz. Each 50 Hz servo PWM write blocked
  it for about 20 ms. Servo writes moved to their own task: 5.00 ms median afterwards. About 28 ticks per run still
  take 36-40 ms while the tail servo moves (suspected: motor PWM write waiting on the servo write). Open.

## 2026-11-15: wheels run at full speed when armed

- Symptom: armed with the MPU sitting still, the wheels go to full speed; tilting does not change them until the
  tilt is large.
- Recordings 20261115-010006 and -010120: +500 mm/s at 100 % duty from pitch -2.0 deg down to -10.5 deg, flipping
  to -500 mm/s below about -12 deg.
- Cause: the balance law integrates the tilt error into wheel speed (1.6 deg of error from the stored upright
  point reached the limit in 0.18 s), and the speed loop, which has no encoder to measure with, then holds it
  there. Not a wiring fault.
- Research: every published TT-motor balancer uses a PID on tilt straight to motor power.
- Fix: direct balance law, `bal_mode` 1, params 38-41. See [DIRECT_BALANCE_PLAN.md](DIRECT_BALANCE_PLAN.md).

## 2026-11-15: direct balance law implemented and flashed

- Firmware: `bal_mode` 1 (default on the TT DC builds), params 38-41, unit tests (proportional, rests at upright,
  no runaway on a constant error, drive command leans the target). Mirrored in Studio, PROTOCOL.md, the iOS table
  and the Tune page (group "Balance (direct)").
- A first version latched: the integral and the speed term held each other up (caught by the unit test). The
  integral now sees the real tilt only. `bal_ki` defaults to 0 (PD); add it on the floor against slow drift.
- On the robot (bench, MPU still, 1.6 deg from the stored upright point): duty settles at 0.33 and stays there
  for 26 s. Before: 1.00 within 0.2 s. `deadband_dc` set to 0.15 for the L298N and saved on the robot.
- Found: 20 s after boot the failed Wi-Fi join switched to the soft-AP, stalled the control loop for more than
  50 ms and the watchdog cut the motors until a reboot. Now the Wi-Fi mode switch waits until the motors are off,
  and a stall fault clears once the loop runs again (the robot stays disarmed until the next ARM).
- Confirmed with the loop profiler: the remaining 36-40 ms ticks are in the motor PWM write (section `ctrl`),
  only while a servo is moving (arm / disarm). Steady balancing is at 5 ms.

Next on the robot: Set upright here at the balance point (the stored point is 1.6 deg off where the MPU sits
now), Tilt test for wheel directions, then the first floor run. Tune `bal_kp`, then `bal_kd`, then `bal_ki`.

## 2026-11-15: IMU mounted the other way; serial permission

- Symptom: with the MPU fitted chip-down the robot showed upside down in Live (pitch -173 deg) and Set upright
  here failed.
- Cause 1: the Studio handler for Set upright here was broken by the Tilt test edit (its `def` line was lost), so
  the button raised an error. Restored.
- Cause 2: the firmware assumed the chip faces up (four fixed orientation codes) and the trim only covers
  +-10 deg.
- Fix: the firmware learns the mounting from gravity (param 42 `imu_cal`, `imu_math::frame_set_up` /
  `frame_set_forward`, stored in NVS). Set upright here: the pose held becomes pitch 0 in any orientation and
  `pitch_trim_deg` goes to 0. Set forward (new button): lean it forward at least 8 deg and press; that fixes which
  way is forward. Unit test over six mountings.
- On the robot: pitch -173.5 deg before, -0.03 deg after Set upright here. Set forward not done yet (needs the
  robot leaned by hand).
- Serial port: `sudo chmod` on /dev/ttyUSB0 is lost at every replug, and `usermod -aG dialout` only applies after
  a new login. Studio now restarts itself under `sg dialout` when the account is in the group but the session is
  not, so the USB link and uploads work without the chmod.
- Note: Studio hot-reloads its own Python; a reloaded instance kept running after its task was stopped and held
  the ports. Check with `pgrep -af perceptx_studio` before starting another.

## 2026-11-15: no balance on the floor: the law had no integral

- Symptom (forward set, calibrated, upright set): pushed back it drives a distance, then rushes forward. No
  balancing.
- Recording 20261115-024237 (152 s): duty follows the tilt with the right sign, but the tilt goes 0 to 10 deg in
  0.25 s (free-fall rate) and duty reaches 100 % only as it falls. At 15.9-16.7 s it holds -4 deg at -60 % duty
  for most of a second, then tips. 11 such episodes.
- Cause: the direct law as first written was PD (bal_ki 0, integral capped at 0.25 duty). A geared DC motor is a
  speed source, so PD sets wheel speed proportional to tilt; only wheel acceleration rights the body. Stability
  needs Ki > g (about 0.13 duty/(deg s) here). The published build the gains came from uses Ki 150 on a 255 scale
  (0.59); that term had been dropped.
- Fix: integral over the full duty range with anti-windup at saturation, `bal_ki` 0.5 (saved on the robot), the
  drift term removed, drive command leans the target directly. Unit test: a pendulum on a speed-source motor
  balances with the default gains and falls with bal_ki 0 or 0.05.
- Consequence: armed and held off its upright point, the wheels wind up to full speed again. That is inherent;
  the Tilt test is the bench check.
- Not yet run on the floor with this firmware.

## 2026-11-15: firmware upload over Wi-Fi (basic)

- Firmware: ArduinoOTA (port 3232, password = the hotspot password), handled only while the motors are off.
  `flamy_shell_esp32dev` now uses the two-slot layout `min_spiffs.csv` (2 x 1.9 MB; the build takes 86.6 % of a
  slot). NVS is at the same address, so the settings survived the change (checked: bal_ki, deadband, mounting).
- Studio: Firmware page port list offers the robot's Wi-Fi address; an IP as port uploads with espota.
- Flashed once over USB with the new layout. NOT tested end to end: the robot is not on the network yet
  (it still has `Code.Zer.0` saved), and this computer's firewall (ufw) is active: the robot connects back to
  TCP 3233, which may need `sudo ufw allow 3233/tcp`.
- No roll-back: a firmware that boots but cannot reach Wi-Fi needs the USB cable.
- Tests: the Studio e2e tests hung because the `sg dialout` restart swallowed their SIGTERM; Studio now skips the
  restart for `--sim`.

## 2026-11-15: balances for a while, then full throttle forward

- Symptom: tilt response is right with the wheels in the air; on the floor it drives off forward, straight, at
  full throttle.
- Recording 20261115-031108 (75 s): tilt within about +-2 deg for most of the run (the integral law balances),
  then at 21-29 s a constant +0.7 deg takes the duty from 16 % to 100 % in 3 s and holds it there.
- Cause: no speed regulation. The stored upright point is a fraction of a degree off the real balance point; the
  tilt integral keeps adding power on that error and nothing brings the speed back to zero.
- Fix: PI on the estimated speed (duty as the speed estimate) moves the target lean; its integral trims the
  upright point. Uses `kp_speed` / `ki_speed`; `ki_speed` 0.008 saved on the robot. Unit tests on the pendulum
  model: holds position with a 1 to 3 deg wrong upright point, drives at a commanded 300 mm/s, runs away without
  the speed terms.
- Also: the accelerometer read 0.84 g at rest. Set upright here now also stores an accelerometer gain so a still
  robot reads 1 g. Takes effect the next time Set upright here is pressed.
- Not yet run on the floor with this firmware.

## 2026-11-15: first balance; battery was front-heavy; smoothing

- The creep forward was mechanical: the battery sat at the front, so the balance point was more than 5 deg behind
  the pose set as upright and the speed regulation sat at its 5 deg limit (recording 20261115-034407, first 130 s:
  pitch mean -4.5 deg, duty mean +0.2, no saturation). Battery moved to the centre by the user: it balances.
- The hard vibration in that run was Studio: the Tune page's Revert sent stale "saved" values and switched the
  robot back to the old law (bal_mode 0, deadband 0.06, trim -3.5): 94 % saturated, 19 reversals/s. Studio now
  tells the page when the robot stores its values, so "saved" follows the robot.
- Recording 20261115-041051 (22 s balancing, battery centred): a 1.15 s rocking of +-5 to 10 deg with bursts.
  Two causes: the speed regulation was strong enough to swing the target between its +-5 deg limits at modest
  speeds (duty +0.45 while leaning back 5 deg), and every reversal jumped the duty by 2 x deadband (0.3).
- Changes: `kp_speed` 0.0258 -> 0.008, `ki_speed` 0.008 -> 0.004, `bal_kp` 0.08 -> 0.10, `bal_kd` 0.0025 -> 0.006,
  `bal_ki` 0.5 -> 0.4 (saved on the robot; all 48 nearby combinations are stable on the pendulum model). The
  deadband offset now fades in over the first 4 % of command.
- Not yet run on the floor with these values.

## 2026-11-15: vibration after the smoothing change; forward / back did not respond

- Recording 20261115-043744 (243 s balancing): 12 duty reversals a second, +-0.5 duty every 40-80 ms. The D term
  was as large as the P term (0.24 vs 0.28 mean). Cause: `bal_kd` had been raised 0.0025 -> 0.006 in the previous
  step; the raw gyro rate carries the gearbox backlash rattle (about 10 Hz) and the D term fed it back.
- Fix: `bal_kd` 0.003 (saved on the robot) and the D term now uses a low-passed rate (25 ms).
- Drive: left / right and the moves worked; forward / back did nothing. The commands arrived (cmd_v up to
  117 mm/s) but through `kp_speed` 0.008 they leaned the target by under 1 deg, lost in the vibration and the
  deadband. The drive command now leans the target with its own gain, 0.015 deg per mm/s (1.8 deg at 120 mm/s).
- Not yet run on the floor with this firmware.

## 2026-11-15: v0.9.0 committed and pushed; the rocking is the motor dead zone

- Everything committed to main as v0.9.0 and pushed with the tag; the bring-up recordings are in
  `robots/flamy_shell/recordings/` (compressed).
- Forward / back: the commands arrive (recording 20261115-050425, cmd_v ramps to +-117 mm/s) but ask for a
  1.75 deg lean while the robot rocks +-6 deg with +-50 % duty, so nothing is seen. Turning is added straight onto
  the wheels, which is why it works.
- The rocking (1.2 s period, 10-15 cm of travel, pitch sd 3.1 deg) is reproduced by the pendulum model once the
  motors have a real dead zone of 0.25-0.30 duty against the 0.15 the firmware compensated
  (`training/deadzone_model.py`): sd 2-3 deg, 10-15 cm, about one reversal a second. With the compensation at the
  real value the model stands within +-1 deg and 3 cm. Slight over-compensation is harmless in the model.
- Why it was smooth with the front-heavy battery: it was driving forward all the time, so the wheels never
  crossed the dead zone.
- Change: `deadband_dc` 0.15 -> 0.28, saved on the robot. No firmware change. Not yet run on the floor.
- To do: measure the real start-up duty of each motor instead of fitting it.

## 2026-11-15: forward / back: lean alone does not move this robot

- Recording 20261115-052816: back held at 350 mm/s for 6 s, twice. The body leaned as commanded (mean tilt
  -4.0 deg back, +3.1 deg forward, +1.2 deg standing) but the mean duty stayed under 10 % and the robot did not
  travel.
- Fit of the tilt dynamics from two runs (18 000 samples): tilt acceleration follows the motor duty (about
  -790 deg/s2 per unit duty, the motors' reaction on the body); the gravity term is about 5 /s2 where a body with
  its weight 10 cm above the axle would give about 100. Closed-loop data, so the numbers are rough.
- First reading (weight at or below the axle) was wrong: held by the wheels and released, the body falls over.
  Revised: the weight is only slightly above the axle. It falls, but a lean of a few degrees gives less torque
  than the gearbox friction holds, so "lean to go" has no authority. With the battery at the front, gravity
  pulled constantly and the robot drove forward well.
- Fix: the drive command is added straight to the wheel duty (cmd_v / no-load speed), as the turn already is. The
  lean per command stays. Unit test added; the pendulum drive test still holds 300 mm/s.
- Not yet run on the floor with this firmware.

## 2026-11-15 (evening): on Wi-Fi; drive, pushes and cut-offs

- The robot is on `Code_Zer.0` at 192.168.0.102 and Studio links to it over Wi-Fi.
- Recording 20261115-182034 (131 s balancing, calm: tilt sd 1.7 deg):
  - it stood at +4.7 deg from the stored upright point with the speed regulation at its 5 deg limit, so a forward
    command (lean clamped inside that limit) added nothing; back commands did lean it (2.6 deg);
  - the ESP32 reset by BROWNOUT at 154.7 s while balancing (t_ms restarted, fault `brownout`): the L298N's 5 V
    output sagged under motor load. This is one of the "motors shut off" events;
  - the other is by design: beyond `fall_angle_deg` (40) the supervisor cuts the motors.
- Research: hoverboard-type controllers are the same structure (torque from tilt and tilt rate, a speed state
  that integrates it, and a rest angle shifted by speed, "pushback"). A motor that saturates cannot balance;
  the tilt it can recover from is set by motor torque and top speed.
- Changes (firmware built and tested, NOT flashed: the robot was unreachable when it was ready):
  - speed regulation limit 5 -> 12 deg; the commanded lean (up to 6 deg) is added outside that limit;
  - self-trim: standing calmly for 3 s moves what the regulation learned into `pitch_trim_deg`, 0.5 deg at a time;
  - to set on the robot: `fall_angle_deg` 70, `stand_auto` 0, `getup_enable` 0 (no tail servo on this build).
- Hardware to do: feed the ESP32 from a 5 V buck converter (or at least a 470-1000 uF capacitor across VIN/GND).

## 2026-11-16: flashed over Wi-Fi; settings for free standing

- First firmware upload over Wi-Fi (ArduinoOTA, from Studio's Firmware job to 192.168.0.102): worked, 184 s
  including the build. The robot came back on the network by itself.
- The robot now runs commit `2842f2b` (12 deg regulation limit, command lean outside it, self-trim).
- Saved on the robot: `fall_angle_deg` 70, `stand_auto` 0, `getup_enable` 0.
- Next: floor run, then read the recording.

## 2026-11-16: the right wheel is not driving the robot

- Recording 20261116-135015 (75 s balancing, then a fall with no push).
- Fit of the turn rate against each wheel's command over the run: `yaw = -106 * left - 7 * right` (deg/s per
  full command). A working pair gives equal and opposite numbers (recording 20261115-052816: -35 / +37). The
  right wheel had already weakened in 20261115-182034 (-46 / +13). The robot has been balancing on the left
  wheel alone.
- What that explains: turn and spin commands did almost nothing; a forward / back command turned the robot
  instead of moving it; the fall at 74 s (the duty ran to full reverse, only the left wheel moved, the robot spun
  at 200 deg/s and the body went over); the small tilt it can recover from (half the torque).
- Cause is on the hardware side, not found yet: wheel loose on the right shaft, right motor wire or IN3/IN4
  (GPIO 32/33) wire, L298N channel B, or a stripped gearbox.
- Added: Live > Wheel check (wheels in the air): left wheel forward and back, then the right wheel, 2.5 s each.
- Firmware (flashed over Wi-Fi):
  - `fall_angle_deg` range up to 180 (180 = the motors are never cut for tilt); set to 180 and saved;
  - the turn integral drains in about 1 s when no turn is commanded (it sat at a 430 mm/s differential for 16 s).
- Limits that stay physical: a motor at full duty cannot accelerate any more, so the tilt this robot can recover
  from is set by motor torque and top speed (L298N drops about 2 V of the 7.5 V), not by a software limit.

## 2026-11-16 (afternoon): v0.9.1. Both wheels drive; resets, chatter and the drive behaviour

- The right wheel drives again (fit over 20261116-141636: left -187, right +222; before the fix -106 / -7).
  Both wheels now turn the robot 3 to 5 times harder than in the 15 Nov runs.
- Read: recordings 20261116-141004, -141034, -141456, -141636, -141726, -141811.
- "Falls on its own after a few seconds": every one is the ESP32 resetting by BROWNOUT in the middle of
  balancing (4 times in 3 runs: t_ms restarts, fault `brownout`, the motors go off and it drops). The supply dips
  when both motors reverse hard.
- The shaking: duty swinging +-0.9 with 11 sign changes a second (5-6 Hz), the body rocking +-4.5 deg at
  160 deg/s. The deadband offset (0.28, fitted while the wheels were slipping) is added almost as a step at
  every sign change, and the gains were tuned on a drivetrain 3 to 5 times weaker. The chatter is also what
  pulls the supply down.
- The upright point is about 3 deg off: standing mean pitch +2.5 to +5 in every run. The self-trim never ran
  because it waits for 3 calm seconds.
- Tilt: the duty does go to 100 % at large tilt and stays there to 90 deg and beyond (20261116-141034, 37-39 s).
  What is left is the motors' own limit.
- Driving works (20261116-141811, 350 mm/s commanded: mean pitch +5 to +9, mean duty 0.3-0.5), with the same
  chatter on top.
- Firmware changes (built, native tests pass, NOT flashed: the robot went off the network during the upload):
  - brownout detector off on the `flamy_shell_esp32dev` build (`FLAMY_BROWNOUT_DET_OFF`);
  - deadband offset fades in over the first 15 % of command instead of 4 %;
  - driving: the regulation works on the difference to the commanded speed and may never lean the body against
    the travel; leaning back only happens once the command ramps to zero (stopping);
  - self-trim accepts 4 deg of error instead of 2.
- Settings to put on the robot with it: `bal_kp` 0.06, `bal_ki` 0.3, `bal_kd` 0.002, `deadband_dc` 0.20,
  `pitch_trim_deg` 3.0. They are reasoned from the recordings, not yet tried.
- Hardware, still the real cure for the resets: 5 V buck converter for the ESP32, or 470-1000 uF across VIN/GND.

## 2026-11-16 (15:00): v0.9.1 firmware on the robot

- Three Wi-Fi uploads failed first ("No response from the ESP"): the robot answered ping but restarted or stopped
  answering when the upload began. The fourth, sent straight with espota.py, went through. Not explained yet;
  the supply is the suspect. A USB flash avoids it.
- Saved on the robot: `bal_kp` 0.06, `bal_ki` 0.3, `bal_kd` 0.002, `deadband_dc` 0.20, `pitch_trim_deg` 3.0
  (`fall_angle_deg` 180, `stand_auto` 0, `getup_enable` 0 unchanged).
- Next: floor run (stand 10 s, forward, stop, back), then read the recording.

## 2026-11-17: standing and pushes work; the arrows did not drive

- Recording 20261117-152812 (434 s, no reset). Standing and push recovery work with the v0.9.1 values:
  duty within +-0.5, 2 to 5 sign changes a second (was +-0.9 and 11).
- Forward / back arrows did nothing. At 350 mm/s commanded the mean duty was 0.12 (the command alone is 0.27)
  with the body leaning 12 deg. Cause: the v0.9.1 drive law let the regulation ask for more lean while under
  speed (0.8 deg/s more from the integral). More lean is made by slowing the wheels, so the target ran ahead of
  the body and the duty was cut.
- Fix (built, native tests pass): while driving the regulation is held. The commanded lean fades out as the
  wheels reach the commanded speed, only overspeed takes lean away, never past upright.
- The right wheel again has no effect on turning in the three parts of this run with a turn command
  (yaw fit left -28 / right 0, -52 / 3, -104 / 5; on 2026-11-16 afternoon it was -187 / +222). It comes and
  goes: loose wire or a wheel slipping on its shaft. Turn commands gave under 20 deg/s.
- Flashed over Wi-Fi at 15:58 with the robot disarmed. No settings changed. Standing law untouched by this fix
  (it only acts while a drive command is active).

## 2026-11-17 (16:30): the drive fix was worse; the 16 Nov drive law is restored

- Recordings 20261117-161147 and -161401 (the 15:58 firmware): standing and pushes as before; forward / back
  still dead.
- Mean duty while a forward command above 300 mm/s was held:
  | firmware | mean duty | mean pitch |
  |---|---|---|
  | 16 Nov law (20261116-141811) | +0.32 | 6.1 |
  | v0.9.1 (20261117-152812) | +0.11 | 12.1 |
  | 15:58 fix (20261117-161147, -161401) | -0.08, +0.01 | 8.3, 10.7 |
- Why the rewrites failed: the tilt integral cancels a feedforward on the duty. The wheels start, the body
  pitches back, the integral takes the duty away again, and the gearbox friction lets the body sit still at a
  lean. What moved the robot on 16 Nov was the speed integral growing the lean until the body tipped into the
  travel.
- Change: the drive part of `step_direct` is back to the 16 Nov form (commit 2842f2b). Two things differ from
  it: a held drive command never leans the target back against the travel, and the turn integral drains.
  Standing code and all settings untouched.
- Built, native tests pass. Flashed over Wi-Fi at 16:22 on 2026-11-17 with the robot disarmed; no settings changed.

## 2026-12-04: forward / back with the PS4 controller: late, slow, and capped

- Recordings 20261204-163133 to -165103 (Studio on Wi-Fi, controller driving). Turning was fine; forward / back
  was not, for four reasons, none of them the 16 Nov drive law on a held command (a held forward command does
  move it at about the commanded speed: 556 mm in 2.6 s at 208 mm/s, 642 mm in 1.9 s at 190 mm/s):
  1. Speed cap in Studio: `robot.yaml` max_speed_m_s 0.35, so full stick on the fastest preset sent 0.35 m/s
     (27 % of the 1291 mm/s at full duty). The firmware profile capped it at 500 mm/s as well.
  2. Setpoint ramp 300 mm/s2 (shell profile `max_accel_mm_s2`): 0 to 270 mm/s took 0.9 s and forward to back
     2.3 s, so a 1 s back push after forward never got past zero and the robot kept going forward
     (20261204-164351, 30.8 to 32.6 s: the robot ran the command from a second earlier).
  3. The Wi-Fi link stalls: telemetry gaps over 0.3 s 10 to 14 times a minute, up to 3.4 s, 17 % of one run
     (164351); ping 83 to 330 ms. Over USB the same day: 3 to 4 ms and no gaps. Commands and stops arrive late
     or in bursts. Both ends use Wi-Fi power saving: the laptop (NetworkManager `wifi.powersave = 3`) and, most
     likely, the robot: BLE is compiled in (FLAMY_HAS_BLE), and with Bluetooth on the ESP32 keeps Wi-Fi modem
     sleep regardless of `WiFi.setSleep(false)`.
  4. Raising the ramp alone is not possible with the 16 Nov law: on the pendulum model it falls on a quick
     forward-then-back push at any ramp above 300 mm/s2, at every top speed. The wheel feedforward drives the
     wheels against the backward lean the body needs to slow down.
- Firmware change (the hoverboard order: lean first, the wheels follow): the drive feedforward goes onto the
  duty through a 0.8 s low-pass (`DIRECT_CMD_FF_TAU_S`); the target lean still moves at once. Pendulum with the
  robot's saved gains and a 150 ms link delay: 700 mm/s at 1200 mm/s2 holds, 90 % of top speed in 0.9 s, moving
  back 1.1 s after a back push, worst tilt 17 deg (old law: falls). Unit test
  `test_direct_quick_reversal_at_full_speed` (fails on the old law). Chosen over leaning on the speed shortfall
  and over a duty pushback, which were worse or made no difference in the same sweep.
- Shell profile: `max_speed_mm_s` 500 -> 700 (54 % of full duty, the rest for balancing), `max_accel_mm_s2`
  300 -> 1200; `robot.yaml` max_speed_m_s 0.35 -> 0.7. 900 mm/s fell on the fitted plant model at every ramp.
- Studio: the controller drives at the robot's top speed at full stick (R1 / L1 step its own speed, L2 creeps,
  R2 boosts); the keyboard keeps the page preset.
- ORDER on the robot: flash first, then set `max_speed_mm_s` 700 and `max_accel_mm_s2` 1200 and save. The saved
  values override the profile, and the 1200 ramp on the old firmware is the case that falls.
- 17:30: firmware 0.9.2 flashed over USB (`firmware/release.py flash 0.9.2`), robot reports fw 0.9.2;
  `max_speed_mm_s` 700 and `max_accel_mm_s2` 1200 set and saved (were 500 / 300). Before flashing, the whole
  4 MB flash was read back: `firmware/releases/backups/flamy3_full_flash_before_0.9.2_20261204.bin` (both app
  images valid). Roll back: `release.py restore-full <that file>` (also restores the settings saved then), or
  set max_accel_mm_s2 back to 300 first if only the old firmware is wanted.
- Floor test to do: forward full stick 3 s, back 1 s, release; then back; read the recording.

## Open

- Try the arrows on the restored drive law; check standing and pushes are as before.
- Floor test of 0.9.2 (flashed and set 2026-12-04, see that entry).
- Wi-Fi latency: laptop power saving off; consider a build without BLE (FLAMY_NO_BLE) if the phone app does not
  use Bluetooth to this robot.
- Right wheel drive is intermittent: Live > Wheel check, then the right motor wires and the wheel on its shaft.
- Wi-Fi upload fails when the robot restarts during it: find out why it restarts while idle.
- Floor run on the new firmware: standing, forward / back, pushes; then tune.
- IMU mounting: press Set forward once with the robot leaned forward; then the Tilt test.
- The parking-tail angles assume pitch 0 = body vertical; with pitch 0 = balance point they are off by the old trim (about 3.5 deg). Check the park / stand-up on the real robot.
- Power: feed the ESP32 from a 5 V buck converter (brownout reset on 2026-11-15).
- Battery sense: the robot reads 0.6 V; the divider on GPIO 34 is not wired, so low-battery protection is off.
- Slow control ticks while a servo moves: move the servos off LEDC (MCPWM or RMT) so they cannot block the motor PWM.
- `deadband_dc` 0.15 is a starting value from the literature; measure the real start-up duty of each motor.
- The simulators still model the acceleration law for the TT builds.
- `tests.test_sts3215_part` (Crab servo) fails; it predates this work.
