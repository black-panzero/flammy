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

## 2026-12-04 (evening): why forward / back never worked: read of every recording since 15 Nov

- Read: all recordings 20261115 to 20261204 (state frames, robot time `t_ms`), firmware `step_direct`,
  `motor_math::dc_duty`, `motors_dc.cpp`. No firmware or setting changed.
- 1. The motors do nothing below about 0.60-0.65 PWM, in both directions, in every run since 15 Nov. Measured from
  the body's reaction (tilt acceleration against the PWM sent, 20 000 samples a run): 0 deg/s2 up to 0.6, then
  -2000 to -4500 deg/s2 at 0.7-0.9. `deadband_dc` compensates 0.20 (it was 0.15, then 0.28). As built the robot has
  an L298N (about 2 V lost of 7.4 V), not the DRV8833 in BUILD.md: 3 V to start a loaded TT motor is 0.6 of what is
  left. Only 0.6-1.0 of the PWM range does anything.
- 2. That dead zone is the standing rocking (+-8 deg, 0.7-1.2 s): the body rolls over with the wheels locked until
  the command passes 0.6, the motors then kick it back at 130 deg/s, and it rolls the other way.
- 3. A drive command does not reach the wheels. 0.9.2, full stick (20261204-173447, 10-18 s): forward 700 mm/s
  asked, feedforward +0.54, PWM sent swung -0.7..+0.8 with mean +0.19; back 700 asked, mean PWM -0.08. The tilt
  integral holds the body at the commanded lean and cancels the feedforward (as found on 17 Nov); the body leaned
  +10 / -5 deg and the wheels stayed inside the dead zone.
- 4. Lean cannot move this robot: its weight is at the axle (battery on the floor, below it). The gravity term
  fitted from motors-idle samples is under about 20 /s2 and changes sign between runs (a 10 cm pendulum: 98).
  "Lean to go" (hoverboard order) needs the weight well above the axle.
- 5. The robot has no speed measurement. `v_left` / `v_right`, `x_mm` / `y_mm` are the command integrated
  (`motors_dc.cpp`: est = command). The "556 mm in 2.6 s" in the entry above is that number, not travel.
- 6. Turning works because it is closed on the gyro: the yaw integral winds up until the wheels really turn, and
  nothing in the balance loop opposes it. Even so it gives about a third of the rate asked (39 of 120 deg/s).
- 7. Other: forward turned the robot in 20261204-163133 (-104 to -121 deg/s with no turn asked; one wheel weaker,
  as on 16 and 17 Nov). Battery sense reads 572 mV (not wired: no low-battery check). 154125 / 160942 and the runs
  after 17:43 are full duty with the body still (wheels in the air or no motor power): nothing stops that.
  Wi-Fi: 99 telemetry gaps over 0.3 s in 165103, longest 6.4 s.
- What would fix it, in order: fit the DRV8833 (or TB6612) the design names; move the battery up; add wheel
  encoders, then the cascade law already in `step()` applies. Firmware alone: try `DC_PWM_HZ` 200-500 instead of
  20 000 (pulses that break the stiction), measure each wheel's start-up PWM, and a drive mode on the tail
  (three points on the floor, wheels driven directly).

## 2026-12-04 (18:00): arming self-starts; stall cutoff; Studio shows only measured motion (fw 0.9.3)

- Arming bug: ARM went to ARMED_WAIT and waited for the body within 5 deg of upright for 0.5 s. The shell rests
  on its body at about +-27 deg, so it only started once someone lifted it (recording 20261204-173447: armed at
  -26 deg, 14 s in ARMED_WAIT until it was picked up).
- "Fails to arm" now (17:43 on): it did arm and balance, but the wheels had no power. From 532 s in 173447 and in
  -174426, -174523, -174923 the duty sat at +-1 for minutes with the pitch still to 0.1 deg. Confirmed by Darell:
  a power problem on the motors. With no encoders the firmware could not tell, and Studio showed the duty-derived
  speed as motion (1291 mm/s, odometry tens of metres).
- Firmware 0.9.3 (lib/safety):
  - ARMED_WAIT -> BALANCING on the next tick when |pitch - trim| <= 45 deg (capped at fall_angle_deg). Further over
    it waits as before (get-up skills unchanged).
  - Stall cutoff: DC duty (signed mean of both wheels) >= 0.95 for 2 s while the body moves < 3 deg -> motors off,
    disarmed, warning "wheels not moving at full power: motors off (check the motor battery and wires)". A body
    swinging up from rest at full duty is not a stall; a spin on the spot is not either.
  - Tests: test_arm_self_starts_from_rest, test_stall_disarms; test_boot_to_idle_and_arm_wait updated. Sim twin
    (robots/flamy/sim/flamy_sim.py) has the same arming rule.
  - Flashed over USB at 17:55 (`release.py flash 0.9.3`). Not yet seen reporting 0.9.3: the robot was off Wi-Fi
    and then unplugged right after. Roll back: `release.py flash 0.9.2`.
- Studio: with a DC robot without encoders (INFO caps bit 0x04 clear) the CAD view no longer spins the wheels or
  slides the grid, the odometry map keeps the robot at the origin with no trail, and the speed readouts say
  "not measured" / "(cmd)". Pitch, roll and heading are IMU values and stay live.
- To check: from rest on its body, ARM -> it should stand up by itself. If the TT motors cannot lift it from
  27 deg the stall cutoff disarms it after 2 s with the warning; then the reach (ARM_SELF_START_DEG) is the knob.

## 2026-12-04 (18:40): forward / back, the code side: new drive law, motor start duty, start test (fw 0.9.4)

Everything in the evening entry above that code can fix, on the hardware as it is. Not yet on the robot: it was
unplugged (motor power fault) when this was built. Checked in unit tests and on a model fitted to the recordings
only; the floor test is still to do.

- Motor map (lib/motor_math `dc_duty`): was duty = command + deadband, clipped. Now duty = deadband + (1 - deadband)
  x command: the whole command range lands on the range in which the motor turns, and full command is full duty.
  The offset fades in over the first 6 % of command (was 15 %). `deadband_dc` range is now 0..0.9 (was 0..0.5:
  the real 0.60-0.65 could not even be entered).
- Drive law (`step_direct`): the command no longer adds a feedforward duty or its own lean. One speed loop sets the
  lean: lean = -(kp_speed x (speed - command) + ki_speed x integral), limited to 12 deg, integral held at the limit.
  Removed: the feedforward (the tilt integral cancelled it), the command lean, and the rule "never lean back while
  a command is held". With that rule the old law fell on forward-stop-back-stop in the model even with ideal motors.
- Limits for this body (shell profile and defaults): max_speed 500 mm/s, max_accel 300 mm/s2 (0.9.2's 1200 was
  checked on a body with its weight 10 cm up; this one can follow about 300). Studio full stick stays 0.35 m/s.
- Studio > Live > "Motor start test": robot on the floor on its body, hands off. Nudges each wheel, forward and
  back, raising the duty until the gyro sees the robot move; reports the four start duties and sets `deadband_dc`
  to 0.93 x the lowest (Tune > Save keeps it). Uneven wheels (> 0.12 apart) are flagged.
- Build `flamy_shell_esp32dev_pwm500`: the same firmware with the motor PWM at 500 Hz instead of 20 kHz, to try.
  Low-frequency PWM usually starts these gear motors at a much lower duty (they whine). Compare the start test
  on both builds; keep the one with the lower start duty.
- Model (weight at the axle, motors dead below 0.60), stand 4 s, forward 6 s, stop, back 6 s, stop:
  - 0.9.3 as it was (deadband 0.20 added): rocks 24 deg peak to peak standing, +17 mm/s forward. Matches the robot.
  - 0.9.4 with deadband 0.56-0.60: rocks 3-7 deg, drives 1.3-1.6 m forward and 1.5-1.9 m back, worst tilt 8 deg.
  - The result depends on the deadband being close: 0.56 set against a real 0.65 rocks 15 deg and drives about half
    as far. Hence the start test, and repeat it when the battery is low or the driver changes.
- Tests: 70 native (new: test_direct_forward_stop_back_stop, test_direct_drives_the_shell_as_built, the duty map),
  studio/tests/test_motor_start.py. The sims (flamy_sim.py, flamy_dc_sim.py) run the same law and duty map.
- On the robot, in this order:
  1. Motor power fixed. `python3 release.py flash 0.9.4` (USB). Roll back: `release.py flash 0.9.3`.
  2. Live > Motor start test, on the floor. Expect about 0.60; deadband_dc becomes about 0.56.
  3. Tune: max_speed_mm_s 500, max_accel_mm_s2 300, kp_speed 0.015, ki_speed 0.004 (the robot's saved values
     override the new defaults). Save.
  4. Arm, stand, then forward and back at half stick.
  5. Optional: `release.py flash 0.9.4 --env flamy_shell_esp32dev_pwm500`, start test again, compare.
- Still hardware: no speed sensing (speed and odometry stay "not measured"), the L298N, the weight at the axle,
  vbat not wired. Expect slow, soft forward / back (a few 100 mm/s), not a hoverboard.

## 2026-12-04 (22:10): MILESTONE: forward / back works (fw 0.9.4)

- Recording 20261204-220959 (fw 0.9.4, `flamy_shell_esp32dev` 20 kHz build, Wi-Fi 'Code_Zer.0', 77 s balancing,
  no fall). Darell: forward and back with the arrow keys works; the PS4 controller less well.
- Forward held at +0.35 m/s (5-17 s, 23-25 s, 70-73 s): mean duty +0.4 to +0.6 a second, body -5 to -17 deg
  (leaning back against the travel while it accelerates). Back at -0.35 m/s (18-21 s, 74-76 s): mean duty -0.4 to
  -0.7. The first build where the duty follows the command sign for seconds at a time (0.9.2: mean +0.19 / -0.08).
- Controller segments (56-58 s, 69-73 s) sent 0.19 and 0.34 m/s (analogue stick, below full) with gaps: weaker
  and shorter commands than the keys' steady 0.35.
- Robot settings at the time are stored in `firmware/releases/0.9.4/flamy_shell_esp32dev/manifest.json`
  ("milestone"): bal_kp 0.06, bal_ki 0.3, bal_kd 0.002, kp_speed 0.015, ki_speed 0.004, deadband_dc 0.56,
  max_speed 500, max_accel 300, pitch_trim 0. Git tag `flamy3-forward-back`.
- Next: standing stability (it rocks / "dances" while balancing); analysis in the next entry.

## 2026-12-04 (22:40): why it "dances" while standing (analysis only, nothing changed)

Recording 20261204-220959 (fw 0.9.4), standing with no command 27-56 s and 59-67 s:
- A steady 5.2 Hz oscillation: pitch -4.2 +-2.8 deg (peaks -9.7 / +1.1), pitch rate +-150 deg/s, 4.5-4.9
  cycles a second. Loop on time (5.0 ms median, 5.7 ms p99); Wi-Fi gaps do not matter (the loop is on the ESP32).
- The duty is almost a relay: |duty| 0.60-0.75 in 89 % of samples, under 0.55 in 10 %. Both wheels agree (98 %).
- Plant measured from the run: body tilt acceleration = -3450 deg/s2 per unit duty, about 20 ms behind the duty
  (correlation 0.86), and almost no gravity term (the weight is at the axle). The body is a double integrator of
  the motor reaction torque, not an inverted pendulum that falls by itself.
- Why that makes a limit cycle: 0.9.4 maps any command above 6 % to 0.56 + 0.44 x command (the motor start duty).
  The smallest correction the loop can make is a +-0.56 kick = about +-1900 deg/s2. Near upright the loop gain is
  about 10x the set gains (0.56 / 0.06 + 0.44); with the 20 ms motor lag plus the 25 ms rate filter the loop has no
  phase left at about 5 Hz, so it bangs between the two kicks. Square-wave estimate at 5.2 Hz: amplitude
  4/pi x 1900 / (2 pi 5.2)^2 = 2.3 deg up to 3.5 deg at 0.75 duty: what the run shows.
- Linear part alone (no start duty): bal_kp 0.06 x 3450 -> 2.3 Hz natural, bal_kd 0.002 -> damping 0.24 (low).
- Compared with earlier builds (same gains): deadband 0.20 (0.9.2, 173447, 181116; 0.1.0 on 17 Nov) rocked slowly,
  1.1-1.4 Hz, std 4-8 deg (the motors did nothing until the command passed 0.6). 0.9.4's 0.56 swapped that for a
  smaller, fast 5 Hz shake. Both are the same dead zone, seen from either side of it.
- Mean -4 deg with pitch_trim 0: with no gravity term any lean is an equilibrium; it sits where the speed
  regulation's target and the tilt integral leave it. Not a cause of the shaking.

Ways out, for the next step (to try on the fitted model first, then the robot; one at a time):
1. No code: the 500 Hz PWM build (`flamy_shell_esp32dev_pwm500`, already archived): a lower start duty shrinks the
   kick. Run the motor start test on both builds and compare.
2. Settings: under-compensate the start duty (deadband_dc 0.40-0.45) and more damping (bal_kd up, bal_kp down).
3. Firmware: fade the start duty in over a wider band (DEADBAND_RAMP 0.06 -> 0.15-0.25), a smoothed dead-zone
   inverse rather than a step; and/or a hold band (|error| < ~1.5 deg and slow: duty 0): with no gravity term the
   body stays where it is when the wheels stop.
4. Firmware: small corrections as short full kicks at a low rate (pulse the start duty) instead of a continuous
   duty that the motor cannot follow.
5. Hardware (the real cure, as in the evening entry): a DRV8833 / TB6612 driver instead of the L298N, wheel encoders,
   gear motors with less backlash, weight higher above the axle.

## 2026-12-05 (01:15): smoother standing: small commands as pulses (fw 0.9.5)

- Recording 20261205-004734 (fw 0.9.4, same settings as the 22:10 milestone): the same shake as 220959. Standing
  4-18 s: +-4 deg, +-130 deg/s, duty above 0.55 in 71-84 % of samples. Fell backwards at 48 s (-92 deg), disarmed.
- New in this read (fit of the body's tilt acceleration against the duty sent, both runs, 20-30 ms later):
  | duty | tilt acceleration |
  |---|---|
  | under 0.55 | about 0 |
  | 0.60 | -1000 to -1400 deg/s2 |
  | 0.65 to 0.9 | about -2000 deg/s2, the same at any of these |
  So above its start duty a motor gives about the same push whatever the duty: the actuator is a switch, not a
  dial. No setting of the duty map can make a small push.
- Model: the fitted plant (switch-like motor, 25-30 ms late, torque building over 10 ms, weight at the axle). With
  0.9.4's settings it shakes as the robot does (std 2.0-2.8 deg, 3-4 Hz, duty above the start 85-88 %), and with
  0.9.2's deadband 0.2 it rocks slowly and wide, as 0.9.2 did. Gain changes alone: best std 1.4 deg (bal_kp 0.03).
- Fix (0.9.5): a command under `dc_pulse_band` (new param 43; shell profile 0.25) is sent as whole pulses of 0.25
  (duty 0.67, above the start duty), as many per second as average to the command (sigma-delta at 200 Hz,
  `motor_math::PulseDuty`, per wheel, balance law only). Above the band nothing changes, so driving is the 0.9.4 law.
  With it bal_kp 0.04 (was 0.06, tuned against the kick). `dc_pulse_band` 0 = exactly 0.9.4.
- Model results, std while standing (ten plant variants: start duty 0.50-0.70, push 1200-3000 deg/s2, gravity
  -20..60, delays 20-30 ms, gyro noise): 0.9.4 0.8-3.6 deg (mean 2.2), 0.9.5 0.2-0.6 deg (mean 0.35); duty above
  the start 5-9 % of the time. A 200 deg/s shove: worst 25 deg -> 12 deg. Forward / back travel unchanged.
  Weak spot: if the real start duty were above 0.67 the pulses would not turn the wheels (then raise the band).
- Tests: test_pulse_duty, test_shell_stands_still_with_pulses (fitted plant: 0.9.4 std 2.05, 0.9.5 0.24 deg).
- On the robot: flashed over Wi-Fi 01:14 (espota, archived 0.9.5 firmware.bin), reports fw 0.9.5, dc_pulse_band
  0.25; bal_kp set 0.06 -> 0.04 and saved. Roll back: flash 0.9.4 and set bal_kp 0.06 (or dc_pulse_band 0 to
  turn the pulses off without flashing). Restart Studio to see the new param in Tune.
- To check: stand 20 s hands off (expect under +-1 deg, no buzz), push lightly, then forward / back with the keys.
  The motors will make a ticking sound at low command: that is the pulses.

## 2026-12-05 (23:00): Missions map: draw a path on a grid, the robot follows it; controller settings per robot

Studio only, no firmware change (the robot stays on 0.9.5).

**Path map** (Missions page, tab "Path map"; `studio/perceptx_studio/pathplan.py`, `web/js/components/mission_map.js`):
- A grid (10 / 25 / 50 cm) in the odometry frame. Click intersections to place waypoints, paint blocked squares; Studio
  plans the route from where the robot is (A* around the blocked squares, clearance = half the track + 3 cm).
- Every leg is "turn, then drive": the turn in degrees, the distance, and the wheel revolutions it takes:
  revolutions = distance / (pi x wheel diameter). Flamy 3: 100 mm wheel, one revolution = 314 mm, 1 m = 3.18 rev;
  a turn on the spot rolls each wheel angle x track / 2 (149 mm track: a 90 deg turn = 0.37 rev per wheel).
  The wheel diameter and track are the robot's live parameters (`wheel_diameter_mm`, `track_mm`), else robot.yaml.
- "Follow path" runs it as a mission, one step per leg, with the existing turn / drive loops of the Studio planner
  (0.2 m/s). The map, the Live odometry panel and the floor of the Live CAD view show the route and the line driven.
- Paths are saved per robot (`studio/data/workspaces/<id>/paths.json`).

**Distance** (strip under the map, message `odom`): trip distance, left / right wheel revolutions, the IMU's forward
acceleration, "Origin here", and a tape-measure calibration (test drive N m, enter what the tape says: a scale saved in
`odometry.json`, applied to the pose, the trip and the follower).

What is measured and what is not on this robot (TT motors, no encoders):
- Heading: measured (gyro). Turns in a path are closed on it.
- Distance and revolutions: NOT measured. They are the wheel speed the firmware commanded, integrated. A stalled or
  slipping wheel, or the motor dead zone, is not seen. The calibration scale corrects the average error on one floor
  at one battery level; it cannot correct a single bad run. Studio now draws this estimate (dashed on the Live
  odometry panel) instead of hiding it, because the path follower needs it; it is labelled as an estimate.
- IMU acceleration: shown as a cross-check only. Integrating it twice for distance drifts by metres within seconds on
  a balancing body (pitch couples gravity into the forward axis), so it is not used for distance.
- The way to always know "one revolution = this distance": wheel encoders (a slotted disc + optical or hall sensor
  per wheel, firmware INFO caps bit 0x04). Then revolutions are counted, distance = revolutions x 314 mm, and the
  IMU is used with them (gyro for heading, accelerometer to spot slip). Still the first hardware item in "Open".

Tested: planner / odometer unit tests and the server path with the kinematic fake sim; in the browser with the MuJoCo
sim of this robot (route around a blocked wall, followed leg by leg). NOT yet run on the real robot.

**Controller**: both sticks drive in every direction now (right stick up / down = forward / back, new action
"Forward / back 2"; left / right still turns). The controller's settings (buttons, inverts, dead zone, speed) are saved
with the robot on the Studio host (`controller.json` in its workspace) instead of only in the browser: the settings in
use for Flamy 3 were uploaded as Flamy 3's the first time the page loaded; the rover and the others start from the
defaults and keep their own.

## 2026-12-06 (01:10): forward / back lag measured from the recordings; map no longer walks while standing; turns; robot icon

Asked: review the logs; the map moves while the robot stands; the Missions robot looks like it drives tail first;
turns are not accurate; forward / back on the controller starts seconds late and runs past (turning does not).
No firmware change in this entry (still 0.9.5). Studio only.

**Measured** (recordings 2026-12-05 22:21 to 2026-12-06 00:29, fw 0.9.5, Wi-Fi round trip 150 to 340 ms; 42 forward /
back starts from standing, 19 turns). No encoders, so "wheels driving" below is the motor command (the reported
speed held above 150 mm/s for 0.25 s), not measured travel. Seconds after the first stick command reached Studio:

| | forward (27) | back (15) | turn (19, gyro) |
|---|---|---|---|
| firmware has the command | 0.18 | 0.16 | |
| command ramp at half | 0.81 | 0.77 | |
| wheels driving steadily / yaw rate at half of asked | 1.81 (worst 7.2; never in 9 holds) | 2.24 (worst 8.9; never in 4) | 0.40 (first 10 deg/s at 0.11) |

After release the firmware command needs 1.2 to 1.5 s to ramp to zero (worst 4.3 s).

**Why** (first two are certain from code + data, the rest is the reading of the traces):
1. `max_accel_mm_s2` = 300: 350 mm/s takes 1.17 s to ramp in and 1.17 s to ramp out. The ramp out is the "runs past
   where I let go" (about 0.2 m at full stick), not the time the button was held: nothing in the firmware counts that.
2. The link adds about 0.2 s each way.
3. Forward has no feedforward. A speed command only moves the lean target (`kp_speed` 0.015 deg per mm/s: 5 deg at full
   stick), and the body gets there through the pitch loop. Standing, the pitch already swings -6.6 to +4.2 deg (5th to
   95th percentile) with the motors pulsing at 0.34 / 0.67, so the request is the size of the standing wobble and the
   start depends on where in the wobble it lands (22:24:52 at 19 s: command arrives with the body 9.5 deg back and
   rolling back; upright after 2.6 s, driving steadily after about 7 s). Turning has feedforward (`k_yaw` 1.0) and a
   gyro loop: that is why it answers in 0.1 s.
4. The speed loop works on the commanded speed, not a measured one (swings +-120 mm/s standing), so it cannot see
   "not moving yet"; what is left is `ki_speed` 0.004, about 1.4 deg of lean per second at full stick.

**Proposed, not done** (needs the robot on the floor, one step at a time): raise `max_accel_mm_s2` live (a parameter,
no flash) and measure the same table again; then fw 0.9.6 with a forward feedforward (lean target and a start pulse
on a command step, fast ramp out); wheel encoders are what makes the speed loop real.

**Phantom travel.** Standing with no command the robot's own odometry (commanded duty integrated) walked 5 to 20 m a
minute in the worst files (79 m in 583 s of standing in 22:44:59); the map pose was 20 m from the origin when the
path missions ran. Studio's odometer now, for robots without wheel sensing: counts travel only while a drive is
commanded and only in the commanded direction, not while turning on the spot, and with no command only for a lurch
(low-passed speed over 300 mm/s). `odom.holding` says when it is ignoring motion (dashed ring on the map). A wheel
that stalls while a drive is commanded still counts: only encoders see that.

**Turns.** Path mission 00:31: "turn left 171" overshot by 23 deg and swung back (rate 1.2 rad/s, done the moment the
error dipped under 3 deg, then zero command; standing afterwards the heading wandered 40 deg in 25 s with nothing
holding it). Planner now: predicts the heading one link round trip ahead with the gyro rate, turns at 0.8 rad/s and
slows into the target, done = inside 3 deg for 0.3 s, gains limited by the link delay, holds the heading while
settling, and each leg steers at its waypoint instead of only keeping its first heading. Simulated with 0.05 / 0.2 /
0.35 s delay each way: 171 deg ends within 1.1 deg, no overshoot. Not yet run on the real robot.

**Icon.** Maps (Missions, Live odometry) draw the robot with an orange arrowhead on the front, wheels on the sides and
the grey parking tail trailing behind. The drive direction was already right; the old orange tick read as the tail.

Tests: `tests/test_mission_motion.py` (9), `tests/test_pathplan.py` (15).

## 2026-12-06 (03:00): fw 0.9.6 built: lean for take-off and stop (`k_accel_lean`). NOT flashed, robot was off

Darell: "proceed with step one to last" (the three steps proposed in the entry above). The robot was off the network
and not on USB all session, so nothing was changed on it. What was done, on the fitted model only:

- **The model reproduces the lag.** Shell plant of `test_controller.cpp` (lean authority 1.6 m/s2 per rad, motors
  dead below 0.60, pulses, 30 ms delay) with the robot's saved settings: really moving 1.53 s after the command, 10 cm
  after 1.82 s, 0.55 m of coasting after the stick is let go. Recorded on the robot: 1.8 s forward, 2.2 s back.
- **The limit is the body, not the link.** With the weight at the axle a lean of 12 deg accelerates the robot at about
  0.33 m/s2. 10 cm cannot be covered in under about 0.9 s by any law. "Instant" needs the weight higher (battery /
  phone up: authority 4 instead of 1.6 halves every number again) and encoders.
- **Step 1 (raise `max_accel_mm_s2`) dropped.** Alone it gives little (600: 1.26 s, 1200: 1.11 s), and together with
  the new term it throws the body 22 to 24 deg. It stays 300.
- **Step 2, fw 0.9.6.** New param 44 `k_accel_lean` (deg of lean per mm/s2 of commanded acceleration; shell profile
  0.02, every other robot 0 = off). The lean that the commanded acceleration needs goes on the target at once, forward
  while the command rises, back while it falls (low-passed 0.12 s), instead of waiting for the speed error. It acts
  on the lean target, not on the duty (the pre-0.9.4 duty feedforward was cancelled by the tilt integral), and it is
  zero at a steady command (the pre-0.9.4 command lean was not, and ran the robot past the command).
  Model, 0.9.5 -> 0.9.6: moving after 1.53 -> 0.77 s, 10 cm after 1.82 -> 1.15 s, coast after release 0.55 -> 0.14 m,
  worst tilt 6 -> 10 deg, standing identical. No fall for authority 1.2 to 2.5, start duty 0.60 and 0.65, delay 10 to
  40 ms, a 0.8 s tap, 500 mm/s. 0.03 is faster (0.50 s) but tilts 14 to 20 deg: try only after 0.02 is seen.
  The MuJoCo shell sim is no check here: on the direct law it falls when driven with the robot's saved settings on
  0.9.5 as well, which the robot does not.
- Native tests 74 pass (new: `test_direct_takeoff_and_stop_follow_the_command`,
  `test_direct_accel_lean_is_only_there_while_the_command_changes`). Archived: `firmware/releases/0.9.6/`.
- **Step 3, encoders: hardware.** The firmware already has the build switch (`DC_USE_ENCODERS`, pulse counters); it
  needs motors with encoders (or wheel sensors) wired to two free inputs each.
- **On the robot, in this order:** 1. `python3 release.py flash 0.9.6` (USB). 2. Stand 30 s: must look like 0.9.5.
  3. Forward at half stick, let go; then full stick; then back. 4. Record it and run the same table as in the entry
  above. Too violent or it falls: Tune > `k_accel_lean` 0 is 0.9.5 exactly, no flash needed; or
  `release.py flash 0.9.5`.

## Open

- Path map on the real robot: Missions > Distance > Test drive 1 m, measure with a tape, Apply; then a short path.
  Wheel encoders are what makes distance measured instead of estimated (see the 2026-12-05 23:00 entry).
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
