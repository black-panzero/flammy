# Rover bring-up

From a wired rover (`WIRING.md`) to driving with the phone. Do every step in Studio's Rover
workspace (Setup page); the progress is saved per robot.

Steps with a button run a **setup skill** on the robot (FWP1 SKILL ids 64-127, PROTOCOL.md "Setup
skills"): the robot must be disarmed, its LOG lines appear under the step, and it ends PASS or FAIL.
Steps with a **check** tick themselves when live telemetry from the real robot satisfies them
(e.g. the battery step: `vbat_mv > 7000`). Everything also works against the sim
(`python3 -m perceptx_studio --sim --robot rover`): there the checks show their result but do not
tick real-robot steps.

| step | action | check |
|---|---|---|
| Flash firmware | `firmware.upload` | `link == 'real' and state != 'boot'` |
| Charge the 2S pack | - | `vbat_mv > 7000 and 'low_batt' not in faults` |
| Calibrate the IMU | `mode.calibrate_imu` | - |
| Check the IMU | `skill.imu_check` (64) | `imu_check.pass` |
| Drive channel directions | `skill.channel_test` (65, wheels lifted) | by eye |
| Bogies swing freely | `skill.suspension_check` (66) | by hand on hardware |

## 1. Flash firmware

The firmware lives in `robots/rover/firmware` (PlatformIO env `rover_esp32s3`, ESP32-S3-DevKitC-1 N16R8).
It is built on the shared core in `firmware/common/lib` (`fwp1`, `params_core`, `safety_core`, `links`,
`battery`, `status_led`, `imu_mpu6050`, `board_pins_common`), pulled in with
`lib_extra_dirs = ../../../firmware/common/lib`. The rover-specific code is `lib/rover_core` (param table
ids 32-37, skid-steer mixer, supervisor) and `src/` (TB6612 driver, 200 Hz control task, comms hooks).

```
cd robots/rover/firmware
pio run -e rover_esp32s3 -t upload     # USB-C port marked UART
pio device monitor                     # 115200: text log until a binary (COBS) client connects
test/native_run.sh                     # host tests, plain g++ (or: pio test -e native)
```

Studio's Setup action `firmware.upload` runs the same upload. After boot the log shows
`Rover-XXXX fw rover-0.1.0 board ESP32-S3, 8 TB6612 channels`, then `MPU-6050 ok`. The rover
advertises BLE `Rover-XXXX`, joins the Wi-Fi stored with WIFI_SET (else soft-AP `Rover-XXXX`, password
`rover1234`, 192.168.4.1) and answers on UDP 4210 / `rover.local`. INFO reports board 2 (S3),
motor 3 (dc_multi), no encoders.

What the firmware does (a port of `robots/rover/sim/rover_sim.py`, same constants):

- **States**: IDLE -> (ARM) -> ACTIVE. MODE 2 = WHEELS_TEST (rover on a stand). |pitch| or |roll| above
  `fall_angle_deg` -> FALLEN (motors off); armed and upright (< half the fall angle) for 1 s -> ACTIVE again.
  ESTOP from any source latches until ARM(1). The owner going silent for `cmd_timeout_ms` zeroes the
  setpoint. Low battery (6.6 V for 2 s) halves speed and turn rate and blocks ARM.
- **Drive**: setpoint ramp at `max_accel_mm_s2`, then skid steer
  `dv = (w x turn_slip_gain + 1.5 e + 3.0 int e) x track/2` with the gyro yaw-rate error e (holds the
  heading when w = 0), side duty `0.99 v_side / v_noload(vbat) + 0.02` friction feed-forward. All 4
  channels of a side share one duty; the right side is inverted in firmware (`ROVER_CH_INVERT`, default
  `0xF0`). Not driving = short brake (IN1 = IN2 = 1, STBY high), so the rover holds on slopes. A control
  loop stall > 50 ms drops STBY.
- **Telemetry** at 50 Hz: STATE (pitch/roll from the tilt filter, `v_left`/`v_right` = side speeds of the
  ramped command, gyro heading odometry, battery), IMU, ACTUATORS (side duties). No JOINTS: the hardware
  has no bogie encoders.
- STAND -> ACK 1 (no kickstand). SKILL: setup skills 64 imu_check, 65 channel_test (ACK 0 while
  IDLE), 66 suspension_check (ACK 1 + a LOG: a manual check on hardware); other ids ACK 4.

## 2. Charge the battery

The step ticks itself once the robot reports more than 7.0 V (2S, `vbat_mv > 7000`) with no LOW_BATT
fault. Below 6.6 V the firmware halves speed and turn rate.

## 2b. Calibrate and check the IMU

Put the rover on flat ground, hands off, and run **Calibrate IMU** (Setup action `mode.calibrate_imu`).
Pitch and roll must read 0 +- 1 deg afterwards. Tilt the nose down: pitch goes **positive** (FWP1 sign).

Then run **Check the IMU** (`skill.imu_check`): 1 s still, one line
`imu pitch_deg=... roll_deg=... gyro_bias_x/y/z=... noise_dps=... accel_g=... ok|FAIL`. PASS when the
gyro reads still (|bias| < 1 deg/s per axis, noise < 0.5 deg/s) and |a| is 1 +- 0.1 g. A FAIL after a
calibration means the rover moved or the MPU-6050 is loose: calibrate again.

## 3. Check each drive channel direction

Rover on a stand, wheels free (Studio asks you to confirm that), disarmed: run **Drive channel test**
(`skill.channel_test`, arg = duty % (default 40)). Each of the 8 channels, in pin order
lff lfr lrf lrr rff rfr rrf rrr, turns **forward for 0.4 s, then back for 0.4 s**, one LOG line each
(`ch 1 name=lff side=left ... ok`). There are no encoders, so watch: each dual-wheel carrier in turn
must spin forward first. The sim measures it (`dir=fwd_back`, `FAIL - reversed` / `stalled`).

Then confirm under drive: arm and drive forward slowly (0.1 m/s) from the Live page:

- all 16 wheels turn forward (8 channels x 2 motors);
- a wheel turning backwards: swap that channel's two motor leads (or fix the polarity of one motor
  in the pair);
- a pair not turning: check the channel's IN pins (table in `WIRING.md`) and `STBY` (GPIO 10).
- a whole channel turning backwards with correct motor leads: flip its bit in `ROVER_CH_INVERT`
  (`src/rover_config.h`, or `-DROVER_CH_INVERT=0x..` in `platformio.ini`; bit order lff lfr lrf lrr rff rfr rrf rrr).

Then turn in place: the left side goes back, the right side forward for + w (counter-clockwise).

## 4. Check the bogies swing freely

In the sim, **Suspension check** (`skill.suspension_check`) drives over the 60 mm step lane and logs
each joint's swing (`joint left_front_bogie swing_deg=... ok`); PASS when all 4 bogies swung > 4 deg.
On the robot it answers with a LOG explaining it is a manual check, then do it by hand:

Battery off. Lift each corner by hand: every bogie (+-35 deg) and every pair beam (+-32 deg) must swing
back by gravity, with no lead pulling. The Live page shows the joint angles in the sim only (the
hardware has no suspension encoders).

## 5. First drive

On the floor, arm and drive at 0.1-0.2 m/s. Defaults: `max_speed_mm_s` 350, `max_turn_mrad_s` 700,
`turn_slip_gain` 1.6 (Tune page). Turning in place tops out near 0.7 rad/s with mu = 1; that is
physics, see `robots/rover/README.md`.

## 6. Mount the iPhone on the mast and pair

Phone portrait in the cradle, rear camera forward. Open the Perceptx app, pair (BLE) or join the
same Wi-Fi; Studio shows `transport: via_phone` when the phone owns the robot.

## Safety

- E-stop (Studio top bar, Space) latches until you ARM again.
- The rover stops after `cmd_timeout_ms` (500 ms) without commands and if |pitch| or |roll| exceeds
  `fall_angle_deg` (50 deg).
