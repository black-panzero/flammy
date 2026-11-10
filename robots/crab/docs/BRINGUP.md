# Crab bring-up

From a wired crab (`WIRING.md`) to walking with the phone. Do every step in Studio's Crab workspace
(Setup page); progress is saved per robot.

Steps with a button run a **setup skill** on the robot (FWP1 SKILL ids 64-127, PROTOCOL.md "Setup
skills"): the crab must be disarmed, its LOG lines appear under the step and it ends PASS or FAIL.
Steps with a **check** tick themselves when live telemetry from the real robot satisfies them. In the sim
(`python3 -m perceptx_studio --sim --robot crab`) the checks show their result but do not tick
real-robot steps.

| step | action | check |
|---|---|---|
| Flash firmware | `firmware.upload` | `link == 'real' and state != 'boot'` |
| Charge the 3S pack | - | `vbat_mv > 11000 and 'low_batt' not in faults` |
| Scan the servo bus | `skill.servo_scan` (65) | `servo_scan.pass` |
| Zero all 18 servos | `skill.zero_pose` (66, robot lifted) | by eye |
| Calibrate the IMU | `mode.calibrate_imu` | - |
| Check the IMU | `skill.imu_check` (64) | `imu_check.pass` |
| First stand-up | `skill.stand_test` (67) | `stand_test.pass` |

## 1. Flash firmware

Setup action `firmware.upload`, or by hand from `robots/crab/firmware`:
`pio run -e crab_esp32s3 -t upload` then `pio device monitor` (115200, the "UART" USB-C port). The
boot log lists the MPU-6050, the servo bus (`18/18 STS3215 answered`) and the device name `Crab-XXXX`
(BLE, soft-AP `Crab-XXXX` / `crab1234`, mDNS `crab.local`, UDP 4210). Host tests:
`pio test -e native` or `test/native_run.sh`. Every step can also be practised against the sim:
`python3 -m perceptx_studio --sim --robot crab`.

## 1b. Charge the battery, scan the servo bus

The battery step ticks itself above 11.0 V (3S). Then **Scan the servo bus** (`skill.servo_scan`) pings
ids 1-18 one by one and logs one line per servo:
`servo 7 id=7 joint=leg2_coxa pos=2048 deg=+0.0 volt=12.1 temp=31 err=0 ok`. A missing id
(`FAIL - no answer`) means a wrong ID or a loose bus lead; voltage outside 9-13 V or temperature
from 60 C fail too. PASS = all 18 answer within limits.

## 2. Zero all 18 servos (legs straight)

Robot on a stand, belly supported, legs hanging free (Studio asks you to confirm), then **Zero pose**
(`skill.zero_pose`, arg = hold seconds, default 60): torque on, every joint to 0 over 1.5 s, a line
`zero_pose joints=18 max_err_deg=... ok`, PASS, and the pose is held until the time runs out or you press
Stop (SKILL stop), then the servos go limp. With torque on and every joint commanded to 0,
each leg must be **stretched flat and straight** (coxa radial, femur and tibia in line, horizontal).
Re-seat a horn by one spline if a joint is off by more than a few degrees; finer offsets go in the
firmware offset table (`CRAB_SERVO_OFFSETS` in `firmware/src/crab_config.h`, steps of 0.088 deg, manifest
joint order), or use the Feetech FD tool's middle-position calibration (register 40 = 128) with the leg
held straight. Check signs: femur + lifts the thigh, tibia + folds the shank down, coxa + is CCW seen
from above; flip a joint type with `CRAB_DIR_COXA` / `CRAB_DIR_FEMUR` / `CRAB_DIR_TIBIA` = -1. While
disarmed the servos are limp and the JOINTS telemetry (20 Hz) shows the measured angles, so you can
move each leg by hand and watch the Live page's leg diagram follow.

## 3. Calibrate and check the IMU

On flat ground, hands off: **Calibrate IMU** (Setup action `mode.calibrate_imu`). Pitch and roll read
0 +- 1 deg afterwards. The firmware averages the gyro over the 2 s window (servos limp, ARM refused)
and stores the bias in NVS; if the robot moved, fault IMU stays set and ARM is refused until a clean run.
Then **Check the IMU** (`skill.imu_check`): 1 s still; PASS when |gyro bias| < 1 deg/s per axis and the
noise < 0.5 deg/s.

## 4. First stand-up (supported)

Keep a hand under the body. **Stand test** (`skill.stand_test`) runs the stand-up below while disarmed,
holds 3 s, sits down and goes limp; PASS when it stayed level (< 10 deg) and the IK stayed reachable
(`stand max_tilt_deg=... ok`). Then the same by hand: ARM: the crab moves its feet onto the sitting circle (0.8 s), then stands
from sitting (62 mm) to 110 mm (`body_height_mm`) in 1.6 s (state ARMED_WAIT -> ACTIVE). DISARM
finishes the current steps, sits down (1.4 s) and turns the torque off. E-stop latches with torque off
(the body drops onto the belly pod). A servo that stops answering for 1 s or reports > 70 C sets fault
MOTOR and the crab sits down; if the control loop stalls for 100 ms the comms task cuts the torque.

Then walk slowly from the Live page: forward 0.05 m/s, then crab-walk sideways (`vy`), then turn.
Defaults (Tune page): gait 0 tripod, `step_height_mm` 35, `stride_mm` 60, `cycle_s` 0.9. The
`gait_search` job (Simulate & Train) tunes these in the sim.

## 5. Mount the iPhone cradle and pair

Phone landscape in the cradle, rear camera forward, screen to the rear, tilt 15 deg. Open the Perceptx
app and pair (BLE) or join the same Wi-Fi; Studio shows `transport: via_phone` when the phone owns the
robot.

## Safety

- FALLEN above 45 deg tilt (torque off); re-stands once upright for 1 s while armed.
- Stops after `cmd_timeout_ms` (500 ms) without commands.
