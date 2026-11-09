# Crab bring-up

From a wired crab (`WIRING.md`) to walking with the phone. Do every step in Studio's Crab workspace
(Setup page); progress is saved per robot.

## 1. Flash firmware

The crab firmware (PlatformIO env `crab_esp32s3`) is planned for phase W3. Until then, practise every
step against the sim: `python3 -m perceptx_studio --sim --robot crab`.

## 2. Zero all 18 servos (legs straight)

Robot on a stand, belly supported, legs hanging free. With torque on and every joint commanded to 0,
each leg must be **stretched flat and straight** (coxa radial, femur and tibia in line, horizontal).
Re-seat a horn by one spline if a joint is off by more than a few degrees; finer offsets go in the
firmware offset table. Check signs: femur + lifts the thigh, tibia + folds the shank down, coxa + is CCW
seen from above. The Live page's leg diagram shows the same angles.

## 3. Calibrate the IMU

On flat ground, hands off: **Calibrate IMU** (Setup action `mode.calibrate_imu`). Pitch and roll read
0 +- 1 deg afterwards.

## 4. First stand-up (supported)

Keep a hand under the body. ARM: the crab stands from sitting (62 mm) to 110 mm (`body_height_mm`) in
about 3 s (state ARMED_WAIT -> ACTIVE). DISARM sits it down and turns the torque off. E-stop latches
with torque off (the body drops onto the belly pod).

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
