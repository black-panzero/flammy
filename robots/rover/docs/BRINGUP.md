# Rover bring-up

From a wired rover (`WIRING.md`) to driving with the phone. Do every step in Studio's Rover
workspace (Setup page); the progress is saved per robot.

## 1. Flash firmware

The rover firmware (PlatformIO env `rover_esp32s3`) is planned for phase W3. Until then, practise every
step against the sim: start Studio with `python3 -m perceptx_studio --sim --robot rover`.

## 2. Calibrate the IMU

Put the rover on flat ground, hands off, and run **Calibrate IMU** (Setup action `mode.calibrate_imu`).
Pitch and roll must read 0 +- 1 deg afterwards. Tilt the nose down: pitch goes **positive** (FWP1 sign).

## 3. Check each drive channel direction

Rover on a stand, wheels free. Arm, then drive forward slowly (0.1 m/s) from the Live page:

- all 16 wheels turn forward (8 channels x 2 motors);
- a wheel turning backwards: swap that channel's two motor leads (or fix the polarity of one motor
  in the pair);
- a pair not turning: check the channel's IN pins (table in `WIRING.md`) and `STBY` (GPIO 10).

Then turn in place: the left side goes back, the right side forward for + w (counter-clockwise).

## 4. Check the bogies swing freely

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
