# Flamy 3 · MagSafe: build and bring-up

Nothing here has been built yet. Treat every fit as a first guess and stop at the first step that does not go
together. Full design notes: `robots/flamy_dc/docs/BODY_SHELL.md`.

## 1. Fit gauge first

Print `robots/flamy_dc/cad/body/print/shaft_fit_gauge.stl`. It has five double-D bores from loose (1 notch) to
tight (5 notches). Pick the tightest one that goes onto a TT shaft by hand, then rebuild with that value:

    FLAMY_BORE_FIT=<value> freecadcmd robots/flamy_dc/cad/body/build_body.py

## 2. Print

PETG unless noted, from `robots/flamy_dc/cad/body/print/`: `shell_front`, `shell_rear`, `visor`, `shelf_low`,
`shelf_high`, `battery_cradle`, 2 x `wheel`, 2 x `tyre` (TPU), 2 x `cap`, `tail_leg`, `tail_foot` (TPU),
`neck_collar`, `neck_stalk`, `neck_hood`, and the head parts from the Flamy 1 CAD. Every part is already turned
to its print orientation. Measure your boards first (section 4) and rebuild if they differ from the table.

## 3. Assemble (no glue)

1. Rear half: press 4 M3 nuts into their slots. Screw the tail MG90S to its two posts, spline out of the back.
2. Lay both TT motors in the rear half: gearbox against the side wall, shaft through the wall, collar and nub in
   their half-round notches.
3. Drop the battery cradle and holder onto the floor. Slide `shelf_low` (IMU, buck) and `shelf_high` (ESP32 pins
   up with USB to the rear, motor driver) into their rails. Clip each board into its cradle.
4. Wire (section 4), then close the front half over it and drive 4 x M3 x 20 in from the front.
5. Wheels: push each wheel onto its shaft, one M2.3 x 8 self-tapper into the shaft end, press the cap in,
   stretch the tyre band into the rim.
6. Neck: slide `neck_stalk` onto the mast from below, screw the mast to the turntable, fit the tilt servo, then
   push `neck_hood` on from behind until both beads click. Screw the neck base to the roof (4 x M3), snap the
   collar on.
7. Tail: with the servo at its 0 position, push `tail_leg` onto the spline pointing straight up, fit the foot.

## 4. Wiring

Pins are in `robot.yaml` under `firmware.boards`. DRV8833: IN1/IN2 per motor plus the enable pin. MPU-6050 on
I2C, x forward, z up. Tail servo on the `stand` pin, neck servos on `neck_pan` / `neck_tilt`. Battery voltage
through the 30 k / 10 k divider. The buck feeds the ESP32 and all three servos at 5 V.

Board sizes the cradles are cut for: ESP32-S3-DevKitC-1 62.74 x 25.4 mm, DRV8833 module 18.5 x 16.0, GY-521
21.0 x 16.0, LM2596 module 43.2 x 21.0. Clones differ; override with `FLAMY_MCU`, `FLAMY_DRIVER`, `FLAMY_BUCK`
or `FLAMY_BOARD_<NAME>=length,width` and reprint the shelf.

## 5. Firmware and first balance

1. Flash from the Firmware page (`flamy_shell_mag_esp32s3` or `flamy_shell_mag_esp32dev`).
2. Calibrate the IMU with the robot still. Run the wheels test with the robot lifted; fix `invert_left` /
   `invert_right` if a wheel turns backwards.
3. Tail check, robot lifted: STAND deploy must swing the leg straight down, stow straight up. Adjust
   `stand_trim_deg`; if the servo cannot reach both ends, it is not a 180 deg servo.
4. Stand the robot on the floor leaning back on its tail and arm it, hand ready. It should stand up and stow
   the tail. Disarm: the tail comes down and the robot leans back onto it.
5. If it creeps while standing, adjust `pitch_trim_deg` (default -1.4).

A fallen robot does not get up by itself: the tail cannot lift it. Pick it up, lean it on the tail, arm again.

## 6. Phone

Print `mag_back`, `mag_face`, `mag_ledge`. Press the magnet ring into `mag_face` with the clocking magnet in its tab, screw the back plate on (4 x M2), fit the ledge (2 x M2 in slots) so the phone rests on it. Bare phone or a MagSafe cover only. Check on your phone that the ring is centred where the puck expects it before relying on it.

## Not verified

Parking and stand-up work in the simulator (28 of 28 runs) but have not been tried on hardware. Parked, a firm
push on the head tips the robot forward off its tail. See `robots/flamy_dc/docs/BODY_SHELL.md` section 8.
