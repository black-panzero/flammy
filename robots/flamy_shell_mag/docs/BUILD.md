# Flamy 3 · MagSafe: build and bring-up

Nothing here has been built yet. Treat every fit as a first guess and stop at the first step that does not go
together. Full design notes: `robots/flamy_dc/docs/BODY_SHELL.md`.

## 1. Fit gauge first

Print `robots/flamy_dc/cad/body/print/shaft_fit_gauge.stl`. It has five double-D bores from loose (1 notch) to
tight (5 notches). Pick the tightest one that goes onto a TT shaft by hand, then rebuild with that value:

    FLAMY_BORE_FIT=<value> freecadcmd robots/flamy_dc/cad/body/build_body.py

## 2. Print

PETG unless noted, from `robots/flamy_dc/cad/body/print/`: `shell_front`, `shell_rear`, `visor`, `shelf_low`,
`shelf_high`, `battery_cradle`, 2 x `wheel`, 2 x `tyre` (TPU), 2 x `cap`, `tail_leg` (solid, 100 % infill),
`tail_foot` (TPU), `neck_turret`, `neck_mast`, `neck_stalk`, `neck_hood`, and the tilt block, mount and holder
from the Flamy 1 CAD. Every part is already turned to its print orientation. Measure your boards first
(section 4) and rebuild if they differ from the table.

## 3. Assemble (no glue, no screws on the front)

1. Front half: press 4 M3 nuts into their slots from the inside.
2. Rear half: screw the tail servo (DS3218MG) to its two ribs with 4 screws, spline towards the centre slot.
3. Lay both TT motors in the rear half: gearbox against the side wall, shaft through the wall, collar and nub in
   their half-round notches.
4. Drop the battery cradle and holder onto the floor. Slide `shelf_low` (IMU, buck) and `shelf_high` (ESP32 pins
   up with USB to the rear, motor driver) into their rails. Clip each board into its cradle.
5. Wire (section 4), close the front half over it and drive 4 x M3 x 20 in from the BACK.
6. Pan servo: drop it into the roof opening from above, one M2 screw through each tab into the roof ribs.
7. Tail: with the servo at its 0 position, screw the horn to the leg hub (4 x M2), push the leg onto the spline
   through the back slot so it lies flush in its channel pointing up, fit the horn screw and the foot.
8. Wheels: push each wheel onto its shaft, one M2.3 x 8 self-tapper into the shaft end, press the cap in,
   stretch the tyre band into the rim.
9. Neck: screw the mast to the turret from below (2 x M3), slide `neck_stalk` over the mast, press the turret
   onto the pan servo horn and fit the horn screw from above. Fit the tilt servo and block, then push
   `neck_hood` on from behind until both beads click.

## 4. Wiring

Pins are in `robot.yaml` under `firmware.boards`. DRV8833: IN1/IN2 per motor plus the enable pin. MPU-6050 on
I2C, x forward, z up. Tail servo on the `stand` pin, neck servos on `neck_pan` / `neck_tilt`. Battery voltage
through the 30 k / 10 k divider. The 5 V buck feeds the ESP32 and the two neck servos. The tail servo needs its
own 6 V regulator rated 4 A or more: it stalls at about 2.5 A, which a 3 A buck shared with the ESP32 cannot give.

Board sizes the cradles are cut for: ESP32-S3-DevKitC-1 62.74 x 25.4 mm, DRV8833 module 18.5 x 16.0, GY-521
21.0 x 16.0, LM2596 module 43.2 x 21.0. Clones differ; override with `FLAMY_MCU`, `FLAMY_DRIVER`, `FLAMY_BUCK`
or `FLAMY_BOARD_<NAME>=length,width` and reprint the shelf. The 6 V regulator has no cradle yet.

## 5. Firmware and first balance

1. Flash from the Firmware page (`flamy_shell_mag_esp32s3` or `flamy_shell_mag_esp32dev`).
2. Calibrate the IMU with the robot still. Run the wheels test with the robot lifted; fix `invert_left` /
   `invert_right` if a wheel turns backwards.
3. Tail check, robot lifted: STAND deploy swings the leg back and down, stow lays it flush in the slot. Adjust
   `stand_trim_deg` until it is flush.
4. Lay the robot on its back and arm it, hand ready. The tail pushes it up and the wheels take over near upright.
   Disarm: the tail comes out and the robot leans back onto it (30 deg with `stand_rest_deg` 60).
5. If it creeps while standing, adjust `pitch_trim_deg` (default -2.0).

Face down it cannot get up: the tail only reaches behind, and the wheels have a fifth of the torque needed.

## 6. Phone

Print `mag_back`, `mag_face`, `mag_ledge`. Press the magnet ring into `mag_face` with the clocking magnet in its tab, screw the back plate on (4 x M2), fit the ledge (2 x M2 in slots) so the phone rests on it. Bare phone or a MagSafe cover only. Check on your phone that the ring is centred where the puck expects it before relying on it.

## Not verified

Everything is simulated only. In the simulator the robot stands up from its tail, from flat on its back, and
after a shove that threw it over the tail; it does not get up from its face. A hard shove falls faster than the
tail can swing out, so the catch only works for slow falls. See `robots/flamy_dc/docs/BODY_SHELL.md` section 8.
