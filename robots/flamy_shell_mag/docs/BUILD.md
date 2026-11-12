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
21.0 x 16.0, LM2596 module 43.2 x 21.0 (two: 5 V and 6 V), 2S protection board 36 x 8. Clones differ; override with `FLAMY_MCU`, `FLAMY_DRIVER`, `FLAMY_BUCK`, `FLAMY_SERVO_REG`, `FLAMY_BMS`
or `FLAMY_BOARD_<NAME>=length,width` and reprint the shelf.

## Inside the body: what sits where

Measured on the CAD model (`Flamy1_Body_lock.FCStd`); positions are from the axle, x forward, y left, z up.

| item | where | space it has | tightest gap |
|---|---|---|---|
| Battery, 2 x 18650 holder 77 x 41 x 21 mm | on the floor between the motors, z -26 to -5 | bay 77.6 mm between the motor fins, 53 mm front to back | 0.3 mm each end to the fins: measure your holder, some are 78 mm |
| Battery protection board (2S, 36 x 8 mm) | pocket on the cradle floor in front of the pack | 36 x 8 mm pocket | a 47 x 16 mm board does not fit there |
| MPU-6050 (GY-521, 21 x 16 mm) | low shelf, centred on the axle line, 9 mm above the axle | cradle 21.6 x 16.6 mm | 6.6 mm to the 5 V buck, 11 mm to the tail servo |
| 5 V buck (LM2596, 43.2 x 21 mm) | low shelf, front | cradle, pot and inductor facing up | 4 mm to the front wall |
| Tail servo (DS3218, 40 x 20 x 38 mm) | rear left, behind the left motor, z 1 to 55 | two ribs, 4 screws | 1.0 mm to the low shelf, 1.5 mm under the high shelf |
| ESP32-S3 (62.7 x 25.4 mm), pins up | high shelf, left, USB at the rear wall | 25 mm above the PCB to the roof | 6.5 mm to the pan servo |
| 6 V regulator for the tail servo (LM2596, 43.2 x 21 mm) | high shelf, centre right | cradle | 3.1 mm to the motor driver, 4.5 mm to the switch |
| Motor driver (DRV8833, 18.5 x 16 mm) | high shelf, front right corner | cradle | 2.1 mm to the front wall |
| Power switch, USB opening, charge jack | rear panel | USB opening 25 x 8 mm, sized for the plug's moulded body | |

Changes from the recheck:

- **Larger packs.** A 3 x 18650 holder (61.5 mm wide) no longer fits: the tail sweeps behind the cradle and leaves
  53 mm. It would also give 12.6 V, above the DRV8833's 10.8 V limit. The upgrade that fits is 2 x 21700
  (`FLAMY_BATTERY=2s21700`, same voltage, about 60 % more capacity). The build now stops with a message if a pack
  does not fit.
- **Tail servo raised 4 mm** so the 24.5 mm tall 21700 holder clears its mounting ribs.
- **High shelf lowered 4 mm** (3 mm over the motor cans): jumper-wire plugs on the ESP32 pins have 18 mm above the pin tips to the roof
  instead of 14 mm. Right-angle plugs are still the safer choice.
- **USB opening enlarged** from 4.7 to 8 mm tall. Before, only the plug's metal tip passed the wall and it would not
  have seated.
- **6 V regulator and protection board** each have a place now. Neither had one.
- **Charging.** The rear jack feeds the pack through the protection board. A 2S pack needs an 8.4 V constant-current,
  constant-voltage charger; a plain 9 V supply must not be used.
- **IMU orientation.** If your GY-521 has its pins soldered downwards, mount it pins up and set `FLAMY_IMU_ORIENT`
  for the flipped axes; the cradle holds the bare board 2.5 mm above the shelf.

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
