# Flamy 3 · MagSafe: build and bring-up

Nothing here has been built yet. Treat every fit as a first guess and stop at the first step that does not go
together. Full design notes: `robots/flamy_dc/docs/BODY_SHELL.md`.

## 1. Fit gauge first

Print `robots/flamy_dc/cad/body/print/shaft_fit_gauge.stl`. It has five double-D bores from loose (1 notch) to
tight (5 notches). Pick the tightest one that goes onto a TT shaft by hand, then rebuild with that value:

    FLAMY_BORE_FIT=<value> freecadcmd robots/flamy_dc/cad/body/build_body.py

## 2. Print

PETG unless noted, from `robots/flamy_dc/cad/body/print/`: `shell_front`, `shell_rear`, `visor`, `shelf_low`,
`shelf_high`, `battery_cradle`, 2 x `wheel`, 2 x `tyre` (TPU), 2 x `cap`, `tail_leg` and `tail_mount` (solid,
100 % infill), `tail_foot` (TPU), `neck_turret`, `neck_mast`, `neck_stalk`, `neck_hood`, and the tilt block, mount and holder
from the Flamy 1 CAD. Every part is already turned to its print orientation. Measure your boards first
(section 4) and rebuild if they differ from the table.

To buy: 3 x MG90S micro servo (pan, tilt, tail; each bag has the single-arm horn and the screws used here),
2 x TT gear motor 1:48, ESP32-S3-DevKitC-1, DRV8833 module, GY-521, one LM2596 buck module set to 5.0 V, a 470 to
1000 uF 10 V capacitor for the servo supply, 2 x 18650 with holder and a 2S protection board, KCD1 rocker switch,
5.5 x 2.1 mm jack, 4 x M3 x 20 with nuts, 2 x M3 for the mast, 2 x M2.3 x 8 self-tapping for the wheels, and for
the tail 2 x M2 x 8 and 2 x M2 x 10 self-tapping plus one M2.5 x 8 for the horn if the bag screw is too short.
The standard-size tail servo (DS3218MG) and its 6 V regulator are no longer used.

## 3. Assemble (no glue, no screws on the front)

1. Front half: press 4 M3 nuts into their slots from the inside.
2. Tail servo (MG90S), on the bench: pass the servo body through the C-shaped `tail_mount` from the flat side
   so the tabs lie on the mount's arms and the two ears point away from the output shaft (the mount is symmetric,
   it goes on either way up), and drive 2 x M2 x 8 self-tapping screws through the tab holes into the arms. Then set the mount into the rear half, left of the centre slot, spline
   towards the slot and the servo's long side up: its two ears sit on the two bosses. Drive 2 x M2 x 10
   self-tapping screws through the ears from the front. Lead the cable up beside the left motor.
3. Lay both TT motors in the rear half: gearbox against the side wall, shaft through the wall, collar and nub in
   their half-round notches.
4. Drop the battery cradle and holder onto the floor. Slide `shelf_low` (IMU, buck) and `shelf_high` (ESP32 pins
   up with USB to the rear, motor driver) into their rails. Clip each board into its cradle.
5. Wire (section 4), close the front half over it and drive 4 x M3 x 20 in from the BACK.
6. Pan servo: drop it into the roof opening from above, one M2 screw through each tab into the roof ribs.
7. Tail leg (do this after flashing, section 5 step 3, so the servo is at a known angle): press the servo's
   single-arm horn into the recess of `tail_leg`, arm pointing up the leg. Slip the TPU foot on. Pass the leg
   through the back slot and push the horn onto the spline, then fit the horn screw from the right-hand side of
   the leg (through the open body, or through the slot with the leg swung out).
8. Wheels: push each wheel onto its shaft, one M2.3 x 8 self-tapper into the shaft end, press the cap in,
   stretch the tyre band into the rim.
9. Neck: screw the mast to the turret from below (2 x M3), slide `neck_stalk` over the mast, press the turret
   onto the pan servo horn and fit the horn screw from above. Fit the tilt servo and block, then push
   `neck_hood` on from behind until both beads click.

## 4. Wiring

Pins are in `robot.yaml` under `firmware.boards`. DRV8833: IN1/IN2 per motor plus the enable pin. MPU-6050 on
I2C, x forward, z up. Tail servo on the `stand` pin, neck servos on `neck_pan` / `neck_tilt`. Battery voltage
through the 30 k / 10 k divider. One 5 V buck feeds the ESP32 and all three MG90S; there is no 6 V regulator any
more. Take the servo supply straight from the buck output (not through the ESP32's 5 V pin) and put a 470 to
1000 uF capacitor across it. Budget: ESP32 up to 0.5 A, each MG90S about 0.7 A stalled, so 2.6 A worst case
against the LM2596's 3 A. The tail servo's cable runs up beside the left motor can and through the left
motor-lead opening of the high shelf to the ESP32 (about 110 mm of its 150 mm).

Board sizes the cradles are cut for: ESP32-S3-DevKitC-1 62.74 x 25.4 mm, DRV8833 module 18.5 x 16.0, GY-521
21.0 x 16.0, LM2596 module 43.2 x 21.0, 2S protection board 36 x 8. Clones differ; override with `FLAMY_MCU`, `FLAMY_DRIVER`, `FLAMY_BUCK`, `FLAMY_BMS`
or `FLAMY_BOARD_<NAME>=length,width` and reprint the shelf.

## Inside the body: what sits where

Measured on the CAD model (`Flamy1_Body_lock.FCStd`); positions are from the axle, x forward, y left, z up.

| item | where | space it has | tightest gap |
|---|---|---|---|
| Battery, 2 x 18650 holder 77 x 41 x 21 mm | on the floor between the motors, z -26 to -5 | bay 77.6 mm between the motor fins, 53 mm front to back | 0.3 mm each end to the fins: measure your holder, some are 78 mm |
| Battery protection board (2S, 36 x 8 mm) | pocket on the cradle floor in front of the pack | 36 x 8 mm pocket | a 47 x 16 mm board does not fit there |
| MPU-6050 (GY-521, 21 x 16 mm) | low shelf, centred on the axle line, 9 mm above the axle | cradle 21.6 x 16.6 mm | 6.6 mm to the 5 V buck, 17 mm to the lowered tail leg |
| 5 V buck (LM2596, 43.2 x 21 mm) | low shelf, front | cradle, pot and inductor facing up | 4 mm to the front wall |
| Tail servo (MG90S, 22.8 x 12.2 x 22.6 mm, tabs 32.1) | against the rear wall, left of the centre slot, y 8 to 31, z 7 to 40; axis 33 mm behind and 18 mm above the axle | printed `tail_mount` on two bosses | 0.5 mm to the rear wall, 0.3 mm between the case ends and the mount's arms, 0.4 mm from the mount to the low shelf, 15 mm under the high shelf |
| Tail leg | stowed: flush in the back slot up to z 80. Down: through the slot in the back and the floor, behind the battery cradle | slot 9.2 mm wide for the 8 mm leg | down: 2.5 mm to the battery cradle (1.5 mm on the stop), 3.5 mm to the low shelf |
| ESP32-S3 (62.7 x 25.4 mm), pins up | high shelf, left, USB at the rear wall | 25 mm above the PCB to the roof | 6.5 mm to the pan servo |
| Motor driver (DRV8833, 18.5 x 16 mm) | high shelf, front right corner | cradle | 2.1 mm to the front wall |
| Power switch, USB opening, charge jack | rear panel | USB opening 25 x 8 mm, sized for the plug's moulded body | |

Changes from the recheck:

- **Larger packs.** A 3 x 18650 holder (61.5 mm wide) does not fit: the lowered tail leg stands behind the cradle
  and leaves 54 mm. It would also give 12.6 V, above the DRV8833's 10.8 V limit. The upgrade that fits is 2 x 21700
  (`FLAMY_BATTERY=2s21700`, same voltage, about 60 % more capacity). The build now stops with a message if a pack
  does not fit.
- **Tail servo is an MG90S now** (was a standard-size DS3218MG). It sits wholly above the low shelf, so the
  24.5 mm tall 21700 holder is clear of it, and the left motor has its full keeper fin and shelf rail back.
- **High shelf lowered 4 mm** (3 mm over the motor cans): jumper-wire plugs on the ESP32 pins have 18 mm above the pin tips to the roof
  instead of 14 mm. Right-angle plugs are still the safer choice.
- **USB opening enlarged** from 4.7 to 8 mm tall. Before, only the plug's metal tip passed the wall and it would not
  have seated.
- **Protection board** has a pocket on the battery cradle. The 6 V regulator and its cradle are gone with the big
  servo: the freed space on the high shelf (centre right) is empty.
- **Charging.** The rear jack feeds the pack through the protection board. A 2S pack needs an 8.4 V constant-current,
  constant-voltage charger; a plain 9 V supply must not be used.
- **IMU orientation.** If your GY-521 has its pins soldered downwards, mount it pins up and set `FLAMY_IMU_ORIENT`
  for the flipped axes; the cradle holds the bare board 2.5 mm above the shelf.

## 5. Firmware and first balance

1. Flash from the Firmware page (`flamy_shell_mag_esp32s3` or `flamy_shell_mag_esp32dev`).
2. Calibrate the IMU with the robot still. Run the wheels test with the robot lifted; fix `invert_left` /
   `invert_right` if a wheel turns backwards.
3. Tail, robot lifted and the leg not fitted yet: send STAND deploy. The servo turns to its "down" angle. Now fit
   the leg (section 3 step 7) on the tooth that leaves it pointing down through the floor slot with about 2 mm
   between the leg and the front end of the slot. The spline has steps of about 18 deg; take up the rest with
   `stand_trim_deg` until that gap is 2 mm. The leg must not press on the slot end: a servo that buzzes there
   is being stalled. Then send STAND stow: the leg should lie in its slot. If it stops a few millimetres proud,
   leave it; it must not be pressed into the slot either.
4. Hold the robot upright by hand and arm it. Adjust `pitch_trim_deg` (default -3.5) until it stands without
   creeping. Do this before the next step: standing up from the tail only works with the trim within about
   1 deg of right (simulator), and with a wrong trim the robot goes over onto its face.
5. Disarm, hand ready: the tail swings down, the wheels lean the body back about 10 deg onto it and the motors
   switch off. Arm: the wheels drive back under the body and the tail stows.

The tail cannot lift the robot. It is an MG90S (0.18 N m); lifting the body from flat takes 0.95 N m. If the
robot falls, on its back or on its face, pick it up: armed on its back it tries three times without moving and
logs "help me up". Parked, a firm push on the back of the head tips it forward onto its face.

## 6. Phone

Print `mag_back`, `mag_face`, `mag_ledge`. Press the magnet ring into `mag_face` with the clocking magnet in its tab, screw the back plate on (4 x M2), fit the ledge (2 x M2 in slots) so the phone rests on it. Bare phone or a MagSafe cover only. Check on your phone that the ring is centred where the puck expects it before relying on it.

## Not verified

Everything is simulated only. In the simulator the robot parks on its tail (the servo holds 0.013 N m there,
7 % of its stall torque) and stands up from it again; it does not get up from its back or from its face, and no
fall is caught. Not checked on hardware: the MG90S spline tooth count and travel, the cable route, the servo
mount's screws, the stop at the end of the floor slot. See `robots/flamy_dc/docs/BODY_SHELL.md` section 8.
