# Flamy — assembly

The mechanical source of truth is the parametric FreeCAD script
`robots/flamy/cad/build_flamy.py` (run `freecadcmd robots/flamy/cad/build_flamy.py`). It writes
`Flamy.FCStd`, `flamy.step`, the link meshes and `mass_properties.json`. Then
`python3 robots/flamy/cad/export_models.py` regenerates the URDF properties, the MJCF and the
`physical` / `mass_properties` sections of `robots/flamy/robot.yaml`. Electrical wiring is covered in
`WIRING.md` (this folder).

This robot is **Flamy 2**, the stepper Flamy. The phone head (detachable phone holder — the rover's cradle with a snap-in top cap — on a bayonet, landscape by
default or portrait, pan and tilt) is described in `HEAD_AND_DRIVES.md`. **Flamy 1**, the TT DC gear-motor Flamy, is its own robot:
`robots/flamy_dc` (`docs/ASSEMBLY.md` there).

Frame used everywhere: origin at the **axle centre**, x forward (screen side), y left, z up.

![front](../cad/renders/flamy_front34.png)
![exploded](../cad/renders/flamy_exploded.png)

## Layout (physics first)

| level (z above axle) | what | why |
|---|---|---|
| −24 … 36 mm | printed U-chassis: bottom deck + two motor side plates; NEMA17s on the inner faces, shafts outward | the heaviest parts (560 g) sit on the axle, so they add mass but no pitch inertia |
| 0 mm (axle plane) | MPU-6050 (GY-521) on a printed pedestal, between the motors, chip centred on x = y = 0 | at the pivot the accelerometer sees no tangential acceleration from pitching |
| 44 mm | electronics deck: ESP32 DevKit V1 on header sockets, 2 × A4988 with heatsinks, 100 µF bulk cap | short motor leads, USB port faces right (−y) for flashing |
| 104 mm | battery deck: 3S 18650 pack (strap), LM2596 buck (right), rocker kill switch (left, between the standoffs, faces left) | the pack is mid-high, which raises the CoM and slows the fall |
| 142 mm | top deck: neck base on four slotted M3 screws (±6 mm fore-aft), 6 V servo regulator on the left strip | the slots trim the CoM over the axle |
| 145–258 mm | neck: MG90S pan servo through the deck, turntable, mast + fork with the MG90S tilt servo | pan ±90°, tilt −30° … +60° |
| 230–315 mm | detachable holder (cradle + snap-in top cap) + iPhone 13 **in its cover** (landscape by default, or portrait; screen forward) on the bayonet puck of the tilt block | the tilt axis passes 26 mm from the CoM of what tilts, so the tilt servo holds it at 42 % of stall (4.8 V) |
| −13 … 27 mm, behind the motors | **rear kickstand**: DS3218MG servo (axis along y at x −33, z +20) in a PETG bracket; PETG leg stowed flat against the back of the stack, TPU foot pad behind the top deck | catches backward falls, holds the body leaning back at `stand_rest_deg`, pushes it back up |
| +54 … +66 mm, 72 mm ahead of the chassis | **front bumper**: PETG struts on the motor plates, TPU nose bar at x 110, z 60 | a slow forward topple stops on nose + tires at 47°, phone 145 mm off the floor (the old nose at x 90, z 40 let the heavier head roll over it) |

CAD result: **1603 g** total with an iPhone 13 in a 33 g cover, body CoM **92 mm** above the axle and
0.3 mm ahead of it with the neck at −7 mm and the leg stowed, pitch inertia about the axle 0.0309 kg·m²
(body + stowed leg), equivalent pendulum length 225 mm. The battery sits 9 mm behind centre (`bat_x`) to
balance the phone, which rides 20 mm ahead of the axle.

![on the stand](../cad/renders/flamy_stand_side.png)
![resting low](../cad/renders/flamy_stand_resting.png)

## Print list

PLA (warm grey, e.g. "Ash grey" / RAL 7044), 0.2 mm layers, **2 perimeters (0.8 mm), 4 top / 4 bottom
layers, 20 % gyroid**. The mass model assumes exactly these settings. Accent parts are in ember
#FF5B1F PLA; tires are in TPU 95A.

| part (FreeCAD object) | qty | material | mass (g, CAD) | notes |
|---|---|---|---|---|
| `chassis` (U-channel) | 1 | PLA grey | 46.1 | print upright on the bottom deck, no supports; bores 23 mm for the NEMA17 pilot |
| `imu_pedestal` | 1 | PLA grey | 3.3 | M2.5 self-tapping into the centre |
| `deck_electronics` | 1 | PLA grey | 20.3 | 3 mm, cable slots |
| `deck_battery` | 1 | PLA grey | 20.7 | strap slots |
| `deck_top` | 1 | PLA grey | 20.4 | window for the pan servo, 4 × M3 for the neck base |
| head (`neck_base` … `holder_cap`, with servos and screws; phone not included) | | PETG | 188 | see `HEAD_AND_DRIVES.md` |
| `switch_housing` | 1 | PLA grey | 3.1 | KCD1 21 × 15 mm cut-out |
| wheel `hub` | 2 | **PLA ember** | ≈ 20 each | 5 mm D-bore, set screw onto the coupler |
| wheel `tire` | 2 | TPU 95A dark grey | ≈ 23 each | press over the hub |
| `hubcap` | 2 | PLA black | 2 | |
| `stand_leg` | 1 | **PETG ember** | 24.9 | print flat on its side, **4 perimeters, 40 % infill**; ream the hub bores (2.4 mm horn side for M2.5, 3.2 mm idler side) |
| `stand_foot_pad` | 1 | TPU 85A black | 4.3 | sleeve, slide over the foot bar before closing the leg; 100 % / 50 % infill |
| `stand_bracket` | 1 | PETG grey | 10.8 | print on the floor plate; flange screw holes 2.0 mm for M2.5 self-tapping |
| `bumper_frame` (2 struts + bar) | 1 | PETG grey | 16.3 | print on its side; 2 × M3 per strut into the motor side plates (drill 3.2 mm through the plates at x 28 / 34, z 20) |
| `front_bumper` | 1 | TPU 95A black | 9.1 | nose sleeve, pushed over the bar |

## Bill of materials (with the masses used by the simulation)

| item | qty | mass each (g) | source / note |
|---|---|---|---|
| NEMA17 42 × 42 × 40 mm, 1.8°, ≥ 0.4 N·m | 2 | 280 | rotor inertia 68 g·cm² is included in the wheel link |
| A4988 (or DRV8825 / MP6500) carrier + heatsink | 2 | 4.5 | 1/16 microstep -> `steps_per_rev` 3200 |
| ESP32 DevKit V1 (WROOM-32) + 2 × 15-pin sockets | 1 | 14 | ESP32-S3 DevKitC also fits the footprint |
| MPU-6050 GY-521 | 1 | 2.6 | x forward, z up, on the axle plane |
| 3S1P 18650 pack 11.1 V 2600 mAh (XT30) | 1 | 150 | velcro strap |
| LM2596 buck 12 V -> 5 V 3 A (or MP1584) | 1 | 12.5 | set 5.1 V **before** connecting the ESP32 |
| KCD1 rocker switch (kill switch, battery +) | 1 | 4 | |
| 100 µF 25 V electrolytic across VMOT | 1 | 1.5 | at the A4988 sockets |
| 5 mm bore aluminium flange coupler | 2 | 6 | wheel link |
| M3 aluminium hex standoffs 5.5 AF, M-F | 12 | 0.052 g/mm | stacks: 65 mm = 40 + 25, 57 mm = 45 + 12, 35 mm |
| M3 screws / nuts, M2.5 for the IMU | — | 18 total | |
| MG90S micro servo + head screws | 2 | 13.4 | see `HEAD_AND_DRIVES.md` |
| wiring (motor leads, 18 AWG power, I²C, divider 30 k / 10 k) | — | 25 | |
| iPhone 13 | 1 | 174 | 146.7 × 71.5 × 7.65 mm |
| phone cover (yours; default slim TPU / hybrid) | 1 | 33 | 150.6 × 75.4 × 10.7 mm outside; the holder's chamber is 151.2 × 76.0 × 11.1 mm (`HEAD_AND_DRIVES.md`) |
| **DS3218MG** metal-gear servo, 20 kg·cm @ 6 V, 0.15 s/60°, 180° (PWM 500–2500 µs) | 1 | 60 | kickstand; comes with the 25T aluminium disc horn (4 g) |
| 6.0 V ≥ 4 A step-down (XL4015 module or Pololu D24V50F6) | 1 | 12.5 | supply for the stand servo and both neck servos, on the top-deck left strip; set 6.0 V before connecting |
| M3 × 12 shoulder screw + 3 mm brass bushing | 1 | 2.1 | idler pivot of the leg (coaxial with the servo spline) |
| M2.5 × 8 screws | 8 | — | 4 × horn → leg hub, 4 × servo flange → bracket |
| servo extension lead 15 cm (3-wire) | 1 | 5 | up the back through the electronics-deck slot |
| 470 µF 10 V electrolytic | 1 | 1 | across the servo supply at the bracket (catch impacts draw > 2 A) |

## Assembly order

1. **Chassis + motors.** Fit each NEMA17 from the inside of the chassis, pilot boss in the 23 mm bore and
   connector facing down/back, then fix with 4 × M3 × 8. Shafts point outward.
2. **IMU.** Screw the pedestal to the centre of the bottom deck and mount the GY-521 with the chip
   centred over the axle line, x arrow forward. Route the 4-wire I²C lead up through the centre slot.
3. **First standoffs** (65 mm stacks) into the four corner holes of the bottom deck.
4. **Electronics deck.** Solder the sockets, fit the ESP32 (USB to the right) and both drivers. Set the
   A4988 current limit (Vref ≈ 0.6–0.8 V for 1.5 A motors) **before** fitting the motors' plugs. Pass
   the motor leads up through the side slots.
5. **Second standoffs** (57 mm) and the **battery deck**: buck on the right strip (adjust it to 5.1 V
   first), switch housing and rocker on the left between the standoffs (lever faces left), pack in the middle with the strap.
   Battery + -> switch -> 12 V bus -> VMOT (+ 100 µF) and buck IN; buck OUT -> ESP32 VIN.
   Divider 30 k / 10 k from the switched bus to GPIO34.
6. **Third standoffs** (35 mm) and the **top deck**; build the head on it (`HEAD_AND_DRIVES.md`):
   pan servo through the window, neck base on its four slotted screws, turntable, retainer, mast,
   tilt servo, tilt block, bayonet puck.
7. **Wheels.** Couplers onto the motor shafts (flat), hubs onto the couplers, tires on, caps on. Check
   the track is 176 mm wheel centre to centre.
8. **Phone.** Press both side pads, lift the top cap off, slide the phone into the cradle from the top (screen
   toward the lips), push the cap on until both pads click. Push the holder onto the puck 45° turned and twist
   it until it clicks. Cameras, port, buttons and speakers stay open.
9. **Kickstand** (see below) and **front bumper** (two struts into the motor plates, TPU nose on the bar).
10. Run `BRINGUP.md`: `WHEELS_TEST` on a stand first, then `CALIBRATE_IMU`, then balance.

## Rear kickstand

Geometry (CAD, frame at the axle): servo axis at **x −33, z +20 mm**; leg **161 mm** pivot → foot-pad
centre, cranked so the arms clear the decks when stowed; foot pad Ø12 mm TPU. `q` = stand joint angle,
**0 = stowed** (leg flat against the back, foot behind the top deck), positive = the leg swings back and
down; range 0 … 135°. Deployed, the foot rests on the floor ~190 mm behind the axle, so the body leans back
at `stand_rest_deg` (body axis to floor). Lying on the stowed leg = 2.5°.

| rest angle α (body to floor) | 2.5 (stowed) | 10 | 20 | 30 | 45 | 60 | 80 | 85 (get-up end) |
|---|---|---|---|---|---|---|---|---|
| stand angle q | 0° | 8.6° | 20.3° | 32.3° | 50.7° | 69.4° | 94.3° | 100.4° |
| static servo torque | 1.12 N·m | 1.08 | 1.00 | 0.91 | 0.72 | 0.51 | 0.18 | 0.10 |

(full table: `cad/mass_properties.json` → `stand.kinematics` / `rest_map_alpha_to_q_deg`; roughly
q ≈ 1.2 × (α − 2.5).) The servo torque is the static torque to hold or lift the body there with the wheels
free to roll; it is largest lying flat (the leg is horizontal and carries almost the whole gravity moment of
the body about the axle, 1.47 kg × 9.81 × 87 mm × sin 87.5° ≈ 1.25 N·m × (foot − pivot)/foot lever 0.89).

**Why a DS3218MG.** Worst case = lifting from the lowest rest angle: 1.12 N·m static with the 2-DOF head
(0.84 N·m with the old fixed cradle). A 20 kg·cm (1.96 N·m @ 6 V) servo gives 1.8× margin, which also covers the dynamic push (MuJoCo: the push from 2.5°
saturates the servo at stall for ~1 s and still completes) and catch impacts (servo saturates at stall,
metal gears). An MG996R (≈ 1.0–1.1 N·m stall) would sit at ~80 % of stall holding the body flat and stall on
any dynamic push: rejected. 180° travel is enough (0–135° used + trim); 270° versions also work (change
`pwm_us`).

Assembly:
1. Print the bracket, leg and pad. Slide the TPU pad over the foot bar.
2. Centre the servo (1500 µs = 90°) **before** fitting the horn. The leg is stowed at servo angle
   20° (`horn_offset_deg`), i.e. 700 µs; fully deployed (135°) is 155° / 2222 µs. Fit the horn on the spline
   so the horn screw pattern matches the leg hub with the leg stowed.
3. Screw the servo into the bracket (flange against the +y cheek, 4 × M2.5), output spline toward +y
   (left side of the robot). Bolt the bracket floor to the bottom deck through the rear-lip gap (2 × M3).
4. Fit the leg: servo-side arm onto the horn (4 × M2.5), idler-side arm on the M3 shoulder screw through
   the brass bushing into the −y cheek. The leg must swing freely 0–135° with no contact with the decks.
5. Wiring: servo lead up the back through the electronics-deck cable slot. Signal → ESP32 GPIO 13
   (DevKit V1) / GPIO 14 (S3). Power from the 6 V buck on the top deck (buck IN from the switched 12 V
   bus, OUT → servo red/brown, GND common with the ESP32). Optional angle feedback: solder a thin wire to
   the servo pot wiper → GPIO 35 / GPIO 2 (through 10 k) so the firmware can read the real stand angle.
6. Check: stowed, the robot balances as before; resting on the stand at 45°, the phone is ~175 mm off the
   floor; pushing the body down by hand on a deployed stand must not skip gear teeth.

Feasibility in MuJoCo (`python3 robots/flamy/cad/stand_feasibility.py --n 8`, randomized friction / mass /
CoM / servo and stepper torque / latency), re-run with the 2-DOF head jointed and servo-held at its neutral pose:

| scenario | result |
|---|---|
| backward fall caught on the stand | 24 / 24 |
| get-up from resting at 2.5 / 20 / 45 / 60° | 32 / 32 |
| controlled rest-down | 24 / 24 |
| slow forward topple | 16 / 16, stops on the nose at 47°, phone 145 mm up |
| forward shove 15–30 N | tips over the bumper onto the holder, screen side down: the lips land at 1.3–2.4 m/s (a 9–30 cm drop of a phone in a case), the glass does not touch (16 / 16). With the old clamp, a guard bar + jaw noses held the phone 21–34 mm up |
| get-up from face-down by wheel thrust | 25–75 % depending on the throw: **not reliable**, expect to lift it by hand |

Margins are thinner than with the lighter fixed cradle: an intermediate build whose CoM sat 0.7 mm
forward lost one catch trial and one rest-down trial out of 8. Trim the CoM with the neck slots before
relying on the stand, and treat the catch and rest-down controllers as not yet re-tuned for this head.

## Measure the real CoM and update the model

Printed parts rarely come out at the CAD mass (infill, glue, wiring). Measure, then feed the numbers back.

**Mass.** Weigh the complete robot with the phone (kitchen scale, 1 g), and each wheel separately.

**CoM height (knife edge).**
1. Remove the wheels (keep the couplers on). Lay the robot horizontally across a knife edge (a steel
   ruler on edge, or a triangular file) so the edge is **parallel to the axle** and the body points
   along the edge's normal.
2. Slide the robot until it balances. Mark the contact line on the side plate.
3. Measure from the motor shaft centre to the mark along the body's long axis: that is `h` (the CoM height
   above the axle, without wheels). The CAD value is 87 mm with the phone centre 258 mm above the axle (leg stowed, neck neutral).

**Fore-aft CoM (balance trim).** Stand the robot on its wheels with the motors disabled (IDLE) on a flat
floor and find the angle at which it rests balanced (hold it lightly; it hovers there). Read the pitch in
Studio: `com_x = h · tan(pitch_rest)` (positive pitch_rest means the CoM is behind the axle). Either
slide the neck base forward by `Δx = com_x · m_body / 316 g` (slots ±6 mm; 316 g is the head with the phone), or set
`pitch_trim_deg = pitch_rest`.

**Pitch inertia (optional, compound pendulum).** Hang the wheel-less robot upside-down from its motor
shafts on two knife edges (or two smooth rods) so it swings about the axle. Time 20 small swings:
`I_axle = m · g · h · T² / (4π²)` with T the period. The CAD value is 0.0204 kg·m² (with the stowed leg).

**Update robot.yaml.** Write the measurements under `mass_properties.measured`:

```yaml
mass_properties:
  measured: {total_mass_kg: 1.29, com_height_m: 0.078, com_x_m: -0.001, pitch_inertia_about_axle_kg_m2: 0.0185, date: 2026-11-20}
```

Then bring the model in line. Either edit `P[...]` in `build_flamy.py` (component masses, infill,
`FLAMY_PHONE_Z` / `FLAMY_PHONE_X`) until `mass_properties.json` matches and re-run `export_models.py`,
or, for a quick check, pass `com_dz_m` / `com_dx_m` to `FlamySim(params=...)`. Re-run
`python3 robots/flamy/training/lqr.py` and `python3 robots/flamy/training/eval.py` to confirm that the gains still pass.
