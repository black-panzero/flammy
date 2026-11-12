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
| 142 mm | top deck: neck base on four slotted M3 screws (±6 mm fore-aft), 6 V servo regulator on the left strip, rear guard under the two rear standoff screws | the slots trim the CoM over the axle |
| 145–258 mm | neck: MG90S pan servo through the deck, turntable, mast + fork with the MG90S tilt servo | pan ±90°, tilt −30° … +60° |
| 230–315 mm | detachable holder (cradle + snap-in top cap) + iPhone 13 **in its cover** (landscape by default, or portrait; screen forward) on the bayonet puck of the tilt block | the tilt axis passes 26 mm from the CoM of what tilts, so the tilt servo holds it at 42 % of stall (4.8 V) |
| +4 … 73 mm, 8–32 mm behind the chassis | **rear kickstand**: an MG90S (axis along y at x −52, z +20) in a PETG bracket that stands on the bottom deck and reaches out through the gap in the rear lip; 47 mm PETG leg stowed pointing up behind the stack, TPU foot pad | parks the robot leaning back 13°. It does not catch falls and cannot push the body up: the wheels lean the body onto the leg and stand it up again |
| 170 mm, 37 mm behind the top deck | **rear guard**: TPU-sleeved bar on two raked PETG arms | what a backward fall lands on (with the stowed foot pad), now that no long leg runs up the back |
| +54 … +66 mm, 72 mm ahead of the chassis | **front bumper**: PETG struts on the motor plates, TPU nose bar at x 110, z 60 | a slow forward topple stops on nose + tires at 47°, phone 145 mm off the floor (the old nose at x 90, z 40 let the heavier head roll over it) |

CAD result: **1568 g** total with an iPhone 13 in a 33 g cover, body CoM **95 mm** above the axle and
0.2 mm ahead of it with the neck at −7 mm and the leg stowed, pitch inertia about the axle 0.0311 kg·m²
(body + stowed leg), equivalent pendulum length 225 mm. The battery sits 9 mm behind centre (`bat_x`) to
balance the phone, which rides 20 mm ahead of the axle.

![parked on the leg](../cad/renders/flamy_stand_side.png)
![parked, from behind](../cad/renders/flamy_stand_resting.png)
![servo, bracket and leg, stowed](../cad/renders/flamy_stand_servo.png)
![the leg on its stop, parked](../cad/renders/flamy_stand_servo_parked_side.png)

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
| `stand_leg` | 1 | **PETG ember** | 11.4 | fork: 2 arms + brace + foot bar. Print flat on its side, **4 perimeters, 50 % infill**. The +y arm has the pocket for the MG90S single-arm horn; ream the idler bore to 3.2 mm |
| `stand_foot_pad` | 1 | TPU 85A black | 3.0 | sleeve, slide over the foot bar before the leg goes on; 50 % infill |
| `stand_bracket` | 1 | PETG grey | 25.3 | tab cheek (window for the servo case, two 1.7 mm pilot holes for the tab screws), idler cheek (4.0 mm hole for an M3 heat-set insert), rear web, **stop bar** under the servo, two **stow rest** fingers, floor plate with two 4.0 mm holes for M3 inserts. Print on the −y cheek, 4 perimeters, 50 % infill |
| `stand_spacer_clip` | 1 | PETG grey | 0.2 | C-clip, 3.8 mm wide, 100 % infill |
| `rear_guard_frame` (2 arms + bar) | 1 | PETG grey | 11.1 | print on its side; goes on top of the top deck under the two rear standoff screws |
| `rear_guard` | 1 | TPU 95A black | 7.2 | sleeve, pushed over the bar |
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
| MG90S micro servo + head screws | 3 | 13.4 | two in the neck (`HEAD_AND_DRIVES.md`), one for the kickstand. Every servo on the robot is an MG90S |
| wiring (motor leads, 18 AWG power, I²C, divider 30 k / 10 k) | — | 25 | |
| iPhone 13 | 1 | 174 | 146.7 × 71.5 × 7.65 mm |
| phone cover (yours; default slim TPU / hybrid) | 1 | 33 | 150.6 × 75.4 × 10.7 mm outside; the holder's chamber is 151.2 × 76.0 × 11.1 mm (`HEAD_AND_DRIVES.md`) |
| 6.0 V ≥ 3 A step-down (LM2596 / MP1584 / XL4015 module) | 1 | 12.5 | supply for the three MG90S (3 × 0.7 A stall = 2.1 A), on the top-deck left strip; set 6.0 V before connecting |
| M3 × 14 screw | 1 | 1.2 | idler pivot of the leg (coaxial with the servo spline) |
| M3 heat-set inserts (4 mm long) | 3 | | one in the bracket's idler cheek, two in its floor plate |
| M3 × 8 screws | 2 | | bracket floor plate, from below through the bottom deck |
| M3 × 12 screws | 2 | | the two rear top-deck standoff screws, longer because the rear guard sits under them |
| 470 µF 10 V electrolytic | 1 | 1 | across the servo supply |

The horn, the horn screw and the two tab screws for the kickstand come in the MG90S bag.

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
9. **Kickstand** (see below), **rear guard** (on the top deck under the two rear standoff screws, bar to the back) and **front bumper** (two struts into the motor plates, TPU nose on the bar).
10. Run `BRINGUP.md`: `WHEELS_TEST` on a stand first, then `CALIBRATE_IMU`, then balance.

## Rear kickstand

Every servo on Flamy is an MG90S, the kickstand's too. An MG90S stalls at 0.216 N·m (6 V). Holding this body
lying flat on a leg takes up to 0.8 N·m, lifting it more. So the kickstand does one job: it **parks** the robot.
It does not push the body up from the floor and it does not catch a fall.

How it parks without loading the servo:

- The servo sits in a bracket behind the chassis, axis along y at **x −52, z +20 mm**. The leg is **47 mm**
  from the axis to the centre of the Ø12 mm TPU foot pad.
- `q` = stand joint angle. **0 = stowed**: the leg points up behind the stack (8° off vertical, leaning back), the
  foot pad sits 0.3 mm off the two stow-rest fingers of the bracket. Positive = the leg swings back and down.
  **165° = down**: both arms meet the stop bar of the bracket.
- Down, the leg points 7° behind the body's own "down". The robot then leans back until the pad meets the floor:
  **13°**. At that lean the leg stands 6° past vertical, so the foot is 5 mm *ahead* of the servo axis and the
  floor force (6.0 N) pushes the leg forward, into the stop bar. The bar carries 0.03 N·m (1.9 N at 16 mm);
  the servo carries nothing in the static calculation and 0.004 N·m in the simulator. An MG90S holds a third of
  its stall torque (0.07 N·m) indefinitely.
- Parked, the foot is 50 mm behind the axle and the CoM 21 mm. The robot tips forward (over the axle) after
  12.9° and backward (over the foot) after 11.9°.

| the leg stops this far before the bar | 0° | 3° | 6° | 9° | 12° | 15° | 20° | 25° | 30° | 40° |
|---|---|---|---|---|---|---|---|---|---|---|
| torque on the servo, parked weight on it (N·m; − = into the stop) | −0.030 | −0.013 | 0.001 | 0.014 | 0.025 | 0.035 | 0.052 | 0.069 | 0.087 | 0.124 |

So a stop printed a few degrees out of place, or a servo that has not finished its travel, still leaves the
servo under its limit up to about 25° short. (Table: `cad/mass_properties.json` → `stand.parking`.)

The sequences. The wheels do all the tipping, the servo only moves the leg through the air (0.005 N·m for the
leg's own weight, about the same again to accelerate it):

- **Rest down (disarm while balancing).** The leg swings down to the stop while the robot still balances
  (the pad clears the floor by 12 mm with the body upright). The balance loop leans the body back; once it is
  tipping back the wheels are switched off and the body settles onto the pad. Wheels are held for 0.8 s so it
  cannot roll away, then it is parked (state RESTING, motors off).
- **Stand up (arm while parked).** The balance loop takes over at the 13° lean and drives the wheels back
  under the body. The leg stays down until the body is within 3° of upright (it would catch a failed start),
  then it stows.
- **On its back.** `get_up` gives up after `getup_max_tries` (1 s in all) without moving the leg, the state
  goes to FALLEN and the log says "help me up". Pick it up.

Assembly:
1. Print the bracket, leg, pad, clip. Melt the three M3 inserts into the bracket (idler cheek from outside,
   floor plate from below). Slide the TPU pad over the foot bar.
2. Screw the bracket floor to the bottom deck: it stands between the motors and its two cheeks pass through the
   gap in the rear lip (2 × M3 × 8 from below).
3. Pass the servo lead and then the servo case through the window of the +y cheek from the left, shaft at the
   bottom, spline to the left (+y). Two tab screws into the cheek.
4. Power the servo and send it to the stowed position **before** fitting the horn: `q` 0 = servo angle 7.5°
   (`horn_offset_deg`) = 583 µs. Down (165°) is 172.5° = 2417 µs. The travel sits in the middle of the servo's 180°.
5. Press the single-arm horn into the pocket of the leg's +y arm (arm pointing at the foot). Hold the leg in the
   stowed position (pad against the stow-rest fingers), push it onto the spline and fit the horn screw through
   the hole in the arm. The fork is 4 mm wider than the bracket on the −y side: that gap is what lets it slide
   onto the spline.
6. M3 × 14 through the −y arm into the insert of the idler cheek, then snap the C-clip over the screw between
   the cheek and the arm. The leg must swing freely from the fingers to the stop bar.
7. Wiring: the lead goes up between the cheeks and through the electronics-deck cable slot. Signal → ESP32
   GPIO 13 (DevKit V1) / GPIO 14 (S3). Power from the 6 V buck on the top deck (buck IN from the switched 12 V
   bus, OUT → servo red/brown, GND common with the ESP32).
8. Check by hand, robot off: leg down on the stop, lean the robot back onto it. It must stay there on its own.
   If the leg folds back, the stop is not reached (trim the horn one spline tooth, then `stand_trim_deg`).
   Then the powered check in `BRINGUP.md`.

What the simulator says (`python3 robots/flamy/cad/stand_parking_study.py`, the robot's own firmware on the CAD
model, 10 randomized trials each: friction 0.5–1.2, phone ±40 g, CoM ±10 mm up and ±2 mm fore-aft, servo torque
80–100 %, stepper torque 0.30–0.45 N·m, latency 0–6 ms):

| scenario | result |
|---|---|
| rest down onto the leg | 10 / 10, parked 2.9–3.0 s after disarming at 13.2° lean. Servo with the foot on the floor: 0.03 N·m at most. Stop bar: 0.28 N·m peak at touchdown (17 N on the bar) |
| parked, disarmed | servo holds 0.004 N·m, stop bar 0.027 N·m. Stays parked with the servo switched off (10 / 10). Stays through 0.5, 1 and 2 N shoves for 0.2 s, forward and backward |
| stand up from the leg | 10 / 10, balancing 1.1–2.2 s after arming, swings 12–16° forward once, moves up to 11 cm |
| get-up from flat on its back | 0 / 10, as designed: FALLEN after 1.0 s with the log "help me up", the leg does not move |
| backward shove while balancing (6 N for 0.3 s) | not caught. Lies on the rear guard and the bracket at 83°, phone 104 mm off the floor. On the way down the phone came within 40–56 mm of the floor in 9 runs and within 8 mm in one (the back of the holder touched) |
| power off while standing, tips over backward | lands on the rear guard, phone never closer than 86 mm |
| ESTOP while balancing | leg goes down; 6 / 10 end parked on it, 4 / 10 fall forward onto the bumper |
| get-up from face down (wheel throw) | 4 / 10 here, 54–57 % over 50 episodes in the training evaluation. It was unreliable before the servo swap too |

Forward falls and the bumper are unchanged, see `python3 robots/flamy/cad/stand_feasibility.py`:

| scenario | result |
|---|---|
| slow forward topple | stops on the nose at 47°, phone 145 mm up |
| forward shove 15–30 N | tips over the bumper onto the holder, screen side down: the lips land at 1.3–2.4 m/s (a 9–30 cm drop of a phone in a case), the glass does not touch |

Nothing here has been printed. The stop and the over-centre geometry depend on the printed bracket and on where the
horn sits on the spline: do the hand check in step 8 before trusting it.

## Measure the real CoM and update the model

Printed parts rarely come out at the CAD mass (infill, glue, wiring). Measure, then feed the numbers back.

**Mass.** Weigh the complete robot with the phone (kitchen scale, 1 g), and each wheel separately.

**CoM height (knife edge).**
1. Remove the wheels (keep the couplers on). Lay the robot horizontally across a knife edge (a steel
   ruler on edge, or a triangular file) so the edge is **parallel to the axle** and the body points
   along the edge's normal.
2. Slide the robot until it balances. Mark the contact line on the side plate.
3. Measure from the motor shaft centre to the mark along the body's long axis: that is `h` (the CoM height
   above the axle, without wheels). The CAD value is 88 mm with the phone centre 272 mm above the axle (leg stowed, neck neutral).

**Fore-aft CoM (balance trim).** Stand the robot on its wheels with the motors disabled (IDLE) on a flat
floor and find the angle at which it rests balanced (hold it lightly; it hovers there). Read the pitch in
Studio: `com_x = h · tan(pitch_rest)` (positive pitch_rest means the CoM is behind the axle). Either
slide the neck base forward by `Δx = com_x · m_body / 316 g` (slots ±6 mm; 316 g is the head with the phone), or set
`pitch_trim_deg = pitch_rest`.

**Pitch inertia (optional, compound pendulum).** Hang the wheel-less robot upside-down from its motor
shafts on two knife edges (or two smooth rods) so it swings about the axle. Time 20 small swings:
`I_axle = m · g · h · T² / (4π²)` with T the period. The CAD value is 0.0311 kg·m² (with the stowed leg).

**Update robot.yaml.** Write the measurements under `mass_properties.measured`:

```yaml
mass_properties:
  measured: {total_mass_kg: 1.29, com_height_m: 0.078, com_x_m: -0.001, pitch_inertia_about_axle_kg_m2: 0.0185, date: 2026-11-20}
```

Then bring the model in line. Either edit `P[...]` in `build_flamy.py` (component masses, infill,
`FLAMY_PHONE_Z` / `FLAMY_PHONE_X`) until `mass_properties.json` matches and re-run `export_models.py`,
or, for a quick check, pass `com_dz_m` / `com_dx_m` to `FlamySim(params=...)`. Re-run
`python3 robots/flamy/training/lqr.py` and `python3 robots/flamy/training/eval.py` to confirm that the gains still pass.
