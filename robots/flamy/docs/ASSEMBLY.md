# Flamy — assembly

The mechanical source of truth is the parametric FreeCAD script
`robots/flamy/cad/build_flamy.py` (run `freecadcmd robots/flamy/cad/build_flamy.py`). It writes
`Flamy.FCStd`, `flamy.step`, the link meshes and `mass_properties.json`. Then
`python3 robots/flamy/cad/export_models.py` regenerates the URDF properties, the MJCF and the
`physical` / `mass_properties` sections of `robots/flamy/robot.yaml`. Electrical wiring is covered in
`WIRING.md` (this folder).

Frame used everywhere: origin at the **axle centre**, x forward (screen side), y left, z up.

![front](../cad/renders/flamy_front34.png)
![exploded](../cad/renders/flamy_exploded.png)

## Layout (physics first)

| level (z above axle) | what | why |
|---|---|---|
| −24 … 36 mm | printed U-chassis: bottom deck + two motor side plates; NEMA17s on the inner faces, shafts outward | the heaviest parts (560 g) sit on the axle, so they add mass but no pitch inertia |
| 0 mm (axle plane) | MPU-6050 (GY-521) on a printed pedestal, between the motors, chip centred on x = y = 0 | at the pivot the accelerometer sees no tangential acceleration from pitching |
| 44 mm | electronics deck: ESP32 DevKit V1 on header sockets, 2 × A4988 with heatsinks, 100 µF bulk cap | short motor leads, USB port faces right (−y) for flashing |
| 104 mm | battery deck: 3S 18650 pack (strap), LM2596 buck (right), rocker kill switch (left, faces rear) | the pack is mid-high, which raises the CoM and slows the fall |
| 165 mm | top deck with a dovetail rail | carries the cradle |
| 187–333 mm | ember cradle + iPhone 13 (portrait, screen forward), slides ±12 mm fore-aft on the rail | the 174 g phone is the top mass; the slide trims the CoM over the axle |

CAD result: **1272 g** total, base CoM **73 mm** above the axle (0.07 mm ahead of it with the cradle at
+4 mm), pitch inertia about the axle 0.0177 kg·m², equivalent pendulum length 208 mm (open-loop fall
pole ≈ 0.9 Hz).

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
| `deck_top` | 1 | PLA grey | 21.1 | |
| `cradle_rail` + 2 × `rail_endstop` | 1 + 2 | PLA grey | 7.6 | print the rail on its side for clean dovetail flanks |
| `switch_housing` | 1 | PLA grey | 3.1 | KCD1 21 × 15 mm cut-out |
| `phone_cradle` | 1 | **PLA ember** | 27.3 | print upright, tree supports under the slider only |
| wheel `hub` | 2 | **PLA ember** | ≈ 20 each | 5 mm D-bore, set screw onto the coupler |
| wheel `tire` | 2 | TPU 95A dark grey | ≈ 23 each | press over the hub |
| `hubcap` | 2 | PLA black | 2 | |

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
| M3 aluminium hex standoffs 5.5 AF, M-F | 12 | 0.052 g/mm | stacks: 65 mm = 40 + 25, 57 mm = 45 + 12, 58 mm = 45 + 12 + 1 mm washer |
| M3 screws / nuts, M2.5 for the IMU, M3 thumbscrew for the cradle | — | 18 total | |
| wiring (motor leads, 18 AWG power, I²C, divider 30 k / 10 k) | — | 25 | |
| iPhone 13 | 1 | 174 | 146.7 × 71.5 × 7.65 mm |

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
   first), switch housing and rocker on the left (lever faces rear), pack in the middle with the strap.
   Battery + -> switch -> 12 V bus -> VMOT (+ 100 µF) and buck IN; buck OUT -> ESP32 VIN.
   Divider 30 k / 10 k from the switched bus to GPIO34.
6. **Third standoffs** (58 mm) and the **top deck**; slide the cradle rail in, fit the end stops, slide
   the cradle on, and fit the thumbscrew from below.
7. **Wheels.** Couplers onto the motor shafts (flat), hubs onto the couplers, tires on, caps on. Check
   the track is 176 mm wheel centre to centre.
8. **Phone.** Drop the iPhone into the cradle screen-forward; the rear camera sits in the free top-left
   corner (seen from the back) and the Lightning port is accessible through the cup.
9. Run `BRINGUP.md`: `WHEELS_TEST` on a stand first, then `CALIBRATE_IMU`, then balance.

## Measure the real CoM and update the model

Printed parts rarely come out at the CAD mass (infill, glue, wiring). Measure, then feed the numbers back.

**Mass.** Weigh the complete robot with the phone (kitchen scale, 1 g), and each wheel separately.

**CoM height (knife edge).**
1. Remove the wheels (keep the couplers on). Lay the robot horizontally across a knife edge (a steel
   ruler on edge, or a triangular file) so the edge is **parallel to the axle** and the body points
   along the edge's normal.
2. Slide the robot until it balances. Mark the contact line on the side plate.
3. Measure from the motor shaft centre to the mark along the body's long axis: that is `h` (the CoM height
   above the axle, without wheels). The CAD value is 73 mm with the phone at the nominal 260 mm.

**Fore-aft CoM (balance trim).** Stand the robot on its wheels with the motors disabled (IDLE) on a flat
floor and find the angle at which it rests balanced (hold it lightly; it hovers there). Read the pitch in
Studio: `com_x = h · tan(pitch_rest)` (positive pitch_rest means the CoM is behind the axle). Either
slide the cradle forward by `Δx_phone = com_x · m_body / 174 g` (rail ±12 mm), or set
`pitch_trim_deg = pitch_rest`.

**Pitch inertia (optional, compound pendulum).** Hang the wheel-less robot upside-down from its motor
shafts on two knife edges (or two smooth rods) so it swings about the axle. Time 20 small swings:
`I_axle = m · g · h · T² / (4π²)` with T the period. The CAD value is 0.0177 kg·m².

**Update robot.yaml.** Write the measurements under `mass_properties.measured`:

```yaml
mass_properties:
  measured: {total_mass_kg: 1.29, com_height_m: 0.078, com_x_m: -0.001, pitch_inertia_about_axle_kg_m2: 0.0185, date: 2026-11-20}
```

Then bring the model in line. Either edit `P[...]` in `build_flamy.py` (component masses, infill,
`FLAMY_PHONE_Z` / `FLAMY_PHONE_X`) until `mass_properties.json` matches and re-run `export_models.py`,
or, for a quick check, pass `com_dz_m` / `com_dx_m` to `FlamySim(params=...)`. Re-run
`python3 robots/flamy/training/lqr.py` and `python3 robots/flamy/training/eval.py` to confirm that the gains still pass.
