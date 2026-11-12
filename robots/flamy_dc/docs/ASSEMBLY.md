# Flamy 1 (TT DC) — assembly

Flamy 1 is the TT DC gear-motor Flamy. It shares the phone head, kickstand, firmware sources and protocol
with Flamy 2 (the stepper robot, `robots/flamy`); the chassis, motors, driver, battery and wheels differ.

CAD: `freecadcmd` builds it headless from the shared script, then the exporter writes this package's
URDF / MJCF numbers:

```bash
FLAMY_DRIVE=tt freecadcmd robots/flamy/cad/build_flamy.py     # -> robots/flamy_dc/cad/Flamy_TT.FCStd, flamy_tt.step, meshes/
FLAMY_DRIVE=tt python3 robots/flamy/cad/export_models.py      # -> mjcf/flamy.xml, urdf/, robot.yaml physical + mass
FLAMY_DOC=robots/flamy_dc/cad/Flamy_TT.FCStd freecadcmd robots/flamy/cad/check_interference.py
```

![front](../cad/renders/flamy_dc_front34.png)

CAD result: **980 g** with an iPhone 13 in a 33 g cover, centre of mass 100 mm above the axle and 0.4 mm
ahead of it, 293 mm
tall to the top of the phone (landscape), wheels 66 mm on a 155.5 mm track.

## Layout

| level (z above axle) | what |
|---|---|
| −14 … 36 mm | printed PETG U-chassis, 58 mm deep: bottom deck + two 2 mm motor plates; TT motors upright on the inner faces, standing on the deck |
| −11 … 10 mm | 2 × 18650 holder (77 × 41 × 21) flat on the bottom deck between the gearboxes |
| +14 mm | MPU-6050 on a printed bridge over the battery |
| +11 … 84 mm, 4–32 mm behind the decks | kickstand: an MG90S (axis along y at x −52, z +30) in a PETG bracket hanging under the electronics deck; 49 mm leg stowed pointing up behind the stack |
| 145 mm, 37 mm behind the top deck | rear guard: TPU-sleeved bar on two raked PETG arms under the two rear top-deck standoff screws |
| 59 mm | electronics deck: ESP32 on sockets, DRV8833, 5 V buck (right), kill switch (left) |
| 92 mm | top deck: neck base on slotted screws, 6 V servo regulator (left) |
| 95–218 mm | neck (pan + tilt) and the detachable phone holder — see `robots/flamy/docs/HEAD_AND_DRIVES.md` |

**Why the chassis is short and the servo hangs high.** With 66 mm wheels a 76 mm deep deck 21 mm under the
axle touches the floor at 18° of lean, and a servo on the bottom deck at 22°. The robot could then neither
rest on its stand nor fall onto its bumper. Now nothing but tyres, stand foot and bumper touches the floor up
to about 50° of lean either way.

## Kickstand

Every servo on Flamy 1 is an MG90S, the kickstand's too. An MG90S stalls at 0.216 N·m (6 V), far less than it
takes to lift this body off the floor. So the kickstand only **parks** the robot. It does not catch a fall and
there is no get-up from the back.

- Servo axis at x −52, z +30 mm, in a bracket behind the decks. Leg 49 mm from the axis to the centre of the
  Ø12 mm TPU foot pad.
- Stand joint `q`: 0 = stowed (leg pointing up behind the stack, pad 0.3 mm off the bracket's stow-rest fingers),
  166° = down, both arms on the bracket's stop bar.
- Down, the robot leans back **9°** onto the pad. The leg then stands 6° past vertical: the foot is 5 mm ahead
  of the servo axis and the floor force (2.9 N) pushes the leg into the stop bar (0.015 N·m, 0.9 N on the bar).
  The servo holds nothing in the static calculation and 0.003 N·m in the simulator.
- Parked, the foot is 51 mm behind the axle. The robot tips forward after 9.0° and backward after 13.2°.
- The lean is 9° and not more because the TT motors have to stand the body up from it: in the simulator they
  manage from 11° and not from 14°.
- A leg that stops short of the bar by up to 40° still loads the servo with less than 0.07 N·m
  (`cad/mass_properties.json` → `stand.parking.short_of_stop`).

Sequences, parts and the hand check are the same as on Flamy 2: `robots/flamy/docs/ASSEMBLY.md`, "Rear
kickstand". Differences: the bracket hangs under the electronics deck (2 × M3 × 10 with nuts at x −31, y ±28,
beside the cable slot, no inserts in a floor plate), stowed is servo angle 7° = 578 µs and down is 173° = 2422 µs.

![parked on the leg](../cad/renders/flamy_dc_stand_side.png)
![servo, bracket and leg, stowed](../cad/renders/flamy_dc_stand_servo.png)
![the leg on its stop, parked](../cad/renders/flamy_dc_stand_servo_parked_side.png)

## TT motor seat

Dimensions used (standard yellow TT motor, 1:48):

| | |
|---|---|
| Gearbox | 22.3 wide × 18.7 thick, 64.4 mm overall with the motor can |
| Output shaft | Ø5.5 with 3.7 mm flats, 9.1 mm long, 11.0 mm above the gearbox end |
| Mounting holes | 2 × Ø2.8–3.0 (M3), 17.5 mm apart, 20.1 mm above the shaft |
| Locating nub | Ø4.4, 11.0 mm above the shaft |

1. Stand the gearbox on the bottom deck between the two rails on the inside of the side plate: shaft
   through the 14 mm hole, nub in its 5.4 mm hole, screw tab down through the slot in the deck, motor can up.
2. Two M3 × 25 screws through plate and gearbox, nuts on the inside, tighten.
3. Push the wheel onto the shaft from outside. Its hub passes through the plate and seats on the gearbox,
   leaving the tyre about 1.5 mm off the plate. The hub is modelled 3.5 mm proud of the tyre (one vendor
   drawing): measure yours, and leave the wheel 1 mm out if it is shorter.

## Parts that differ from Flamy 2

| item | qty | note |
|---|---|---|
| TT DC gear motor 1:48, 3–6 V | 2 | 30.6 g, 0.8 kgf·cm stall and 200 rpm at 6 V |
| 65 mm TT wheel | 2 | rubber tyre on a plastic rim, double-D hub |
| DRV8833 breakout (or TB6612FNG) | 1 | on two header sockets |
| 2 × 18650 + holder 77 × 41 × 21 | 1 | 7.4 V |
| M3 standoffs | 8 | 70 mm (40 + 30 stacked) under the electronics deck, 30 mm under the top deck; hole pattern 50 × 94 mm |
| M3 × 25 + nut | 4 | motors |

Printed: `chassis` (PETG, 45 g, 3 perimeters), `imu_pedestal` bridge (PLA, 6 g), `deck_electronics`,
`deck_top`, `switch_housing`, the kickstand: `stand_leg` (PETG, 12 g), `stand_foot_pad` (TPU, 3 g), `stand_bracket`
(PETG, 22 g, with the stop bar and the stow-rest fingers; one M3 heat-set insert in the idler cheek),
`stand_spacer_clip`, the rear guard (`rear_guard_frame` PETG 13 g, `rear_guard` TPU sleeve 7 g), the bumper, and
the head parts. Bought for the kickstand: one more MG90S (three in all), M3 × 14 idler screw, 2 × M3 × 10 + nuts,
2 × M3 × 12 for the rear top-deck standoffs.

Assembly order: motors into the chassis → battery holder (2 × M3) and IMU bridge → 70 mm standoffs →
electronics deck with the kickstand bracket and servo under it (wire it now, `WIRING.md`) → leg → 30 mm
standoffs → top deck with the rear guard under its two rear screws, and head → wheels → bumper.
