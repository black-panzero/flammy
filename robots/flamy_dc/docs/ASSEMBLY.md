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
| +10 … 57 mm, rear | kickstand servo (DS3218MG) hanging under the electronics deck; 120 mm leg stowed up the back, leaning back |
| 59 mm | electronics deck: ESP32 on sockets, DRV8833, 5 V buck (right), kill switch (left) |
| 92 mm | top deck: neck base on slotted screws, 6 V servo regulator (left) |
| 95–218 mm | neck (pan + tilt) and the detachable phone holder — see `robots/flamy/docs/HEAD_AND_DRIVES.md` |

**Why the chassis is short and the servo hangs high.** With 66 mm wheels a 76 mm deep deck 21 mm under the
axle touches the floor at 18° of lean, and a servo on the bottom deck at 22°. The robot could then neither
rest on its stand nor fall onto its bumper. Now nothing but tyres, stand foot and bumper touches the floor up
to about 50° of lean either way.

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
`deck_top`, `switch_housing`, the kickstand leg (PETG, 22 g) and its bracket (PETG, 10 g, bolts up into the
electronics deck), the bumper, and the head parts.

Assembly order: motors into the chassis → battery holder (2 × M3) and IMU bridge → 70 mm standoffs →
electronics deck with the kickstand servo bracket under it (wire it now, `WIRING.md`) → leg → 30 mm
standoffs → top deck and head → wheels → bumper.
