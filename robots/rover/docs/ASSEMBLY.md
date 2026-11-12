# Rover — assembly

The mechanical source of truth is the parametric FreeCAD model `robots/rover/cad/build_rover.py`
(`freecadcmd robots/rover/cad/build_rover.py`), driven by the dimensions in `cad/rover_geometry.py`.
`python3 robots/rover/cad/export_models.py` regenerates the URDF, the MJCF and the `physical` /
`mass_properties` sections of `robot.yaml`. Wiring is in `WIRING.md`, first power-up in `BRINGUP.md`
(both in this folder).

![front 3/4](../cad/renders/rover_front34.png)
![side](../cad/renders/rover_side.png)

## Print

Export the parts from `Rover.FCStd` (one body per part) to STL/3MF.

| qty | part | material | notes |
|---|---|---|---|
| 1 | body tub | PLA, warm grey `#B9B3A8` | 380 x 180 x 70 mm; print upside down, 3 walls, 20 % gyroid |
| 1 | lid + 2 hatches | PLA | battery bay at the rear, electronics tray in the middle |
| 1 | front mast + phone cradle | PLA (cradle in ember `#FF5B1F`) | cradle tilts the phone 12 deg down |
| 4 | inverted-V bogie | PLA, 4 walls, 40 % infill | carries the F688ZZ bearing at the apex |
| 8 | dual carrier | PLA, 4 walls | TT motor mount plate + 2 roll tubes on the axle line; one part fits all 8 |
| 16 | wheel hub | PLA | symmetric, 5.4 mm double-D boss each side for the TT shaft |
| 16 | tyre, 56 x 20 mm chevron | TPU 95A | print without supports, 100 % infill |
| 1 set | electronics trays | PLA | ESP32-S3, 4x TB6612, MP1584, MPU-6050 |

Total printed mass is about 0.70 kg (CAD estimate: shell + 20 % infill model).

## Motors and wheels

Fit the 8 **TT gear motors, 1:120, dual shaft** (not the 1:48 ones: too weak here, see
`robots/rover/README.md`, design note 2). One motor drives both tyres of a dual set.

1. Bolt each motor to a dual carrier with 2 x M3 x 25 + nyloc: nub face against the plate, nub in the small
   hole, motor can up, the roll tubes fore and aft of the gearbox. Press two 3x5x3 bushings into the tube
   that will face the bogie apex.
2. Stretch the TPU tyres over the hubs (chevrons pointing forward at the top of the wheel on both sides), push a
   hub onto each shaft stub and fix it with an M2.5 x 12 screw into the shaft end.
2b. Slide the carrier's tube over the roll pin in the bogie leg boss and retain it with a washer and e-clip.
3. Solder about 15 cm leads to each motor and route them inside the beam to the pair pivot.
4. Hang each pair beam on its bogie leg: 4x8 mm oilite bushing + M4 pin. It must swing freely
   (limit +-32 deg).
5. Mount each bogie on the body side: M8 shoulder bolt through the F688ZZ flanged bearing. It must
   swing freely (limit +-35 deg). Leave enough lead slack at the pivots for the full swing.

## Body

1. Electronics tray: ESP32-S3-DevKitC-1, 4x TB6612FNG carriers, MP1584 buck, MPU-6050 (38 mm left of
   centre, x forward, z up).
2. Rear battery bay: 2S 18650 pack with BMS (95 g), KCD1 rocker switch on the rear face.
3. Front mast and cradle; the iPhone sits portrait, **rear camera forward**, screen back/up.
4. Two warm-white 5 mm LEDs as headlights (optional).

## Check

- Total mass close to 1.73 kg with the phone (CAD). Weigh it and fill `mass_properties.measured`.
- Every bogie and pair beam swings by hand with no binding (setup step "Check bogies swing freely").
