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
| 8 | wheel-pair beam | PLA, 4 walls | 2 N20 pods each, pivot 4 mm above the axles |
| 16 | wheel hub | PLA | 3 mm D-bore for the N20 shaft |
| 16 | tyre, 56 x 20 mm chevron | TPU 95A | print without supports, 100 % infill |
| 1 set | electronics trays | PLA | ESP32-S3, 4x TB6612, MP1584, MPU-6050 |

Total printed mass is about 0.70 kg (CAD estimate: shell + 20 % infill model).

## Motors and wheels

Fit the 16 **N20 6 V 100 rpm** gearmotors (not 300 rpm: the sim stalls a 300 rpm N20 on the 60 mm
step, see `robots/rover/README.md`, design note 2).

1. Press each N20 into its pod on a wheel-pair beam, shaft outward. In each pair **both motors face
   the same way**, so the two motors of a channel are wired with the same polarity.
2. Push the hubs onto the D-shafts, then stretch the TPU tyres over the hubs (chevrons pointing
   forward at the top of the wheel on both sides).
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
