# Crab — assembly

The mechanical source of truth is the parametric FreeCAD model `robots/crab/cad/build_crab.py`
(`freecadcmd robots/crab/cad/build_crab.py`). `python3 robots/crab/cad/export_models.py` regenerates the
URDF, the MJCF and the `physical` / `mass_properties` sections of `robot.yaml`. Wiring and servo IDs are
in `WIRING.md`, first power-up in `BRINGUP.md` (both in this folder).

![front 3/4](../cad/renders/crab_front34.png)
![top, stretched](../cad/renders/crab_top.png)

## Print

| qty | part | material | notes |
|---|---|---|---|
| 1 | belly shell (170 mm round, 55 mm tall) | PETG or PLA | 3 walls, 20 % gyroid |
| 1 | lid / deck | PETG or PLA | MPU-6050 at the body centre |
| 1 | belly pod (32 mm) | PETG or PLA | holds the 3S battery |
| 6 | coxa bracket | PETG, 4 walls, 40 % infill | coxa servo axis at r = 70 mm |
| 6 | femur (80 mm) | PETG, 4 walls | idler bearing on the back |
| 6 | tibia (120 mm to the tip) | PETG, 4 walls | |
| 6 | foot cap (8 mm sphere) | TPU 95A | |
| 1 | bumper band | TPU 95A, ember `#FF5B1F` | |
| 1 | phone cradle + pedestal | ember PLA | landscape, tilt -20..+35 deg (15 deg default), M3 thumbscrew hinge |

About 0.45 kg of filament.

## Legs

Six identical legs, one every 60 deg (leg N at yaw 30 + 60 N deg; front is between legs 5 and 0).

1. Set every servo's ID **before** it goes into a leg (`WIRING.md`, "Servo IDs"): ID = leg x 3 + joint + 1.
2. Centre each servo (position 2048) before fitting a horn, so joint zero = the leg stretched flat and
   straight (that is the pose `BRINGUP.md` checks).
3. Coxa servo into the bracket on the body (axis +z), femur servo (axis -y, + lifts the thigh), tibia
   servo (axis +y, + folds the shank down). Back each joint with its M3 idler bearing / shoulder screw.
4. Route each leg's bus lead along the femur to the body with a loop at every joint.

## Body

1. Belly pod: 3S 18650 pack (>= 15 A cells), fuse, switch, XT30.
2. Deck: ESP32-S3-DevKitC-1, bus servo adapter, MP1584 buck, power distribution board (3 branches).
3. Bumper band, cradle pedestal, phone cradle.

## Check

- Total mass close to 2.01 kg with phone (CAD); fill `mass_properties.measured`.
- Stretched flat, all six foot tips lie on a 630 mm circle.
