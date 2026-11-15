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
| 1 | belly shell (170 mm round, 55 mm tall) | PETG or PLA | 3 walls, 20 % gyroid; rail slots and a cover window under each coxa servo, six deck posts |
| 1 | lid | PETG or PLA | |
| 1 | deck (136 mm disc) | PETG or PLA | print top face down, pads up; screwed to the six coxa servos and the six posts; MPU-6050 at the body centre |
| 1 | belly pod (32 mm) | PETG or PLA | holds the 3S battery |
| 6 | coxa saddle (`coxa_bracket`) | PETG, 4 walls, 40 % infill | print upside down (horn plate on the bed), no supports |
| 6 | femur (80 mm) | PETG, 4 walls | print on its side with supports under the upper fork plate and cheek |
| 6 | tibia (120 mm to the tip) | PETG, 4 walls | print on its side with supports under the upper fork plate |
| 6 | foot cap (8 mm sphere) | TPU 95A | |
| 1 | bumper band | TPU 95A, ember `#FF5B1F` | |
| 1 | phone cradle + pedestal | ember PLA | landscape, tilt -20..+35 deg (15 deg default), M3 thumbscrew hinge |

About 0.45 kg of filament.

## Legs

Six identical legs, one every 60 deg (leg N at yaw 30 + 60 N deg; front is between legs 5 and 0).

1. Set every servo's ID **before** it goes into a leg (`WIRING.md`, "Servo IDs"): ID = leg x 3 + joint + 1.
2. Centre each servo (position 2048) before fitting a horn, so joint zero = the leg stretched flat and
   straight (that is the pose `BRINGUP.md` checks).
3. The servo (Feetech STS3215, 12 V variant) has no mounting ears. It is fixed with ST2.0 self-tapping screws
   (2 mm, pan head) into the holes in its two faces. Drive them by hand and stop when the head seats. The depth
   of those holes is not confirmed from the datasheet: try one screw first and use one 1 mm shorter if it
   bottoms.
4. Tibia servo into the femur: slide it into the band from the knee end, shaft end last, output (horn) side on
   the leg's +y side, and fix it with 2 x ST2.0 x 6 through each cheek (4 in all, from the two sides).
5. Femur servo into the coxa saddle: push it up into the band from below and fix it the same way (4 x ST2.0 x 6).
6. Fit a horn on each servo's spline (M3 x 6) and a rear horn on the rear boss of each femur and tibia servo.
   Bolt the femur fork to the femur servo's two horns and the tibia fork to the tibia servo's two horns
   (4 x M3 x 8 through each fork plate), with the leg stretched straight.
7. Bolt the coxa saddle's plate under the coxa horn with 3 x M3 x 8 countersunk from below (after step 2 of
   "Body").
8. Route each leg's bus lead from the tibia servo's sockets along the femur to the femur servo and into the
   body, with a loop at every joint.

## Body

1. Belly pod: 3S 18650 pack (>= 15 A cells), fuse, switch, XT30.
2. Coxa servos: stand the six servos on the belly floor, output down through the 22 mm holes, each with its two
   screw rails in the floor slots and the case pointing at the centre. Lay the deck on them (pads down, on the
   servos' idler faces) and fix it with 4 x ST2.0 x 10 per servo from above, then with 6 x M3 x 10 into the
   floor posts. Bring each servo's bus leads up through its deck window. Fit the coxa horns from below.
3. Deck: ESP32-S3-DevKitC-1, bus servo adapter, MP1584 buck, power distribution board (3 branches). They cover
   some of the deck screws, so they go on after step 2.
4. Bumper band, lid, cradle pedestal, phone cradle.

## Check

- Total mass close to 2.01 kg with phone (CAD); fill `mass_properties.measured`.
- Stretched flat, all six foot tips lie on a 630 mm circle.
