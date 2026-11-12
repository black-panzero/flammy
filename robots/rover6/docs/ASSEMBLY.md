# Rover 6 assembly

Parts come from `cad/build_rover6.py` (open `cad/Rover6.FCStd`, one group per link; export each printed body to
STL from there). PLA unless noted, 0.2 mm layers, 3 walls, 20 % gyroid. Warm grey `#B9B3A8` for the tub, lid,
hatch, pod, mast, brackets and bosses; ember `#FF5B1F` for the rockers, bogies, steering collars, head frame and
hubs. Treads are TPU 95A.

## 1. Print

| part | qty | notes |
|---|---|---|
| tub (`body_shell`) | 1 | print upside down; the two hip bearing seats (42 mm) must be round, so check them with a bearing before removing supports |
| lid + electronics hatch | 1 + 1 | |
| battery pod + ember end cap | 1 + 1 | fins up, no supports |
| mast + ember collar | 1 + 1 | vertical |
| phone head frame | 1 | ember; landscape, the screen opening faces the user (rear) |
| rocker | 2 | flat on the plate side; mirror one in the slicer for the right side |
| bogie + middle foot | 2 + 2 | mirror for the right side |
| steering collar (with bridge) | 4 | 2 per rocker/bogie side; mirror pairs |
| L bracket (horn plate + motor mount plate) | 4 | horn plate down on the bed |
| drum hub | 6 | web side down (the side with the shaft boss) |
| tread | 6 | TPU 95A, 2 walls + 25 % gyroid |

## 2. Wheels and motors

1. Press each tread onto its hub (the hub's open side faces outboard, the web and shaft boss face the motor).
2. Use the 1:120 dual-shaft TT motors. Put each motor upright (motor can up) against its mount plate with the
   locating nub in the plate's small hole and the nub face against the plate, and fix it with 2 x M3 x 25 + nyloc.
   Corner wheels: the plate is the L bracket's leg. Middle wheels: the plate is the bogie foot.
3. Push the encoder disc onto the inner shaft stub (it passes through the plate) and screw the opto sensor to the
   plate so the disc runs in its slot without touching.
4. Push the hub boss onto the outer shaft stub (double-D) and fix it with the M2.5 screw from the open side of
   the drum. The drum must clear the motor's strap clip by about 1.5 mm.

## 3. Steering corners

1. Set servo ids first (docs/WIRING.md): 3 left front, 4 left rear, 5 right front, 6 right rear.
2. Centre each servo (Setup -> Zero / `steer_check`), fit the aluminium disc horn, then screw the C bracket's
   top plate to the horn with the wheel pointing straight ahead.
3. Drop the servo into its collar (ears on the collar), output down. The front corners' collars are on the
   bogies and the rear corners' collars on the rockers.

## 4. Rockers, bogies and hips

1. Press a 6806 bearing into each hip seat in the tub.
2. Mount each hip servo inside the tub (ids 1 left, 2 right), output through the wall. Fit the aluminium shaft +
   horn adapter to its horn so the shaft runs in the bearing.
3. Centre the hip servos and slide each rocker's hub onto its shaft with the rocker level (bogie pivot 35 mm below
   the hip). Clamp it with the M3 screws.
4. Press two F688ZZ bearings into each bogie hub and bolt the bogie to the rocker's front end with the M8 x 35
   shoulder bolt. It must swing freely to +-35 deg.

## 5. Body, mast and head

1. Electronics tray, ESP32-S3, 3 x TB6612, bus buffer, buck and IMU as in docs/WIRING.md.
2. Battery pack into the rear pod; leads through the deck grommet.
3. Mast on the lid (USB cable for the phone inside the tube), head frame on the mast top with the M6 pin, tilted
   8 deg nose-down. The phone goes in landscape, camera side forward, from the top slot.

## 6. Check

- On a flat floor all six wheels touch with the hips at 0 deg; the bogies should sit near 0 deg.
- CoM: lift the rover by the two hip bosses. It should hang level with the nose very slightly down (CAD: 6.5 mm
  ahead of the hips).
