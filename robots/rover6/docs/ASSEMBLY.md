# Rover 6 assembly

Parts come from `cad/build_rover6.py` (open `cad/Rover6.FCStd`, one group per link; export each printed body to
STL from there). PLA unless noted, 0.2 mm layers, 3 walls, 20 % gyroid. Warm grey `#B9B3A8` for the tub, lid,
hatch, pod, mast, brackets, hip cradles and hip sleeves; ember `#FF5B1F` for the rockers, bogies, steering
saddles, head frame and hubs. Treads are TPU 95A.

The servo is the Feetech STS3215, 7.4 V variant (`robots/parts/sts3215`). It has no mounting ears: every mount
here is screwed to the servo case with ST2.0 x 6 self-tapping screws (2 mm, pan head) through the printed part
into the holes in the servo's faces. Drive them by hand and stop when the head seats; the case is plastic. The
depth of those holes is not confirmed from the datasheet, so try one screw first and use ST2.0 x 5 if it bottoms.

## 1. Print

| part | qty | notes |
|---|---|---|
| tub (`body_shell`) | 1 | print upside down; the two hip bearing seats (42 mm) must be round, so check them with a bearing before removing supports |
| lid + electronics hatch | 1 + 1 | |
| battery pod + ember end cap | 1 + 1 | fins up, no supports |
| mast + ember collar | 1 + 1 | vertical |
| phone head frame | 1 | ember; landscape, the screen opening faces the user (rear) |
| rocker | 2 | flat on the plate side; mirror one in the slicer for the right side. The hub bore is 30 mm for the hip sleeve |
| bogie + middle foot | 2 + 2 | mirror for the right side |
| steering saddle (`*_corner_collar`: plate + walls + beam + flange) | 4 | plate side down on the bed, no supports; 2 as modelled (left side) and 2 mirrored |
| hip cradle | 2 | plate side down, the two flanks up, no supports; the two are identical |
| hip sleeve (`hip_shaft`) | 2 | PETG, closed end down, 4 walls, no supports |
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

Each corner servo hangs output down from a printed saddle. The saddle is a plate on the servo's idler face (the
face with the two bus sockets, now on top) with walls down both long sides of the case and round its far end. A
beam at plate level joins it to a flange that lies on the outboard face of the pad at the end of the rocker or
bogie arm.

1. Set servo ids and the voltage limit first (docs/WIRING.md): 3 left front, 4 left rear, 5 right front, 6 right rear.
2. Press two M3 heat-set inserts into each saddle flange (from the face that meets the arm).
3. Bolt each saddle to its arm pad with 2 x M3 x 14 from the inboard side of the arm. Do this on the bench,
   before the rocker goes on the hip: the tub is in the way afterwards. The front corners' saddles are on the
   bogies, the rear corners' saddles on the rockers; the servo case points towards the hip.
4. Push the servo up into the saddle from below, output down, shaft end away from the hip. Fix it with
   4 x ST2.0 x 6 straight down through the plate, two beside the rear boss and two at the far end. All four
   heads are on top and open to a driver. Plug the bus leads in through the window in the plate.
5. Centre the servo (Setup -> Zero / `steer_check`) and push the horn onto the spline with one of its four holes
   pointing straight ahead; fix it with the M3 x 6 centre screw.
6. Screw the L bracket's top plate to the horn with 4 x M3 x 8 countersunk from below, wheel pointing straight
   ahead. Do this before the TT motor and the wheel go on the bracket: the screws are above the tyre.

## 4. Rockers, bogies and hips

1. Press a 6806 bearing into each hip seat in the tub.
2. Hip cradle: press 4 M3 heat-set inserts into the ends of the two flanks. Lay the hip servo in the cradle
   (idler face on the plate, the case between the flanks) and fix it with 4 x ST2.0 x 6 through the plate. Fit
   the horn with its M3 x 6 screw.
3. Put the cradle with its servo inside the tub (ids 1 left, 2 right), output towards the wall, the flank ends
   against the pad on the wall, and fix it with 4 x M3 x 10 from OUTSIDE the tub. The screw heads sit on the
   outer wall beside the hip boss, so do this before the rocker is fitted.
4. Centre the hip servo. Push the hip sleeve in from outside through the bearing until its closed end sits on
   the horn, and fix it with 4 x M3 x 8 through the sleeve's open 20 mm bore (a hex key reaches them).
5. Slide each rocker's hub onto the sleeve with the rocker level (bogie pivot 35 mm below the hip) and lock it
   with the 2 radial M3 x 8 self-tapping screws.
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
