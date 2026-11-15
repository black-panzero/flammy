# Rover 6

The third Perceptx rover: six flat, thick drum wheels on a rocker-bogie (Curiosity / Sojourner layout), with
**servo-driven hips** where the rockers meet the body and **four steered corners**. An iPhone 13 rides in a
landscape head on a tall mast; the rear camera looks forward and the screen shows the face to the user behind it.

![front 3/4](cad/renders/rover6_front34.png)

| | |
|---|---|
| ![side](cad/renders/rover6_side.png) | ![80 mm step](cad/renders/rover6_step.png) |
| ![turn in place](cad/renders/rover6_spin.png) | ![rocks](cad/renders/rover6_rocks.png) |
| ![rear 3/4](cad/renders/rover6_rear34.png) | ![bow move](cad/renders/rover6_bow.png) |

## Concept

Per side, a **rocker** turns on a **hip** at the body side. The hip is an STS3215 serial bus servo inside the
tub; its horn drives the rocker through a printed 30 mm sleeve that runs in a 6806 thin bearing in the wall. The
rocker's front arm carries a passive **bogie**, and its rear arm carries the rear **steering corner**. The bogie
carries the fixed middle wheel and the front steering corner. Each corner is an STS3215 with its output pointing
down through the wheel centre and a printed L bracket hanging the wheel and its motor from its horn, so steering
on the spot doesn't scrub.
Each wheel is an 80 x 46 mm drum with a flat TPU tread and 1 mm chevron grousers. It sits on the output shaft of a
yellow TT gear motor (dual shaft, 1:120) that stands upright on the inboard side of the wheel: the corner motors
hang from the steering brackets and steer with their wheels, the middle motors bolt to the bogie feet. The motor's
inner shaft stub carries a 20-slot encoder disc. The motor model is `robots/parts/tt_motor/`.

The servo model is `robots/parts/sts3215` (sources and the dimension table are in its README); Rover 6 uses the
**7.4 V 19.5 kg cm variant**. The real servo has no mounting ears. It is screwed through 2 mm self-tapping holes in
its output face and in the opposite (idler) face, so the mounts are:

- **Steering saddle** (4, part `*_corner_collar`). The servo hangs output down. A printed plate sits on its idler
  face, now on top, fixed with 4 x ST2.0 x 6 driven straight down from above. Walls run down both long sides of
  the case and round its far end and take the side loads. A beam at plate level joins the saddle to a flange
  on the outboard face of the pad at the end of the rocker or bogie arm (2 x M3 x 14 through the arm into
  heat-set inserts). The plate has a window for the servo's board cover and its two bus plugs. Printed plate
  side down, no supports.
- **Hip cradle** (2). A U-shaped part: a plate on the servo's idler face (4 x ST2.0 x 6, on the bench) and two
  flanks along the case sides that reach a pad on the inside of the tub wall. 4 x M3 x 10 from outside the tub
  go through the wall into heat-set inserts in the flank ends. Printed plate side down, no supports.
- **Hip sleeve** (2, part `hip_shaft`). A printed 30 mm tube with a closed end. The closed end bolts to the hip
  horn with 4 x M3 x 8, reached through the open 20 mm bore. The tube is the journal in the 6806 bearing and
  carries the rocker hub (2 radial M3).
- **L bracket.** Its top plate bolts to the steering horn with 4 x M3 x 8 countersunk from below.

`freecadcmd robots/rover6/cad/check_collisions.py` moves the left side through hip +-35, bogie +-35 and steering
+-70 deg and reports every overlap between a servo or mount and its neighbours.

The hip sits at the rocker's load-split point, 150 mm from its single wheel and 75 mm from the bogie pivot. The
bogie pivot sits midway between its two wheels, so all six wheels carry the same load on flat ground.

What the six servos add (the "more DOF"):

- **Virtual differential.** Curiosity couples its two rockers with a differential bar over the body, so the body
  rides at their average. Here the two hip servos do it in software: they hold only the common mode
  (q_left + q_right) / 2 and leave the difference free (`Rover6Sim._physics_step`).
- **Level deck.** The common mode follows a body-pitch loop (`level_gain`, `hip_trim_deg`). On the 20 deg ramp
  the deck, mast and phone stay level within the 35 deg hip range.
- **Body language.** Ten moves pitch the body (nod, bow, sleepy), roll it on the rockers (sway, shimmy), or use
  the steering (hello waves the front-left wheel, shake / look / spin turn on the spot).
- **Ackermann steering about the middle axle.** Arcs and turning in place need no skidding: the corners swing to
  +-42.6 deg and the rover spins about its centre. The wheels wait (speed scaled down) while a corner is more than
  12 deg off its target.

| | |
|---|---|
| mass (CAD) | **2.13 kg** (body + phone + battery + 2 hip servos 953 g, 2 rockers x 116 g incl. the rear steering servo, 2 bogies x 124 g incl. the front steering servo and the middle TT motor, 4 corner brackets x 48 g incl. TT motor, 6 wheels x 84 g) |
| CoM | 6.1 mm ahead of the hips, **116 mm above the ground** |
| size | 380 x 400 x 386 mm (L x W x H, to the top of the phone head); body 260 x 180 x 80 mm |
| wheels | 80 mm x 46 mm flat drums, TPU 95A tread with 1 mm chevron grousers, deep-dish PLA hub: web and shaft boss on the motor side, open outboard |
| wheelbase / track | 300 mm (middle wheel under the hips) / 354 mm |
| suspension | hips 125 mm above the ground (+-35 deg, servo); bogie pivots 90 mm up, 75 mm ahead of the hips (+-35 deg, passive); steering +-70 deg |
| ground clearance | 70 mm under the body |
| speed | 0.35 m/s default (`max_speed_mm_s`); no-load 0.38 m/s at 6 V, about 0.46 m/s from the 2S pack |
| servos | 6 x Feetech STS3215, 7.4 V 19.5 kg cm variant (1.91 N m stall, 5.45 rad/s no-load, 2.5 A stall, all at 7.4 V), one half-duplex bus: ids 1-2 hips, 3-6 steering |

All dimensions live in `cad/rover6_geometry.py`. `ROVER6_BOGIE=rear` builds Curiosity's way round (bogie behind)
for comparison (design note 1).

## Files

| path | what |
|---|---|
| `cad/rover6_geometry.py` | parameters, kinematic tree and the Ackermann kinematics, shared by CAD, URDF, MJCF and the sim |
| `cad/build_rover6.py` | FreeCAD headless model: `freecadcmd robots/rover6/cad/build_rover6.py` writes `Rover6.FCStd`, `mass_properties.json`, `meshes/*.stl` and scratch `cad/build/` (a few minutes) |
| `cad/check_collisions.py` | `freecadcmd robots/rover6/cad/check_collisions.py`: interference check of every servo and servo mount through the joint ranges |
| `cad/export_models.py` | `python3 robots/rover6/cad/export_models.py` writes `urdf/rover6.urdf`, `mjcf/rover6.xml`, `mjcf/scene.xml` (+ `rough.hfield`, `terrains.json`), and the `physical` / `mass_properties` sections of `robot.yaml` (`--estimate` works without the CAD) |
| `cad/render.py` | `python3 robots/rover6/cad/render.py [front34 side top rear34 front step rocks spin bow]` |
| `urdf/rover6.urdf` | flat URDF (`check_urdf` passes): 15 links, 8 revolute (2 hips, 2 bogies, 4 steering) + 6 continuous wheels, `imu_link`, `phone_camera_link` (+ optical frame) |
| `mjcf/scene.xml` | MuJoCo: robot plus 5 terrain lanes (flat, rough heightfield, rocks, 80 mm step, 20 deg ramp) |
| `sim/rover6_sim.py`, `sim/rover6_moves.py` | `Rover6Sim`, the virtual firmware (SIM_INTERFACE.md), and the 10 moves |
| `training/rover6_eval.py` (+ `training/jobs.py`: Studio jobs `eval`, `terrain_sweep`) | acceptance scenarios: `sim_results.md` / `sim_results.png` |
| `ui/instrument.js` | Live instrument: side view (rockers, bogies, wheels) + top view (steering, turning centre, hip dials) |

Joints (manifest order): `left_rocker`, `right_rocker` (hips, axis -y, **+ = nose up**), `left_bogie`, `right_bogie`
(axis -y, + = nose up), `left_front_steer`, `left_rear_steer`, `right_front_steer`, `right_rear_steer` (axis +z
through the wheel centre, **+ = wheel points left**). Wheels: `<side>_wheel_1` front, `_2` middle, `_3` rear.

## Simulation results (MuJoCo, `training/rover6_eval.py`)

All 16 scenarios pass (full table: `sim_results.md`).

| scenario | ok | wheels in contact (mean / p10) | pitch deg | tracking |
|---|---|---|---|---|
| flat drive 0.3 m/s | yes | 1.00 / 1.00 | 0 .. +1.8 | 0 % |
| turn in place 1 rad/s | yes | 0.85 / 0.67 | +-0.2 | 1 % (1.00 rad/s) |
| arc 0.25 m/s, 0.7 rad/s | yes | 0.88 / 0.67 | | 2 % |
| rough heightfield 0.25 m/s | yes | 0.98 / 0.83 | -4.0 .. +6.8 | 5 % |
| scattered rocks 0.25 m/s | yes | 0.93 / 0.83 | -5.1 .. +6.1 | 9 % |
| **80 mm step (one wheel diameter)** | **yes (4.3 s)** | 0.95 / 0.83 | -8.6 .. +15.5 | |
| 20 deg ramp (deck held level) | yes | 1.00 / 1.00 | 0 on the slope, +-9 at the ends | 9 % |
| 10 moves, parked | 10/10 done, no falls | 0.89 / 0.67 | -8.8 .. +16.6 | |
| rough, rocks, step, ramp at tyre mu 0.8 and 0.7 | all yes | | | |

## Design notes (what the simulation changed)

1. **Bogie in front (Sojourner's way round), not behind (Curiosity's).** In the first (estimated-mass) model with the bogie behind, the front and
   middle wheels climbed the 80 mm step, but the rear wheel stalled at the face every time, even with
   60 mm steps, 100 mm wheels, bogie pivots 20 mm higher or lower, or tyre mu 1.3. The cause is the reaction
   torque of the middle and rear motors on the bogie. Both wheels' motors are mounted on it, so driving forward
   pitches the bogie nose-up and presses the trailing rear wheel down (about +2 N at stall). Meanwhile its only
   lift is wall friction from the pull of the four wheels already on top, which slip. Driving the same model
   backwards (bogie leading) climbed 80 mm at once. With the bogie in front, the same reaction lifts the front
   wheel into the step, and the last wheel up is the rocker's single wheel, pushed by nothing but pulled by the
   rocker. That layout climbs 80 mm at mu 1.0, 0.8 and 0.7 with the CAD masses.
2. **TT motors: the 1:120 ratio, with encoder discs.** The usual 1:48 TT motor (200 rpm, 0.078 N m stall at 6 V)
   stalls at the 80 mm step: 6 x 0.078 N m on 40 mm wheels is under 12 N of push for a 21 N rover. The 1:120
   version in the same housing (about 90 rpm, 0.19 N m) climbs it and still does 0.38 m/s no-load at 6 V.
   Open-loop duty (speed / no-load speed) gives too little torque at low speed to push a wheel up a face, so each
   motor has a 20-slot disc on its inner shaft stub and a slotted opto sensor: 40 edges per wheel turn (6.3 mm
   each), speed from the time between edges, direction from the command. The sim models exactly that
   (`_encoder_speeds`), and the speed PI (`WHEEL_KP`, `WHEEL_KI`) gives a blocked wheel full torque.
3. **Hip "climb assist" was tried and removed.** Rotating both hips to lift a stuck wheel only pitches the body:
   the common mode has nothing to push against but the body's own inertia. A forced left/right difference
   reared the rover up to -47 deg and tipped it. The hips stay a differential + leveller; the bogie-first layout
   is what climbs.
4. **Steering waits, the yaw loop only trims.** Feeding the gyro yaw-rate PI into the steering geometry made the
   corners flip near +-90 deg in tight arcs (stall). Now the steering follows the commanded (v, w) only, picks
   the axle direction closest to its current angle, and the gyro PI trims the wheel speeds left/right.
5. **Hello waves; it doesn't lift.** Lifting the front-left wheel needs the body supported by the other five, and
   with the bogie in front the CoM sits on the edge of that support. The hello move leans back, rolls a little
   and waves the front-left wheel with its steering servo instead.

## BOM (per robot)

| qty | part | notes | mass |
|---|---|---|---|
| 6 | TT gear motor **1:120**, **dual shaft**, 3-6 V (yellow) | upright beside each wheel; not the 1:48 one (design note 2) | 30.6 g |
| 6 | 20-slot encoder disc + slotted opto speed sensor (LM393 module) | on each motor's inner shaft stub | 3 g |
| 12 | M3 x 25 screw + nyloc nut | 2 per motor | |
| 6 | Feetech STS3215 serial bus servo, 7.4 V 19.5 kg cm variant, with its 25T horn | 2 hips, 4 steering corners; model `robots/parts/sts3215` | 55 g |
| 24 | ST2.0 x 6 self-tapping screw, pan head | 4 per servo, mount to servo case | |
| 16 | M3 heat-set insert | 2 per steering saddle, 4 per hip cradle | |
| 8 + 8 | M3 x 14, M3 x 10 screw | arm to saddle; tub wall to hip cradle | |
| 16 + 8 | M3 x 8 countersunk, M3 x 8 cap screw | L bracket to steering horn; hip sleeve to hip horn | |
| 4 | M3 x 8 self-tapping screw | rocker hub to hip sleeve | |
| 3 | TB6612FNG dual H-bridge | one channel per wheel | 2 g |
| 1 | half-duplex servo bus buffer (74HC126) or Feetech URT-1 | ESP32 UART -> STS bus | 3 g |
| 1 | ESP32-S3-DevKitC-1 N16R8 | BLE + Wi-Fi, FWP1 | 9 g |
| 1 | MPU-6050 (GY-521) | on the electronics tray | 2.5 g |
| 1 | 2S1P 18650 pack, 7.4 V 3000 mAh, with BMS | rear battery pod; also powers the servos directly | 95 g |
| 1 | MP1584 buck 7.4 to 5 V 3 A | logic + phone top-up | 3 g |
| 1 | KCD1 rocker switch | main power, rear face | 3 g |
| 2 | 6806-2RS thin bearing 30x42x7 | hip bearings in the body wall | 14 g |
| 4 | F688ZZ flanged bearing 8x16x5 | 2 per bogie pivot | 4 g |
| 2 | M8 x 35 shoulder bolt + nyloc | bogie pivots | 14 g |
| 6 | M2.5 x 12 self-tapping screw + washer | hub boss onto the TT shaft, from the open side of the drum | |
| 2 | warm-white 5 mm LEDs | headlights | |
| 6 | printed TPU 95A flat treads (80 x 46) + PLA drum hubs | | 85 g per wheel |
| 1 set | printed PLA: tub, lid, hatch, battery pod, mast, ember head frame, 2 rockers, 2 bogies, 4 steering saddles, 2 hip cradles, 2 hip sleeves (PETG), 4 L brackets | warm grey `#B9B3A8`, ember `#FF5B1F` | |
| 1 | iPhone 13 | 146.7 x 71.5 x 7.65, 174 g, landscape | 174 g |

Wiring: `docs/WIRING.md`. Assembly: `docs/ASSEMBLY.md`. Bring-up: `docs/BRINGUP.md`.

## Firmware

Not written yet (`firmware.status: planned`); the sim is the reference. It combines the 16-wheel rover's firmware
(TB6612 drive, supervisor, comms, skills) with the crab's STS3215 bus library (`robots/crab/firmware/lib/sts3215`).
The 6 wheel channels get encoder speed loops, and the hip and steering code ports `Rover6Sim._control` and
`_physics_step`. The moves port `sim/rover6_moves.py`.

## Not yet verified

- Masses are CAD estimates (printed parts use a shell + 20 % infill model). Weigh the prototype.
- The hip servo's real compliance and backlash, and whether its position loop can run the virtual differential
  smoothly at a 200 Hz target update (the sim models an ideal 20 N m/rad servo, torque limited to 1.91 N m, the
  7.4 V variant's stall torque at 7.4 V; at 6.5 V the real servo has about 12 % less).
- The servo's input range is 4 to 7.4 V and a full 2S pack is 8.4 V: the voltage limit register has to be
  raised and the servo then runs above its listed range (docs/WIRING.md). Not confirmed by the manufacturer.
- Servo details that no primary source confirms: the depth of the mounting holes, the thread of the horn's bolt
  holes (taken as M3) and how far the bus plugs stand out of the idler face (10 mm of room is kept). See
  `robots/parts/sts3215/README.md`.
- The printed mounts are not load-tested: the steering saddle carries the wheel loads through four 2 mm screws
  and its side walls.
- Steering servo torque on high-grip floors while parked (the sim needs well under 1 N m).
- Clearances were checked on the zero pose and in the sim's poses; check printed parts at full steering lock
  with the hips at +-35 deg.
