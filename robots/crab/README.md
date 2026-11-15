# Crab: the radial hexapod

The third Perceptx robot. A round body with six identical legs, one every 60 degrees, 3 DOF per leg
(18 Feetech STS3215 serial bus servos, the 12 V variant), and an iPhone 13 on a tilting cradle as its brain and camera.
It walks forward, crab-walks sideways, walks diagonally and turns in place, all with the same gait engine.

| | |
|---|---|
| Mass | 2.01 kg (body 0.99 kg incl. phone + battery, 0.169 kg per leg) |
| Body | 170 mm round shell, 55 mm tall, ember TPU bumper band; 32 mm belly pod with the battery |
| Legs | coxa 45 + femur 80 + tibia 120 mm (to the tip), coxa axis at r = 70 mm |
| Fully stretched | tips on a circle of **630 mm** diameter (all joints at 0) |
| Standing | body centre 110 mm above the floor, 50 mm belly clearance, feet on a 440 mm circle |
| Speed | 0.1 m/s nominal (150 mm/s max param), 0.5 rad/s turn (0.8 max) |
| CoM | 1 mm ahead of the body centre, 10 mm below it when standing |

Renders: `cad/renders/crab_front34.png`, `crab_side.png`, `crab_top.png` (stretched, circle overlay),
`crab_crabwalk.png` (tripod crab-walk to the left, a pose from the real gait engine).

## Why six radial legs make a circle (and eight would make an oval)

All six legs are identical and spaced evenly at 60 degrees around a round body. Stretch every leg out
flat and straight and every tip sits at the same distance from the centre:
`R = coxa radius + coxa + femur + tibia = 70 + 45 + 80 + 120 = 315 mm`. Six points at equal radius and
equal angle lie on a circle (630 mm), which `crab_top.png` checks against the meshes. Because the robot has
no preferred direction, "forward" and "sideways" are the same motion rotated by 90 degrees. That's why it
can crab-walk as easily as it walks forward. The tripods (legs 0/2/4 and 1/3/5) are equilateral triangles
around the centre of mass, whichever way it walks.

Eight legs can't be spaced like that around a crab-like body. A real crab carries four legs on each side of
a body that is wider than it is long. The leg roots sit along two lines instead of one point, so the
stretched tips trace an oval stretched across the body. With 8 legs the robot gets a preferred axis.
With 6 radial legs it stays round.

## Frames and joints

`base_link` = body centre, x forward (phone rear camera), y left, z up. Leg N is at yaw 30 + 60 N degrees
(front is between legs 5 and 0). Joints are `legN_coxa` (axis +z), `legN_femur` (axis -y, + lifts the
thigh), `legN_tibia` (axis +y, + folds the shank down). Zero = stretched flat. Limits: coxa +-0.80,
femur -1.40..1.75, tibia -0.60..2.40 rad. The servo is the STS3215 12 V variant: effort 2.94 N m (30 kg cm
stall at 12 V), no-load speed 4.72 rad/s; the firmware and the sim slew the goals at 4.7 rad/s.

## The servo and how it is held

The servo model is `robots/parts/sts3215` (sources and the dimension table are in its README). The real part has
no mounting ears. It is screwed through 2 mm self-tapping holes in its output face and in the opposite (idler)
face, and a fork can carry it on both sides: the output horn on one side, a free-turning rear horn on a 6 mm
boss on the other.

- **Coxa servos (in the body).** Each stands on the belly floor, output down. The two screw rails of its
  output face drop into slots in the floor, which keys it against the joint torque, and its motor cover shows
  through a window. The deck above has two pads per servo and is screwed to the servo's idler face with
  4 x ST2.0 x 10 from above. Six posts on the floor hold the deck (M3 x 10 from above), so the servos are
  clamped between floor and deck. The bus plugs come up through a window in the deck.
- **Coxa saddle (carries the femur servo).** A plate under the coxa horn (3 x M3 x 8 countersunk, from below)
  with a band round the far end of the femur servo: a web behind the case and a cheek on each face, each with
  2 x ST2.0 x 6 driven from the side. The servo goes in from below.
- **Femur.** A fork that bolts to the femur servo's horn and rear horn (4 x M3 each), a bridge, and a closed
  band round the far end of the tibia servo (4 x ST2.0 x 6 from the sides). The tibia servo slides in from the
  knee end.
- **Tibia.** A fork that bolts to the tibia servo's horn and rear horn. The fork arms leave the knee 50 deg
  above the line to the foot (a dog-leg). Through the whole knee range the arms stay within 88 deg of the
  servo's shaft end, so they never pass over the servo body, the band screws or the bus plugs.

All mount screws sit behind what the next link sweeps and are open to a driver from the side. The interference
check `freecadcmd robots/crab/cad/check_collisions.py` moves two neighbouring legs through the joint ranges and
reports every overlap.

## BOM (approx.)

| qty | part | notes |
|---|---|---|
| 18 | Feetech STS3215 serial bus servo, 12 V 30 kg cm variant (ST-3215-C018) | 45.2 x 24.7 x 35 mm, 55 g, 2.94 N m stall at 12 V, 2.7 A stall |
| 18 + 12 | servo horn (25T, 19.2 mm disc) + rear horn | one horn per servo; a rear horn on each femur and tibia servo |
| 72 | ST2.0 self-tapping screw, pan head | 24 x 10 mm (deck to coxa servos), 48 x 6 mm (leg bands) |
| 114 | M3 x 8 screw | horns to the printed parts: 18 countersunk (coxa saddles), 96 pan head (forks) |
| 6 | M3 x 10 self-tapping screw | deck to the floor posts |
| 1 | Waveshare / Feetech bus servo adapter | half-duplex UART <-> servo bus, 1 Mbaud |
| 1 | ESP32-S3-DevKitC-1 N16R8 | Wi-Fi + BLE (FWP1), UART1 to the bus |
| 1 | MPU-6050 (GY-521) | at the body centre on the deck |
| 1 | 3S1P 18650 pack 11.1 V 3000 mAh (high-drain cells, >= 15 A) | in the belly pod, 150 g |
| 1 | MP1584 buck 12 V -> 5 V 3 A | logic only |
| 1 | slide switch + 15 A blade fuse + XT30 | rear of the bumper band |
| - | printed parts (PETG/PLA): belly shell, lid, belly pod, deck, 6 coxa brackets, 6 femurs, 6 tibias, cradle pedestal | ~0.45 kg filament |
| - | printed TPU: ember bumper band, 6 foot caps | |
| 1 | ember PLA phone cradle + M3 thumbscrew hinge | landscape, tilt -20..+35 deg (15 deg default) |
| 1 | iPhone 13 | rear camera forward, screen to the rear |

## Servo bus wiring

- **Data:** ESP32-S3 GPIO17 (TX) / GPIO18 (RX) -> bus adapter -> one daisy-chained bus at 1 Mbaud.
  Servo ID = `leg*3 + joint + 1` (1..18; joint 0 coxa, 1 femur, 2 tibia). Firmware does a SYNC WRITE of
  18 goal positions at 100 Hz (~0.5 ms on the wire) and a SYNC READ of position / load / temperature at
  20 Hz for the JOINTS telemetry.
- **Power:** the 3S pack (9.0 to 12.6 V) feeds the servos directly through the fuse and switch. That is why
  the servo is the 12 V variant (input range 4 to 14 V); the lower-voltage variant of the same servo would be far
  over its input limit. A small distribution board splits it into **three branches of six servos** (legs 0+1, 2+3,
  4+5), so no single bus cable carries the stall current of all 18. Each servo draws 2.7 A at stall (12 V).
  In a tripod gait about 9 servos are loaded, so plan for 6-10 A peaks.
- **Logic:** MP1584 -> 5 V -> ESP32 DevKit 5V pin. Grounds are common at the distribution board.
- **Other:** MPU-6050 on I2C (SDA 8, SCL 9). Battery sense divider on GPIO1. Status LED on GPIO48.

## Firmware plan (planned, not built)

`robots/crab/firmware` (PlatformIO env `crab_esp32s3`). It is a port of the virtual firmware in
`robots/crab/sim/crab_sim.py`, which is written with no MuJoCo calls so it can be ported line by line:

1. `lib/fwp1`: shared with Flamy (DRIVE3, JOINTS, the crab param table ids 32-39 from `robot.yaml`).
2. `lib/crab_kin`: `CrabKinematics`, analytic 3-DOF IK / FK per leg.
3. `lib/gait`: `GaitEngine`: tripod / ripple / wave. It turns a body twist (vx, vy, w) into body-frame foot
   trajectories, with a stride-limited cycle, swing at `step_height_mm`, smooth stop and IMU levelling.
4. `lib/safety`: `Supervisor`: IDLE -> ARMED_WAIT (stand-up) -> ACTIVE. DISARM sits down, then torque off.
   ESTOP latches with torque off. FALLEN at more than 45 deg (re-stands once upright for 1 s while armed).
   It also handles owner / phone priority / TTL / cmd timeout, the same as Flamy.
5. `src/servos`: SCServo protocol driver (sync write / read, torque enable, ID setup tool).
6. `imu_math` from Flamy (complementary filter) for the levelling and the FALLEN check.

## Files

| path | what |
|---|---|
| `cad/build_crab.py` | parametric FreeCAD model: `freecadcmd robots/crab/cad/build_crab.py` -> `Crab.FCStd`, `mass_properties.json`, `meshes/*.stl` (m, link frames), scratch render meshes in `cad/build/` |
| `cad/export_models.py` | -> `urdf/crab.urdf.xacro` (+ properties, flattened `crab.urdf`, `check_urdf` clean), `mjcf/crab.xml`, `mjcf/scene.xml`, and the `physical` / `mass_properties` sections of `robot.yaml` |
| `cad/render.py` | numpy software renderer with shadows (FreeCAD can't render headless) -> `cad/renders/` and `~/Pictures/Screenshots/crab_*.png` |
| `mjcf/scene.xml` | robot + 6 x 6 m height-field floor (`set_terrain`: flat / rough / rocks / ramp), `sit` and `stand` keyframes |
| `sim/crab_sim.py` | `CrabSim` (SIM_INTERFACE.md), plus the kinematics, gait and supervisor |
| `training/crab_eval.py` (+ `training/jobs.py`: Studio jobs `eval`, `gait_search`) | gait x scenario evaluation -> `sim_results.md` / `.png`. `--selftest` runs the protocol checks |

Regenerate everything: `freecadcmd robots/crab/cad/build_crab.py && python3 robots/crab/cad/export_models.py && python3 robots/crab/cad/render.py && python3 robots/crab/training/crab_eval.py`.

## Simulation status

See [sim_results.md](sim_results.md). All three gaits walk forward at 0.1 m/s, crab-walk sideways at
0.1 m/s, turn at 0.5 rad/s, cross rough ground (5-22 mm hummocks) and absorb 3 N pushes with no falls.
Speed tracking is within 5 %. The body sags ~3 mm below the 110 mm setpoint through servo compliance
(kp 20 N m/rad). The torque limit is the 12 V variant's stall torque at 12 V (2.94 N m); at the pack's nominal
11.1 V the real servo has about 8 % less, at 9 V about 25 % less. Parts of the servo model are estimates
rather than measurements: armature 0.004 kg m^2, kp and the torque-speed derating. Validate them on hardware.
