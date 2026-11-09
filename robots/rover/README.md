# Rover

The second Perceptx robot: a 16-wheel, all-terrain skid-steer rover with an iPhone 13 as its brain and camera.

![front 3/4](cad/renders/rover_front34.png)

| | |
|---|---|
| ![side](cad/renders/rover_side.png) | ![rough terrain](cad/renders/rover_terrain.png) |
| ![top](cad/renders/rover_top.png) | ![rear 3/4](cad/renders/rover_rear34.png) |

## Concept

On each side there are two **inverted-V bogies**, one at the front and one at the rear. Each V hangs from
a passive pitch pivot on the body side at its apex. Each leg of the V ends in a passive, pivoting
**wheel-pair beam** that carries two wheels in tandem. That gives 2 sides x 2 Vs x 2 legs x 2 wheels = **16 wheels**,
each driven by its own N20 gearmotor. Every suspension joint is passive, so the wheel train follows the ground the
way a Mars-rover bogie does, and the body is carried at the average of the four pivots. Steering is skid steer: all
8 wheels on a side get the same command.

The phone sits portrait on a front mast. Its **rear camera faces forward**, pitched 12 deg down at the ground ahead,
and the screen faces back and up toward the user, where it shows the robot's face.

| | |
|---|---|
| mass (CAD) | **1.73 kg** (body + phone 0.92 kg, 4 bogies x 27 g, 8 pair beams x 32 g incl. 2 N20 each, 16 wheels x 27.5 g) |
| CoM | 12.7 mm ahead of centre, **88 mm above the ground** (base frame: +12.7, +0.1, +3.8 mm) |
| size | 534 x 300 x 353 mm (L x W x H, to the top of the phone); body 380 x 180 x 70 mm |
| wheels | 56 mm x 20 mm TPU chevron tread on ember PLA hubs; track 280 mm |
| suspension | bogie pivots 84 mm above the ground, 276 mm apart; legs span 140 mm; pair beams carry wheels 62 mm apart, pivot 4 mm above the axles; limits +-35 deg (bogie) and +-32 deg (pair) |
| ground clearance | 70 mm under the body |
| speed | 0.35 m/s default (max_speed_mm_s); no-load 0.40 m/s at 8 V |

All dimensions live in `cad/rover_geometry.py`. `pair_layout: tandem | dual` is a parameter
(`ROVER_PAIR_LAYOUT=dual`); only `tandem` is evaluated.

## Files

| path | what |
|---|---|
| `cad/rover_geometry.py` | parameters and kinematic tree, shared by CAD, URDF and MJCF |
| `cad/build_rover.py` | FreeCAD headless model: `freecadcmd robots/rover/cad/build_rover.py` writes `Rover.FCStd`, `mass_properties.json`, `meshes/*.stl`, and scratch `cad/build/` |
| `cad/export_models.py` | `python3 robots/rover/cad/export_models.py` writes `urdf/rover_properties.xacro`, `mjcf/rover.xml`, `mjcf/scene.xml` (+ `rough.hfield`, `terrains.json`), and the `physical`/`mass_properties` sections of `robot.yaml` |
| `cad/render.py` | numpy renderer: `python3 robots/rover/cad/render.py [front34 side top rear34 terrain]` (needs `cad/build/` from the CAD step) |
| `urdf/rover.urdf.xacro` | `xacro rover.urdf.xacro > rover.urdf && check_urdf rover.urdf` (passes): 34 links, 12 revolute + 16 continuous joints, `imu_link`, `phone_camera_link` (+ optical frame) |
| `mjcf/scene.xml` | MuJoCo: robot plus 5 terrain lanes (flat, rough heightfield, rocks, 60 mm step, 18 deg ramp) |
| `../../studio/perceptx_studio/sims/rover.py` | `RoverSim`, the virtual firmware (SIM_INTERFACE.md) |
| `../../training/rover_eval.py` | acceptance scenarios: `sim_results.md` / `sim_results.png` |

Joint names follow the manifest `joints:` list (`left_front_bogie`, ..., `right_rear_bogie_rear_pair`), with
axis -y so **+ = nose up**. Wheels are `<side>_wheel_1..8`, where 1 is the frontmost.

## Simulation results (MuJoCo, `training/rover_eval.py`)

| scenario | ok | wheels in contact (mean / p10) | pitch deg | roll deg | tracking err | falls |
|---|---|---|---|---|---|---|
| flat drive 0.3 m/s | yes | 1.00 / 1.00 | 0 | 0 | 0 % | 0 |
| turn in place 1 rad/s | yes | 0.30 / 0.12 | +-0.4 | +-0.3 | 29 % (0.72 rad/s) | 0 |
| rough heightfield 0.25 m/s | yes | 0.67 / 0.56 | -3.3 .. +6.1 | -3.8 .. +4.8 | 3 % | 0 |
| scattered rocks 0.25 m/s | yes | 0.70 / 0.38 | -3.6 .. +4.4 | -3.7 .. +3.8 | 10 % | 0 |
| 60 mm rock step | yes (4.8 s) | 0.80 / 0.31 | -12.8 .. +0.8 | 0 | 35 % | 0 |
| 18 deg ramp | yes | 0.98 / 0.94 | -18 | 0 | 8 % | 0 |

Contact on rough/rocks is counted only while the whole wheel train is over the patch. The rough, rocks, step and
ramp runs were repeated with tyre friction 0.7. All four pass with no falls. The full
table is in `sim_results.md`.

## Design notes (what the simulation changed)

1. **Pivot height vs. span (bogie wheelie).** The first geometry put the bogie pivots 120 mm up and the pair
   pivots 20 mm above the axles. In that geometry the tyre traction forces (up to mu x N at the ground) produce a
   moment about each pivot that is larger than the weight moment that restores it: mu x h > span/2. Under hard
   traction the bogies and beams then "wheelie" onto one wheel each. The fix keeps the inverted V but lowers it:
   the pair pivot moves to 4 mm above the axles (stable up to mu ~ 1.1), and the bogie pivot moves to 84 mm with
   the legs spread to 140 mm. The body is unchanged and still has 70 mm of clearance, because the pivots now sit
   low on the body side. Turning in place still saturates traction on every wheel, so each bogie stands on about
   2 wheels while it turns (contact 0.30). That is physics and not a sim artifact. A mechanical fix would be a
   differential bar or lower, wider bogies.
2. **Gearmotor ratio: use N20 100 rpm, not 300 rpm.** The firmware drives the motors open loop (no encoders),
   with duty = speed / no-load speed. At 0.25 m/s a 300 rpm N20 runs at about 25 % duty and has only about
   0.02 N m of stalled torque. That is less than the torque needed to lift its own wheel load up a ledge, and in
   sim it stalled on the 60 mm step and in the rocks. A 100 rpm N20 (about 0.24 N m stall at 6 V) reaches
   0.40 m/s at 8 V, so cruising runs at 60-90 % duty with 3x the torque. It climbs the step (which is taller than
   the wheel) and handles every terrain. **`components.drive_motors` in robot.yaml still says 300 rpm and should
   be changed to 100 rpm** (the sim default is `motor_rpm=100`; set `params={"motor_rpm": 300}` to reproduce
   the failure).
3. **Skid turning limit.** The wheel train is long (8 wheels over 478 mm) relative to the 280 mm track. With
   mu = 1, turning in place peaks at about 0.7 rad/s, even with a gyro yaw-rate loop at full duty. The manifest's
   `max_turn_rad_s: 1.5` is only reachable while driving forward. The track was widened from 260 to 280 mm for this
   reason.
4. **Contact over terrain.** Four rigid bogie mounts make the body a 4-point support, so on twisting ground one
   bogie can unload. Bumps that are shorter than the 62 mm wheel pitch also leave single wheels in hollows. About
   two thirds of the wheels (10-12 of 16) stay down on rough ground and rocks, and the 10th percentile is 6-9 of 16. Suspension
   damping has no measurable effect on this (tested 0.25x-3x). A left/right differential bar is the next lever if
   more contact is needed.

## BOM (per robot)

| qty | part | notes | mass |
|---|---|---|---|
| 16 | N20 6 V **100 rpm** micro gearmotor, 3 mm D-shaft | one per wheel (manifest says 300 rpm, see note 2) | 12 g |
| 2 (4 recommended) | TB6612FNG dual H-bridge carrier | 4 channels FL, RL, FR, RR; see current note below | 2 g |
| 1 | ESP32-S3-DevKitC-1 N16R8 | BLE + Wi-Fi, FWP1 | 9 g |
| 1 | MPU-6050 (GY-521) | on the electronics tray, 38 mm left of centre | 2.5 g |
| 1 | 2S1P 18650 pack, 7.4 V 3000 mAh, with BMS | rear battery bay | 95 g |
| 1 | MP1584 buck 7.4 to 5 V 3 A | logic + phone top-up | 3 g |
| 1 | KCD1 rocker switch | main power, rear face | 3 g |
| 4 | F688ZZ flanged bearing 8x16x5 + M8 shoulder bolt | bogie pivots | 4 g + 6 g |
| 8 | 4x8 mm oilite bushing + M4 pin | pair-beam pivots | 1 g + 1.5 g |
| 2 | warm-white 5 mm LEDs | headlights | |
| 16 | printed TPU 95A tyres (56 x 20, chevron) + PLA hubs | | 18 g + 9 g |
| 1 set | printed PLA: tub, lid, 2 hatches, mast, ember cradle, 4 bogies, 8 beams, trays | warm grey `#B9B3A8`, ember `#FF5B1F` | ~700 g |
| 1 | iPhone 13 | 146.7 x 71.5 x 7.65, 174 g | 174 g |

## Wiring plan (4 drive channels, pins from robot.yaml `firmware.boards.esp32s3`)

```
2S pack -- BMS -- KCD1 -- +VBAT (7.4 V) --+-- TB6612 #A VM --- FL (left front bogie: wheels L1-L4, 4 N20 parallel)
                                          |                 `- RL (left rear bogie:  wheels L5-L8)
                                          +-- TB6612 #B VM --- FR (right front bogie: R1-R4)
                                          |                 `- RR (right rear bogie:  R5-R8)
                                          +-- MP1584 -> 5 V -> ESP32-S3 5V, phone USB top-up (optional)
                                          `-- divider 100k/47k -> GPIO1 (vbat_adc)
ESP32-S3: FL in1/in2 = GPIO4/5, RL = 6/7, FR = 15/16, RR = 17/18 (PWM 20 kHz via LEDC), STBY = GPIO10,
          I2C SDA 8 / SCL 9 -> MPU-6050, status LED GPIO48. TB6612 VCC = 3.3 V; PWMx tied high, INx get PWM.
```

Motor leads run inside the bogie legs to a 4-pin connector per bogie at the pivot (enough slack for +-35 deg).
In each wheel pair, both motors face the same way, so all four motors of a channel are wired with the same polarity.
The right side is inverted in firmware.

**Current check (must fix before hardware):** at 8 V a 100 rpm N20 stalls at about 1 A, so 4 in parallel can
draw 3-4 A on one TB6612 channel, against 1.2 A continuous / 3.2 A peak. The sim's worst sustained total draw is
about 2.3 A (turning in place). Either use **4 x TB6612 (8 channels, 2 motors each, with the A/B outputs paralleled)**
or a higher-current dual driver (DRV8874 x 4, or a DRV8412). The firmware keeps the 4-channel logic either way.

## Firmware plan (status: planned)

Reuse the Flamy firmware layout (`robots/flamy/firmware`: PlatformIO, `lib/{fwp1,params,safety,imu_math,...}`,
`src/{comms,control,battery,imu_mpu6050}.cpp`) with a rover env `rover_esp32s3`:

- **fwp1, comms**: unchanged (BLE NUS + Wi-Fi UDP 4210, same frames). INFO: board 2 (S3), motor 3 (dc_multi),
  caps BLE | Wi-Fi | LED | battery. The parameter table comes from robot.yaml (ids 32-37). Unknown ids get ACK 2.
- **safety**: Flamy's Supervisor with the rover states IDLE -> (ARM) -> ACTIVE (8). ESTOP from any source latches
  until ARM. DRIVE/DRIVE3 are accepted only from the owner, and vy is ignored. TTL is at most 1000 ms, then the
  setpoint ramps to 0. The owner going silent for `cmd_timeout_ms` raises CMD_TIMEOUT. |pitch| or |roll| above
  `fall_angle_deg` -> FALLEN (motors off). The rover re-arms automatically after 1 s upright if it was armed.
  Low battery (6.6 V, 2 s debounce) halves the speed.
- **control (200 Hz)**: complementary filter for pitch and roll. Setpoint ramp at `max_accel_mm_s2`. Skid steer
  dv = (w x turn_slip_gain + gyro yaw-rate PI) x track/2. Open-loop duty = 0.99 x v_side / v_noload(vbat) plus a
  0.02 friction feed-forward. All 4 motors of a channel share one PWM. Idle uses short brake (IN1 = IN2 = 1)
  so the rover holds on slopes.
- **telemetry**: STATE at telem_hz (pitch = body pitch, v_left/v_right = side speed estimates, odometry from the
  side speeds plus gyro heading, vbat), and JOINTS is empty on hardware (no suspension encoders).
- `studio/perceptx_studio/sims/rover.py` is the reference for all of the above. Port its constants (`YAW_KP/KI`,
  `FF_GAIN`, `FF_STATIC_DUTY`, `LOW_BATT_MV`) into `rover_config.h`.

## Not yet verified

- All masses are CAD estimates (printed parts use a shell + 20 % infill model). Weigh the prototype and set
  `mass_properties.measured`.
- The N20 torque and current figures are typical datasheet values for generic N20s. Bench-test one motor at 7.4 V.
- MuJoCo uses isotropic tyre friction and cylinder contacts. The real chevron tread on loose ground will turn
  more easily and climb less well than the sim shows.
- The FreeCAD model has no fasteners or wiring detail beyond lumped masses, and has not been print-tested.
