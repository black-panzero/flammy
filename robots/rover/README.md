# Rover

The second Perceptx robot: a 16-wheel, all-terrain skid-steer rover with an iPhone 13 as its brain and camera.

![front 3/4](cad/renders/rover_front34.png)

| | |
|---|---|
| ![side](cad/renders/rover_side.png) | ![rough terrain](cad/renders/rover_terrain.png) |
| ![top](cad/renders/rover_top.png) | ![rear 3/4](cad/renders/rover_rear34.png) |

## Concept

On each side there are two **inverted-V bogies**, one at the front and one at the rear. Each V hangs from
a passive pitch pivot on the body side at its apex. Each leg of the V ends in a
**dual-wheel carrier**, like the twin rear wheels of a lorry: two tyres side by side on one axle line (outer + inner),
both on the shaft of one yellow TT gear motor (dual shaft, 1:120). The carrier rolls freely (+-20 deg) on a pin along x at the leg end, so the two
tyres share the load on cross-slopes and over stones. From the side you see **4 wheel positions per side**, each a dual.
That gives 2 sides x 2 Vs x 2 legs x 2 tyres = **16 wheels**. Every suspension joint is passive, so the wheel train follows the ground the
way a Mars-rover bogie does, and the body is carried at the average of the four pivots. Steering is skid steer: all
8 wheels on a side get the same command.

The TT motor of a dual stands upright in the 36 mm gap between the tyres, one tyre on each shaft stub (the model is
`robots/parts/tt_motor/`). Its printed carrier is a mount plate on the motor's nub face with a roll tube fore and
aft of the gearbox, both **on the axle line** (`pair_pivot_h = 0`). The bogie leg ends in a boss beside the
carrier, on the apex side, and a 3 mm pin pressed into that boss runs in the carrier's tube. One carrier part fits
all 8 positions (the tube on the far side stays empty). The legs therefore run in the plane of the dual-set centre
(y = +-142 mm), and each bogie turns on a 45 mm printed outrigger boss from the body side.

Each side also has a **bogie tie**: one pre-tensioned cable (0.5 mm Dyneema, a 0.1 N/mm extension spring and an M3
turnbuckle in series) runs from a post 24 mm above the front bogie hub, back along the body flank to a sheave on the
rear corner of the tub, round it, and forward to a post 16 mm above the rear bogie hub. The cable pulls both posts
backwards, so both bogies get a small nose-up bias (0.072 / 0.048 N m at the 3 N preload) from one shared tension.
That bias is what lets the rover climb the 60 mm step on slippery tyres (design note 7). The rigid left/right and
front/rear "differential" couplings were simulated too, and every one of them made things worse.

The phone sits portrait on a front mast. Its **rear camera faces forward**, pitched 12 deg down at the ground ahead,
and the screen faces back and up toward the user, where it shows the robot's face.

| | |
|---|---|
| mass (CAD) | **1.98 kg** (body + phone + 4 outriggers and M8 bolts + bogie-tie hardware 1.053 kg, 4 bogies x 23 g, 8 dual carriers x 40 g incl. the TT motor, 16 wheels x 32 g). The bogie tie adds 22 g |
| CoM | 11.1 mm ahead of centre, **87.7 mm above the ground** (base frame: +11.1, +0.1, +3.7 mm) |
| size | 446 x 376 x 353 mm (L x W x H, to the top of the phone); body 380 x 180 x 70 mm |
| wheels | 56 mm x 22 mm TPU chevron tread on symmetric ember PLA hubs (one mesh serves outer and inner tyres) |
| duals | tyre centres 58 mm apart (dual_gap 36 mm between the tyre faces); track 284 mm between dual-set centres; inner tyre face 96 mm off the centreline |
| suspension | bogie pivots 84 mm above the ground, 260 mm apart; legs span 130 mm (wheel positions at x = +-195, +-65 mm: an even 130 mm pitch); carrier roll pin on the axle line, 56 mm below the apex; limits +-35 deg (bogie pitch) and +-20 deg (carrier roll) |
| bogie tie | per side: cable posts 24 mm (front bogie) / 16 mm (rear bogie) above the hubs, cable plane y = +-106 mm, sheave (r 4 mm) at x = -175 mm; spring 0.1 N/mm, 3 N preload (30 mm pre-stretch) |
| ground clearance | 70 mm under the body |
| speed | 0.35 m/s default (max_speed_mm_s); no-load 0.40 m/s at 8 V |

All dimensions live in `cad/rover_geometry.py`. `pair_layout` defaults to `dual`. `bogie_tie` defaults to on
(`ROVER_BOGIE_TIE=0` builds the rover without it). `differential` defaults to `none`; `ROVER_DIFF=lr_bar|fr_link|fr_cross|diagonal`
builds one of the rejected rigid couplings (MuJoCo `<equality>`, URDF `<mimic>`), with no CAD for the bar, for comparison runs. The first version's fore-aft
`tandem` beam is still available as a legacy option (`ROVER_PAIR_LAYOUT=tandem`, with its old numbers) for
comparison runs.

## Files

| path | what |
|---|---|
| `cad/rover_geometry.py` | parameters and kinematic tree, shared by CAD, URDF and MJCF |
| `cad/build_rover.py` | FreeCAD headless model: `freecadcmd robots/rover/cad/build_rover.py` writes `Rover.FCStd`, `mass_properties.json`, `meshes/*.stl`, and scratch `cad/build/` |
| `cad/export_models.py` | `python3 robots/rover/cad/export_models.py` writes `urdf/rover_properties.xacro`, `mjcf/rover.xml`, `mjcf/scene.xml` (+ `rough.hfield`, `terrains.json`), and the `physical`/`mass_properties` sections of `robot.yaml` |
| `cad/render.py` | numpy renderer: `python3 robots/rover/cad/render.py [front34 side top rear34 terrain]` (needs `cad/build/` from the CAD step) |
| `urdf/rover.urdf.xacro` | `xacro rover.urdf.xacro > rover.urdf && check_urdf rover.urdf` (passes): 34 links, 12 revolute + 16 continuous joints, `imu_link`, `phone_camera_link` (+ optical frame). URDF has no springs, so the bogie tie appears as `tie_*` properties and a comment |
| `mjcf/rover.xml` | the bogie tie is one spatial tendon per side (front post site, two sheave sites on the body, rear post site) with a tension-only spring (`springlength="0 L_free"`) |
| `mjcf/scene.xml` | MuJoCo: robot plus 5 terrain lanes (flat, rough heightfield, rocks, 60 mm step, 18 deg ramp) |
| `sim/rover_sim.py` | `RoverSim`, the virtual firmware (SIM_INTERFACE.md) |
| `training/rover_eval.py` (+ `training/jobs.py`: Studio jobs `eval`, `terrain_sweep`) | acceptance scenarios: `sim_results.md` / `sim_results.png` |

Joint names follow the manifest `joints:` list (`left_front_bogie`, ..., `right_rear_bogie_rear_pair`). The 4 bogie
joints have axis -y, so **+ = nose up**. The 8 `*_pair` joints are the passive **roll** pivots of the dual carriers.
They have axis +x on both sides, so **+ = right-hand about +x (the left tyre of the dual goes up)**, with limits of +-20 deg.
Wheels are `<side>_wheel_1..8`. Positions p = 1..4 run front to rear, wheel 2p-1 is the OUTER tyre and wheel 2p the
INNER tyre at position p.

## Simulation results (MuJoCo, `robots/rover/training/rover_eval.py`)

| scenario | ok | wheels in contact (mean / p10) | pitch deg | roll deg | tracking err | falls |
|---|---|---|---|---|---|---|
| flat drive 0.3 m/s | yes | 1.00 / 1.00 | 0 | 0 | 0 % | 0 |
| turn in place 1 rad/s | yes | 0.38 / 0.19 | -0.2 .. +0.3 | +-0.2 | 31 % (0.69 rad/s, held by `max_turn_mrad_s` = 700) | 0 |
| rough heightfield 0.25 m/s | yes | 0.72 / 0.60 | -3.8 .. +6.5 | -3.9 .. +4.6 | 4 % | 0 |
| scattered rocks 0.25 m/s | yes | 0.56 / 0.38 | -3.3 .. +4.9 | -5.0 .. +4.8 | 15 % | 0 |
| 60 mm rock step | yes (4.4 s) | 0.86 / 0.62 | -7.5 .. +2.2 | 0 | 25 % | 0 |
| 18 deg ramp | yes | 0.97 / 0.88 | -18 | 0 | 9 % | 0 |
| 60 mm step, tyre mu 0.7 | **yes (5.2 s)** (note 7) | 0.76 / 0.38 | -7.6 .. +1.5 | -1.0 .. +0.4 | 44 % | 0 |

With `max_turn_mrad_s` raised to 1500, turning in place reaches **0.98 rad/s** (8 % error). The tandem layout managed
0.72 rad/s. Contact on rough/rocks is counted only while the whole wheel train is over the patch. The rough, rocks, step and
ramp runs were repeated with tyre friction 0.7, and all of them pass with no falls. Without the bogie tie the 60 mm step
stalled at mu 0.7 (0.006 m/s, note 5). The full table is in `sim_results.md`, and the before/after table is in note 7.

## Design notes (what the simulation changed)

1. **Pivot height vs. span (bogie wheelie).** The first geometry put the bogie pivots 120 mm up and the pair
   pivots 20 mm above the axles. In that geometry the tyre traction forces (up to mu x N at the ground) produce a
   moment about each pivot that is larger than the weight moment that restores it: mu x h > span/2. Under hard
   traction the bogies and beams then "wheelie" onto one wheel each. The fix keeps the inverted V but lowers it:
   the pair pivot moves to 4 mm above the axles (stable up to mu ~ 1.1), and the bogie pivot moves to 84 mm with
   the legs spread to 140 mm. The body is unchanged and still has 70 mm of clearance, because the pivots now sit
   low on the body side. Turning in place still saturates traction on every wheel, so each bogie stands on about
   2 wheels while it turns (contact 0.30). That is physics and not a sim artifact. A mechanical fix would be lower,
   wider bogies. A rigid differential bar was tried and it lowered turning contact to 0.30 (note 7).
2. **Motors: one 1:120 TT gear motor per dual set (was two N20s).** A 1:120 TT motor gives about 90 rpm and
   0.19 N m at 6 V on the common shaft of the two tyres: 0.26 m/s no-load at 6 V on the 56 mm wheels, about
   0.32 m/s from the 2S pack. It passes every eval scenario at 0.25 m/s. The drive is still open loop, so at low
   commanded speed the available torque is low: at 0.15 m/s it stalled in the rocks in sim. The usual 1:48 TT
   motor (200 rpm, 0.078 N m) is too weak here. The earlier note on N20 ratios, kept for reference:
   **use N20 100 rpm, not 300 rpm.** The firmware drives the motors open loop (no encoders),
   with duty = speed / no-load speed. At 0.25 m/s a 300 rpm N20 runs at about 25 % duty and has only about
   0.02 N m of stalled torque. That is less than the torque needed to lift its own wheel load up a ledge, and in
   sim it stalled on the 60 mm step and in the rocks. A 100 rpm N20 (about 0.24 N m stall at 6 V) reaches
   0.40 m/s at 8 V, so cruising runs at 60-90 % duty with 3x the torque. It climbs the step (which is taller than
   the wheel) and handles every terrain. **`components.drive_motors` in robot.yaml still says 300 rpm and should
   be changed to 100 rpm** (the sim default is `motor_rpm=100`; set `params={"motor_rpm": 300}` to reproduce
   the failure).
3. **Dual instead of tandem (this revision).** The wheels now sit at only 4 x positions per side, so the train is
   shorter: 446 mm instead of 534 mm. The legs were retuned to an even 130 mm wheel pitch (leg_span 140 -> 130,
   bogie_spacing 276 -> 260). Turning in place is mostly limited by the scrub of the outer positions, so it improved
   from 0.72 to 0.98 rad/s once the manifest limit is raised. The manifest's `max_turn_mrad_s` default (700) still
   caps the standard run.
4. **Where the roll pin goes.** A sideways tyre force F at the ground rolls the carrier about its pin with an arm
   of (R + pair_pivot_h). The tyre load difference resists it with an arm of half the tyre spacing, a. The carrier
   stays on both tyres while mu < a / (R + h). With the pin above the motors (h = 15 mm) and a 38 mm gap, that ratio
   is 0.70, and rough-terrain contact fell to 0.57. Putting the pin on the axle line, in the slot between the two
   end caps, gave a / R = 35 / 28 = 1.25 with the N20s (48 mm gap). With the TT motor the pin stays on the axle line
   (roll tubes fore and aft of the gearbox) and the gap is 36 mm: a / R = 29 / 28 = 1.04. Contact
   on the heightfield is back to the tandem value (0.63-0.68 vs 0.67). Carrier roll damping and a centring spring
   (0.3-1 N m/rad) were tried and did not help, so the carrier stays free.
5. **Step climbing needs mu ~0.8 (honest regression).** With tandem beams, the wheel behind on the same beam
   pushes the leading wheel up a step taller than the wheel, and its traction below the low beam pivot pitches the
   beam nose-up. A dual carrier has no fore-aft freedom, so the whole bogie has to do it. Take moments about the
   apex (height H = 84, half-span L = 65, push height AH = 56 above the axle). The front position only unloads if
   mu > AH / L and mu > L / H. Both ratios are about 0.8 to 0.86 for any sensible L. The best case is
   L = sqrt(H x AH), which gives mu > 0.82. In sim the CAD model climbs at mu 1.0, 0.75 (slowly), 0.85 and 0.9,
   stalls at 0.8, and does not climb at 0.7. These were tried and did not fix it at mu 0.7:
   - raising the pin (h = 10-28 mm) with shorter legs (106-118 mm span)
   - 64 or 72 mm wheels
   - a 160 mm leg span

   A differential bar was the suggested fix here. It does not work (note 7). What fixed it is the pre-tensioned
   bogie tie. Steps up to the axle height (28 mm) and the full rough/rocks/ramp set were never affected.
6. **Contact over terrain.** Four rigid bogie mounts make the body a 4-point support, so on twisting ground one
   bogie can unload. On the rough heightfield about 10 of 16 tyres stay down (0.63, p10 0.50), the same as the tandem.
   On scattered rocks contact is lower (0.48 vs 0.70) and progress is about 20 % slower. A stone between the two
   tyres of a dual lifts one of them, and with only 4 positions per side no neighbour shares the load. The
   rounded motor block is 21.5 mm above the ground and rides over most stones. Suspension damping has no measurable
   effect. A rigid differential bar makes contact worse (note 7). The bogie tie's preload raised contact to 0.72
   (rough) and 0.56 (rocks), and rocks progress went from 0.200 to 0.225 m/s.

7. **Bogie coupling: rigid "differentials" fail, a pre-tensioned tie works.** Take moments about the front bogie apex
   while its front dual is against the 60 mm face (H = 84 mm apex height, apex 56 mm above the axle, wall contact at
   the tyre's front equator 93 mm ahead of the apex, rear dual 65 mm behind). Nose-up moment:
   `M = Nw (93 r - 56) + N2 (84 mu - 65) + tau_ext`, where Nw is the push into the wall, r is the wall friction-to-normal
   ratio, N2 is the rear dual's load and tau_ext is any external torque on the bogie. The front dual lifts only when M > 0.
   At mu 0.7 the N2 term is negative (-6.2 N mm per N), and the wall term needs r > 0.60. MuJoCo reaches only
   r = 0.47 at the wall, because the dual tyres scrub sideways and the contact chatters. Measured during the stall,
   the wall contacts give -0.068 N m and the ground contacts +0.063 N m, so the bogie sits in equilibrium and does not
   climb. Moving the CoM 30-90 mm rearward does not help (it is a local bogie moment, not a weight problem).
   The bogie needs about 0.05 N m of nose-up tau_ext.
   - **A rigid joint coupling cannot supply it.** A coupling a q_F + b q_R = 0 applies lambda (a, b) to the two joints
     and -lambda (a + b) to the body, so the torque has to be reacted by another bogie's contacts. On flat ground,
     with duals 2-4 down, lifting dual 1 by h needs q_F = 3h/520 and q_R = -h/520 (the front pivot rises h/2 and the
     body pitches h/520). Any other ratio forces a second wheel off the ground:
     - `fr_link` (q_R = q_F) lifts dual 3 by h.
     - `fr_cross` (q_R = -q_F) lifts dual 4, so the whole robot must pitch.
     - `lr_bar` (right = -left) forbids both front bogies pitching up on a symmetric step, so the body must pitch over
       the dual-2 line.
     A wheel that is lifting carries no load, and the other wheel on that bogie can give only the traction moment
     (-6.2 N mm per N, the wrong sign). Even the compatible ratio (-3) needs the rear bogie to react 3 lambda, and with
     saturated traction it can give only about -0.03 N m.
   - **A preload is a torque source that needs no other wheel to move.** The body reacts it as a pitch moment. The
     bogie tie pulls both posts backwards, so the front bogie gets +0.072 N m and the rear bogie +0.048 N m (the rear
     bogie needs it too, when its own front dual meets the step). With a bias on the front bogies only, the rear bogie
     stalls instead. On flat ground the bias only moves 0.55 N (front bogie) and 0.37 N (rear bogie) from each bogie's
     front dual to its rear dual, so all 16 tyres stay down. Four independent torsion springs reacting on the body
     give the same result in sim. The tie needs 2 springs instead of 4, and it couples the two bogies elastically:
     the tension drops when both pitch nose-up, because the cable shortens by 24 q_F + 16 q_R mm.

   MuJoCo results. Each rigid coupling is an equality constraint on the bogie joints. The tie is a spatial tendon with
   a tension-only spring.

   | scenario (ok, speed or rate) | no coupling (before) | lr_bar | fr_link | fr_cross | diagonal | **bogie tie (now)** |
   |---|---|---|---|---|---|---|
   | flat 0.3 m/s | yes 0.300 | yes 0.300 | yes 0.300 | yes 0.300 | yes 0.300 | yes 0.300 |
   | turn in place (rad/s, contact) | 0.69, 0.38 | 0.63, 0.30 | 0.62, 0.32 | 0.68, 0.37 | 0.69, 0.36 | 0.69, 0.38 |
   | rough (contact, m/s) | 0.63, 0.250 | 0.56, 0.249 | 0.57, 0.247 | 0.54, 0.250 | 0.52, 0.247 | **0.72, 0.252** |
   | rocks (contact, m/s) | 0.48, 0.200 | 0.42, 0.191 | 0.54, 0.195 | 0.53, 0.200 | NO (0.041) | **0.56, 0.225** |
   | 60 mm step mu 1.0 | yes 4.4 s | NO | yes 4.9 s | NO | NO | yes 4.4 s |
   | 18 deg ramp (contact) | 0.98 | 0.86 | 0.91 | 0.89 | 0.89 | 0.97 |
   | rough mu 0.7 (contact) | 0.64 | 0.55 | 0.56 | 0.53 | 0.52 | **0.71** |
   | rocks mu 0.7 (m/s) | yes 0.174 | NO (0.040) | NO (0.122) | yes 0.181 | NO (0.040) | **yes 0.219** |
   | **60 mm step mu 0.7** | **NO (0.006)** | NO | NO | NO | NO | **yes 5.2 s** |
   | 18 deg ramp mu 0.7 (contact) | 0.98 | 0.86 | 0.91 | 0.89 | 0.89 | 0.95 |

   Sensitivity: the step still passes at mu 0.7 with a 1.8 N preload (0.11 m/s), and with a 0.2 N/mm spring. The
   ramp loses a little contact (0.98 -> 0.95-0.97, no slip). The bias is directional. Reversing up the step passes
   at mu 1.0 (6.1 s instead of 4.4 s without the tie), and fails at mu 0.7 with or without it. The cable plane
   (y = +-106 mm) lies inboard of anything an upright TT motor can reach when its bogie pitches and its carrier rolls (the motor's top stays outside y = 112 mm). Over the full +-35 deg of both bogies,
   the strand keeps at least 5 mm from the rear post and the outrigger cones. The carriers stay more than 13 mm
   below it.

## BOM (per robot)

| qty | part | notes | mass |
|---|---|---|---|
| 8 | TT gear motor **1:120**, **dual shaft**, 3-6 V (yellow) | one per dual set, a tyre on each shaft stub (note 2) | 30.6 g |
| 16 | M3 x 25 screw + nyloc nut | 2 per motor | |
| 16 | M2.5 x 12 self-tapping screw | hub onto the TT shaft end | |
| 2 (4 recommended) | TB6612FNG dual H-bridge carrier | 4 channels FL, RL, FR, RR; see current note below | 2 g |
| 1 | ESP32-S3-DevKitC-1 N16R8 | BLE + Wi-Fi, FWP1 | 9 g |
| 1 | MPU-6050 (GY-521) | on the electronics tray, 38 mm left of centre | 2.5 g |
| 1 | 2S1P 18650 pack, 7.4 V 3000 mAh, with BMS | rear battery bay | 95 g |
| 1 | MP1584 buck 7.4 to 5 V 3 A | logic + phone top-up | 3 g |
| 1 | KCD1 rocker switch | main power, rear face | 3 g |
| 8 | F688ZZ flanged bearing 8x16x5 | 2 per bogie hub | 4 g |
| 4 | M8 x 60 shoulder bolt + nut | bogie pivots, through the printed outriggers | 24 g |
| 8 | 3 mm x 21 mm steel pin | dual-carrier roll pins, pressed into the leg-end boss | 1.2 g |
| 16 | 3x5x3 mm flanged oilite bushing | 2 per dual carrier (front and rear bridge) | 0.5 g |
| 2 | bogie tie: 0.5 mm Dyneema (UHMWPE) cable, ~0.5 m | front post -> sheave -> rear post, one per side | 0.3 g |
| 2 | extension spring 0.1 N/mm (0.4 mm music wire, 4 mm OD, ~55 coils) | in series with the cable, 30 mm pre-stretch = 3 N | 1 g |
| 2 | M3 turnbuckle | sets the tie preload (3 N; 1.8 N is still enough in sim) | 1.5 g |
| 6 | M3 x 25 screw + nyloc (4 cable posts) / M3 x 35 (2 sheave axles) | posts in the bogie levers' outer (front) or inner (rear) hole | 1-1.4 g |
| 2 | warm-white 5 mm LEDs | headlights | |
| 16 | printed TPU 95A tyres (56 x 22, chevron) + symmetric PLA hubs | | 20 g + 9 g |
| 1 set | printed PLA: tub, lid, 2 hatches, 4 outriggers, mast, ember cradle, 4 bogies (with tie levers), 8 dual carriers, trays, 2 sheave posts, 2 sheaves | warm grey `#B9B3A8`, ember `#FF5B1F` | ~720 g |
| 1 | iPhone 13 | 146.7 x 71.5 x 7.65, 174 g | 174 g |

## Wiring plan (4 drive channels, pins from robot.yaml `firmware.boards.esp32s3`)

```
2S pack -- BMS -- KCD1 -- +VBAT (7.4 V) --+-- TB6612 #A VM --- FL (left front bogie: wheels L1-L4, 2 TT motors parallel)
                                          |                 `- RL (left rear bogie:  wheels L5-L8)
                                          +-- TB6612 #B VM --- FR (right front bogie: R1-R4)
                                          |                 `- RR (right rear bogie:  R5-R8)
                                          +-- MP1584 -> 5 V -> ESP32-S3 5V, phone USB top-up (optional)
                                          `-- divider 100k/47k -> GPIO1 (vbat_adc)
ESP32-S3: FL in1/in2 = GPIO4/5, RL = 6/7, FR = 15/16, RR = 17/18 (PWM 20 kHz via LEDC), STBY = GPIO10,
          I2C SDA 8 / SCL 9 -> MPU-6050, status LED GPIO48. TB6612 VCC = 3.3 V; PWMx tied high, INx get PWM.
```

Motor leads run inside the bogie legs to a 4-pin connector per bogie at the pivot (enough slack for +-35 deg).
In each dual the two motors sit back to back (mirror images), so the **inner motor's leads are swapped** relative
to the outer motor. Then all four motors of a channel turn their tyres forward for the same command.
The right side is inverted in firmware.

**Current check (must fix before hardware):** a TT motor stalls at about 1.5 A at 6 V, so 2 in parallel can
draw 3-4 A on one TB6612 channel, against 1.2 A continuous / 3.2 A peak. The sim's worst sustained total draw is
about 2.3 A (turning in place). Either use **4 x TB6612 (8 channels, 2 motors each, with the A/B outputs paralleled)**
or a higher-current dual driver (DRV8874 x 4, or a DRV8412). The firmware keeps the 4-channel logic either way.

## Firmware (status: builds, untested on hardware — see docs/BRINGUP.md and firmware/)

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
- `robots/rover/sim/rover_sim.py` is the reference for all of the above. Port its constants (`YAW_KP/KI`,
  `FF_GAIN`, `FF_STATIC_DUTY`, `LOW_BATT_MV`) into `rover_config.h`.

## Not yet verified

- All masses are CAD estimates (printed parts use a shell + 20 % infill model). Weigh the prototype and set
  `mass_properties.measured`.
- The TT motor torque and current figures are typical values for generic 1:120 TT motors. Bench-test one at 7.4 V.
- Each tyre hangs on a 5.4 mm plastic shaft stub through an 18 mm hub boss. Check for wobble on the first print.
- MuJoCo uses isotropic tyre friction and cylinder contacts. The real chevron tread on loose ground will turn
  more easily and climb less well than the sim shows.
- The FreeCAD model has no fasteners or wiring detail beyond lumped masses, and has not been print-tested.
- The bogie tie is modelled as an ideal cable with a linear spring. Dyneema creeps, so check the preload (3 N =
  30 mm spring stretch) after the first runs. Sheave friction and the spring's initial tension are not modelled.
