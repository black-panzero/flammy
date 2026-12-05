# Flamy Wire Protocol v1 ("FWP1")

The one binary protocol every link speaks: iPhone ⇄ ESP32 (BLE), Studio ⇄ ESP32 (Wi-Fi UDP),
Studio ⇄ simulated robot (UDP on localhost), and USB serial (COBS-framed, optional).

**Source of truth:** `studio/perceptx_studio/protocol.py` (reference implementation) and
`protocol/test_vectors.json` (generated from it). Every other implementation (C++ firmware,
Swift iOS, JS) MUST encode the vectors byte-for-byte and decode them back.
Regenerate vectors: `python3 -m perceptx_studio.protocol --vectors > ../protocol/test_vectors.json` (run inside `studio/`).

## Frame

All multi-byte fields little-endian.

| off | size | field | notes |
|---|---|---|---|
| 0 | 1 | magic | `0xF1` |
| 1 | 1 | version | `0x01` |
| 2 | 1 | type | message type (table below) |
| 3 | 1 | seq | sender's rolling counter, u8 |
| 4 | 1 | src | 1 phone · 2 studio · 3 robot · 4 sim-robot · 5 gamepad-local |
| 5 | 1 | len | payload length (0–232) |
| 6 | len | payload | |
| 6+len | 2 | crc | CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF, no reflect, xorout 0) over bytes `0 .. 5+len`, stored LE |

Max frame = 240 bytes, so one frame always fits one BLE notification (MTU 247) and one UDP datagram.
UDP: one frame per datagram. BLE: one frame per write / notification. Serial: COBS-encode each frame, terminate with `0x00`.

## Transports

| link | details |
|---|---|
| BLE | Service `6E400001-B5A3-F393-E0A9-E50E24DCCA9E` · RX (client→robot, write-without-response) `6E400002-…` · TX (robot→client, notify) `6E400003-…` (Nordic-UART-style UUIDs, so generic BLE tools can poke it). Advertised name `Flamy-XXXX` (last 2 MAC bytes hex). Request MTU 247. |
| Wi-Fi UDP | Robot listens on UDP **4210**. Telemetry is sent back to the source address/port of the last client that sent HELLO/HEARTBEAT (up to 3 subscribers). Discovery: client broadcasts HELLO to `255.255.255.255:4210`; robot answers with INFO. mDNS `flamy.local` when available. |
| Sim robot | Same as Wi-Fi UDP on `127.0.0.1:4211`, src = 4. |
| Wi-Fi provisioning | WIFI_SET over BLE; robot stores in NVS and joins as STA. If no credentials / join fails for 20 s → soft-AP `Flamy-XXXX` (password `flamy1234`) at 192.168.4.1. |

## Control ownership & safety (enforced by firmware)

- ESTOP from **any** source always wins → state ESTOP, motors disabled until ARM.
- DRIVE is accepted only from the current **owner**. First source to send ARM or CLAIM becomes owner. CLAIM transfers ownership (phone has priority: a studio CLAIM is refused while the phone sent a frame within the last 1 s unless flag `force`=1).
- Every DRIVE carries `ttl_ms` (≤ 1000). When it expires with no new DRIVE, setpoint ramps to 0 (robot keeps balancing). No frame of any kind from the owner for `cmd_timeout_ms` → fault CMD_TIMEOUT, setpoint 0.
- |pitch| > `fall_angle_deg` → motors off, state FALLEN. Re-arms automatically when held upright (|pitch| < 5° for 1 s) **only** if armed.
  Robots with a kickstand (Flamy, `stand_auto` = 1) catch the fall on the stand instead — see "Kickstand, get-up and skills".

## Message types

### Client → robot

| type | name | payload |
|---|---|---|
| 0x01 | HEARTBEAT | `u32 t_ms` |
| 0x02 | HELLO | `u8 role` (1 phone, 2 studio), `char[16] name` (NUL-padded) → robot replies INFO + all PARAMs |
| 0x10 | DRIVE | `i16 v_mm_s`, `i16 w_mrad_s`, `u16 ttl_ms` |
| 0x11 | ESTOP | — |
| 0x12 | ARM | `u8 arm` (1 arm, 0 disarm) |
| 0x13 | MODE | `u8 mode` — 0 IDLE, 1 BALANCE, 2 WHEELS_TEST (robot on a stand, open-loop wheel speed = DRIVE), 3 CALIBRATE_IMU |
| 0x14 | CLAIM | `u8 force` |
| 0x15 | DRIVE3 | `i16 vx_mm_s`, `i16 vy_mm_s`, `i16 w_mrad_s`, `u16 ttl_ms` — holonomic drive (crab sidesteps). Robots that can't strafe ignore vy. Same ownership/TTL rules as DRIVE. |
| 0x16 | STAND | `u8 mode` (0 STOW, 1 DEPLOY to the rest angle, 2 AUTO = firmware decides), `i16 angle_cdeg` (rest angle of the body from the ground, 100–6000; 0 = param `stand_rest_deg`, or `front_rest_deg` for the front stand), optional `u8 which` (0 rear, 1 front, 2 both; **absent = 0**, and senders omit it for 0 so robots without a front stand keep accepting the 3-byte payload). Owner only → ACK (1 refused: STOW while resting/lowering/getting up, ESTOP, or which = front on a robot without a (enabled) front stand; 3 not owner; 2 bad payload/angle/which > 2/length not 3 or 4). which = both on a robot without a front stand applies to the rear stand |
| 0x17 | SKILL | `u8 skill_id`, `u8 action` (0 stop, 1 start), `i16 arg` (skill-specific: turn angle in cdeg, drive distance in mm, …). Owner only → ACK (0 ok, 1 refused in this state, 3 not owner, **4 unknown skill**) |
| 0x20 | PARAM_SET | `u8 id`, `f32 value` → robot replies PARAM (the clamped, applied value) |
| 0x21 | PARAM_GET | `u8 id` (`0xFF` = all) |
| 0x22 | PARAM_SAVE | — persist all params to NVS → ACK |
| 0x23 | WIFI_SET | `u8 ssid_len`, `ssid bytes`, `u8 pass_len`, `pass bytes` → ACK. Any link (BLE, UDP, USB serial). `ssid_len` 0 (and `pass_len` 0) = forget the stored network → soft-AP. The robot logs `Wi-Fi status: STA <ip> '<ssid>'` \| `AP <ip> '<name>'` \| `JOINING '<ssid>'` on every change and every HELLO |
| 0x24 | EMOTE_LED | `u8 r, u8 g, u8 b, u8 pattern` (0 solid, 1 breathe, 2 blink) — optional status LED |

### Robot → client

| type | name | payload |
|---|---|---|
| 0x80 | STATE | see below, sent at `telem_hz` (default 50) |
| 0x81 | PARAM | `u8 id`, `f32 value` |
| 0x82 | INFO | `u8 proto_ver`, `u8 board`, `u8 motor`, `u8 caps`, `char[16] fw_version`, `char[16] name` |
| 0x83 | LOG | `u8 level` (0 debug,1 info,2 warn,3 error), `utf8 text` (rest of payload) |
| 0x84 | ACK | `u8 acked_type`, `u8 acked_seq`, `u8 status` (0 ok, 1 refused, 2 bad payload, 3 not owner, 4 unknown skill) |
| 0x85 | JOINTS | `u8 count`, then `count × i16` angle in mrad (≤ 64). Order defined by the robot manifest `joints:` list. Sent at ≤ 20 Hz by robots with articulated joints (Flamy: `[stand_joint, front_stand_joint]`, 0 = stowed; a Flamy without the front stand sends only `[stand_joint]`). |
| 0x86 | IMU | 21 bytes at `telem_hz`: `u32 t_ms`, `i16 ax, ay, az` (mg, body frame, x forward, z up), `i16 gx, gy, gz` (0.1 °/s, bias removed), `i16 pitch` (0.01°, fused = STATE pitch), `i16 roll` (0.01°, from accel), `u8 accel_trust` (0–255 = complementary-filter accel weight scale, 255 = \|a\| is exactly 1 g) |
| 0x87 | ACTUATORS | 20 or 24 bytes at `telem_hz`: `u32 t_ms`, `i16 thrust_l, thrust_r` (wheel acceleration command, mm/s²), `i16 duty_l, duty_r` (‰, −1000…1000: DC PWM duty; steppers report commanded wheel speed / `max_speed_mm_s`), `i16 stand_cdeg` (measured/estimated rear stand joint angle, 0.01°, 0 = stowed), `i16 stand_cmd_cdeg` (commanded stand angle), `u8 phase`, `u8 skill_id` (0 none), `u16 skill_t_ms` (time in the running skill, saturates); **robots with a front kickstand append** `i16 front_stand_cdeg`, `i16 front_stand_cmd_cdeg` (24 bytes). Decoders MUST accept both lengths (20 bytes = no front stand: `front_stand_deg` null in `to_dict`) |

`board`: 0 ESP32, 1 ESP32-S2, 2 ESP32-S3, 3 ESP32-C3, 4 ESP32-C6, 255 sim.
`motor`: 0 stepper (A4988/DRV8825/MP6500/TMC2208 STEP-DIR), 1 DC H-bridge (DRV8833/TB6612/L298N), 2 serial bus servos (crab), 3 multi-channel DC (rover).
`caps` bits: 0x01 BLE, 0x02 Wi-Fi, 0x04 wheel encoders, 0x08 status LED, 0x10 battery sense.

### STATE payload (35 bytes)

| field | type | unit |
|---|---|---|
| t_ms | u32 | ms since boot |
| pitch | i16 | 0.01 deg (+ = nose/top forward), valid over ±180° (lying on the back ≈ −90°) |
| pitch_rate | i16 | 0.1 deg/s |
| yaw_rate | i16 | 0.1 deg/s (+ = CCW seen from above) |
| v_left | i16 | mm/s wheel ground speed |
| v_right | i16 | mm/s |
| x | i32 | mm odometry |
| y | i32 | mm |
| heading | i16 | 0.01 deg, wrapped ±180 |
| vbat | u16 | mV |
| state | u8 | 0 BOOT, 1 IDLE, 2 ARMED_WAIT, 3 BALANCING, 4 FALLEN, 5 ESTOP, 6 WHEELS_TEST, 7 CALIBRATING, 8 ACTIVE (armed and moving; robots that don't balance), 9 GETTING_UP, 10 RESTING (on the kickstand), 11 LOWERING (rest-down or fall catch in progress) |
| faults | u8 | bits: 0x01 IMU, 0x02 LOW_BATT, 0x04 CMD_TIMEOUT, 0x08 TILT, 0x10 MOTOR, 0x20 BROWNOUT |
| owner | u8 | src id of current owner, 0 none |
| cmd_v | i16 | mm/s active (ramped) setpoint |
| cmd_w | i16 | mrad/s |
| loop_us | u16 | measured control loop period |

## Parameters

| id | name | default | min | max | unit |
|---|---|---|---|---|---|
| 1 | kp_pitch | 1.4066 | 0 | 5 | (m/s²)/deg → wheel accel cmd |
| 2 | ki_pitch | 0.0 | 0 | 5 | |
| 3 | kd_pitch | 0.0558 | 0 | 1 | per deg/s |
| 4 | kp_speed | 0.0183 | 0 | 1 | deg per (mm/s) error → target pitch |
| 5 | ki_speed | 0.0014 | 0 | 1 | |
| 6 | k_yaw | 1.0 | 0 | 5 | yaw-rate feedforward gain |
| 7 | kp_yaw | 0.19 | 0 | 1 | yaw-rate feedback (proportional; the integral gain is kp_yaw / 0.1 s) |
| 8 | pitch_trim_deg | 0.0 | -10 | 10 | balance point offset |
| 9 | max_tilt_deg | 8.0 | 1 | 20 | clamp of speed-loop target pitch |
| 10 | fall_angle_deg | 40.0 | 15 | 180 | 180 = the motors are never cut for tilt |
| 11 | max_speed_mm_s | 900 | 50 | 2000 | |
| 12 | max_accel_mm_s2 | 1500 | 100 | 10000 | setpoint ramp |
| 13 | cmd_timeout_ms | 500 | 100 | 5000 | |
| 14 | comp_alpha | 0.9938 | 0.5 | 0.999 | complementary filter gyro weight |
| 15 | wheel_diameter_mm | 90 | 30 | 300 | |
| 16 | track_mm | 176 | 50 | 500 | wheel centre-to-centre |
| 17 | steps_per_rev | 3200 | 200 | 51200 | full steps × microsteps (stepper) or encoder counts/rev (DC) |
| 18 | vbat_scale | 4.03 | 1 | 20 | divider ratio |
| 19 | vbat_low_mv | 10500 | 3000 | 30000 | |
| 20 | telem_hz | 50 | 5 | 100 | |
| 21 | invert_left | 0 | 0 | 1 | |
| 22 | invert_right | 1 | 0 | 1 | |
| 23 | max_turn_mrad_s | 3000 | 100 | 10000 | |
| 24 | kp_motor_dc | 0.8 | 0 | 10 | DC only: wheel accel cmd → PWM duty |
| 25 | deadband_dc | 0.06 | 0 | 0.9 | DC only: the PWM duty at which the motors start to turn. duty = deadband + (1 - deadband) x command, so the command range covers the part of the duty range that moves the wheels. Measure it (Studio: Live > Motor start test) and set it a little under |
| 26 | stand_rest_deg | 45 | 1 | 60 | body angle from the ground when resting on the kickstand (90 = upright) |
| 27 | stand_auto | 1 | 0 | 1 | 1: firmware deploys the stand on a fall / disarm and stows it when balancing |
| 28 | getup_enable | 1 | 0 | 1 | 1: ARM while RESTING / FALLEN runs the get_up skill |
| 29 | stand_speed_dps | 120 | 10 | 600 | stand servo slew limit for controlled moves (catch uses the servo's full speed) |
| 30 | getup_max_tries | 3 | 1 | 10 | get_up attempts before giving up (FALLEN + LOG warn) |
| 31 | stand_trim_deg | 0 | -20 | 20 | servo horn offset: added to every stand command |
| 32 | front_stand_enable | 1 | 0 | 1 | 1: the front kickstand is used (catches forward falls, face-down get-up). Ignored without the servo (`PIN_FRONT_STAND` -1 / no `front_stand_joint`) |
| 33 | front_rest_deg | 50 | 30 | 60 | body angle from the ground when resting forward on the front stand (90 = upright); ≥ 30 keeps the phone off the floor |
| 34 | front_stand_trim_deg | 0 | -20 | 20 | front servo horn offset |
| 35 | neck_pan_deg | 0 | -90 | 90 | phone head pan target, + = look left. **Command, not a tuning**: `PARAM_SET` moves the head (MG90S on `PIN_NECK_PAN`; ignored without the servo). The head centres itself while the robot is fallen, getting up or lowering |
| 36 | neck_tilt_deg | 0 | -30 | 60 | phone head tilt target, + = look up (`PIN_NECK_TILT`) |
| 37 | neck_speed_dps | 180 | 10 | 600 | slew rate of both neck servos |
| 38 | bal_mode | 0 (1 on the TT DC Flamys) | 0 | 1 | balance law: 0 = acceleration law above, 1 = direct (PID on tilt → motor duty) for DC motors without encoders; see robots/flamy_shell/docs/DIRECT_BALANCE_PLAN.md |
| 39 | bal_kp | 0.08 | 0 | 1 | direct law: duty per degree of tilt |
| 40 | bal_ki | 0.5 | 0 | 5 | direct law: duty per degree·second. The term that balances (a geared DC motor is a speed source): must exceed about 0.13 |
| 41 | bal_kd | 0.0025 | 0 | 0.1 | direct law: duty per degree/second |
| 42 | imu_cal | 0 | 0 | 2 | command, disarmed and still: 1 = this pose is upright (the firmware learns the IMU mounting from gravity, any orientation; pitch reads 0 here and `pitch_trim_deg` becomes 0), 2 = it now leans forward ≥ 8° (fixes which way is forward). Stored in NVS; reads back 0 |
| 43 | dc_pulse_band | 0 | 0 | 0.5 | DC motors, direct law: a command under this fraction of full speed is sent as pulses of this size (sigma-delta at the control rate), so a small correction is a few short kicks above the motors' start duty rather than one full kick every tick. 0 = off (0.9.4 behaviour); shell profile 0.25 |
| 44 | k_accel_lean | 0 | 0 | 0.1 | Direct law: degrees of lean put on the target per mm/s² of commanded acceleration, forward while the command rises and back while it falls (take-off and stop without waiting for the speed error). 0 = off; shell 0.02 |

## Control law (firmware and sim-robot must match)

At 200 Hz (stepper, DC):
1. `pitch` from complementary filter, with the accel weight scaled down when |a| deviates from 1 g
   (Eric Wang's "modified complementary filter" from the reference deck).
2. Speed loop (PI, 50 Hz decimated): `target_pitch = clamp(kp_speed·(cmd_v − v_meas) + ki_speed·∫, ±max_tilt) + pitch_trim`.
   Sign: to accelerate forward the body must lean forward, so `target_pitch` grows with positive speed error.
3. Pitch loop (PD): `a_cmd = kp_pitch·(pitch − target_pitch) + kd_pitch·pitch_rate` (m/s², wheel accel). Positive pitch (leaning forward) → drive wheels forward.
4. Integrate `a_cmd` into the common wheel speed `v_wheel` (stepper: `FastAccelStepper::moveByAcceleration`-style; DC: duty = kp_motor_dc·a_cmd + feedforward + deadband).
5. Yaw: `dv = (k_yaw·cmd_w + kp_yaw·(e + I/0.1 s)) · track/2` with `e = cmd_w − yaw_rate` (gyro) and `I = ∫e dt` (its term limited to ±3 rad/s, cleared when the controller resets); left = v_wheel − dv, right = v_wheel + dv. The integral makes the robot reach the commanded turn rate when the wheels are not speed-servoed (DC motors without encoders) or the tyres scrub. Balance comes first: `|dv| ≤ max_speed − |v_wheel|`, so a fast drive with a fast turn never clips one wheel; at speed the reachable turn rate is `(max_speed − |v|) / (track/2)`.
6. Clamp to `max_speed_mm_s`.

## Kickstand, get-up and skills (Flamy)

The general case first: a kickstand on a servo strong enough to carry the body (no current Flamy has one, see
"Parking leg" below). Such a kickstand on the back (`stand_joint`, 0 = stowed flat against the back, + = swinging down/back,
0 … ~125°) catches the body and holds it leaning back at `stand_rest_deg` from the ground. The phone faces forward,
so leaning back keeps it off the floor. An optional **front kickstand** (`front_stand_joint`, 0 = stowed flat against
the front, + = swinging forward/down; param `front_stand_enable`) mirrors it: it catches forward falls and holds the
body leaning forward at `front_rest_deg` (30–60°) — a protection pose that keeps the phone and bumper off the floor,
not a parking pose (the screen faces the floor) — and levers a face-down body back up. Without it everything below
behaves as with the rear stand alone. The sim virtual firmware and the ESP32 firmware run the same supervisor:

```
BALANCING --|pitch| > fall_angle, stand_auto--> LOWERING(phase catch: stand deploys at full speed)
          --body on the stand--> RESTING (motors off)          [stand can't catch: FALLEN, e.g. a forward fall]
BALANCING --ARM(0), stand_auto--> LOWERING(rest_down: stand to the ground, lean back, lower to the rest angle) --> RESTING
RESTING | FALLEN | IDLE-lying --ARM(1) or SKILL get_up, getup_enable--> GETTING_UP(get_up) --> BALANCING (stand stows)
GETTING_UP --fails getup_max_tries times--> FALLEN (+ LOG warn, disarmed)
ESTOP (any state) --> motors off, stand goes to / stays DEPLOYED (the safe state), latched until ARM(1)
IDLE --ARM(1)--> ARMED_WAIT --within 45 deg (or fall_angle_deg) of upright, next tick--> BALANCING   (fw 0.9.3: the
                                        balance loop rights the body itself; no lifting or wheel spin)
BALANCING --DC duty saturated, body still (< 3 deg) for 2 s--> IDLE, disarmed ("wheels not moving at full power")
```

**Parking leg (Flamy 1, 2 and 3 as built: the stand servo is an MG90S).** An MG90S cannot lift the body or stop a
fall, so on these robots the stand is a parking leg (skill runtime `StandGeometry` kind TAIL; firmware `STAND_TAIL`,
sim: MJCF numeric `stand_park_only` / the robot's own sim class). The states and frames are the same, the skills do less:

```
BALANCING --ARM(0), stand_auto--> LOWERING(rest_down: leg down to its stop while balancing, lean back, wheels off,
          the body settles on the foot) --> RESTING at the robot's one park lean (motors off)
RESTING | IDLE-parked --ARM(1) or SKILL get_up--> GETTING_UP(get_up: the balance loop takes over from the park lean,
          the leg stows near upright) --> BALANCING
BALANCING --|pitch| > fall_angle--> LOWERING(catch) --> FALLEN   (the leg only goes down if the body is still above
          the park lean, which a real fall never is: there is no catch)
FALLEN on its back --ARM(1)--> GETTING_UP --fails getup_max_tries times without moving the leg--> FALLEN + LOG
          "get-up failed after N tries: help me up"
ESTOP: the leg goes down if its path is clear, else it stays where it is
```

`stand_rest_deg` and the `angle_cdeg` of STAND are ignored (one lean, set by the leg's hard stop). STAND DEPLOY = leg
down, STOW = leg up. "IDLE-parked" = disarmed within 2.5° of the park lean (e.g. after a reboot on the leg). The
`stand_push` phase never occurs. Face down, get_up still tries the wheel throw (swing_up).

With the front stand the transitions are the same; the skills pick the stand by the side the body is on:

```
BALANCING --forward fall--> LOWERING(catch: front stand out at full speed to the alpha-45 angle, then slowly to
          front_rest_deg; wheels held 0.6 s; rear stays stowed) --on the front stand--> RESTING (leaning forward)
          [fell too fast: nose + phone guard on the floor -> FALLEN, the front stand props the nose]
RESTING(forward) | FALLEN(face down) --ARM(1)--> GETTING_UP(get_up: detect -> stand_push with the FRONT leg, wheels
          free -> balance)     [push stalled with the wheels on the floor -> swing_up (wheel throw) -> balance]
ESTOP: each stand deploys unless the body lies beyond fall_angle on the OTHER side: upright both deploy (the fall
          direction is not known yet, the off-side leg ends up in the air), face down only the front, on the back
          only the rear (a robot without a front stand: the rear always deploys, as before)
```

"IDLE-lying" = disarmed with |pitch| > `fall_angle_deg` (e.g. after a reboot on the stand). A robot held at a
small tilt still goes to ARMED_WAIT; if it then lies beyond `fall_angle_deg` while armed (it fell back over before
balancing), ARMED_WAIT goes to GETTING_UP. The stand never deploys while the robot lies face down (pitch >
`fall_angle_deg`): the rear leg would lever the nose up (ESTOP excepted, which always deploys). ARM(0) during RESTING/FALLEN just disarms; ARM(0) during GETTING_UP aborts the
skill and the stand catches the body (RESTING). With `stand_auto` = 0 a fall goes to FALLEN and ARM(0) to IDLE, as on
robots without a stand.

`phase` (ACTUATORS): 0 none, 1 detect (settling / checking the pose), 2 stand_push (stand lifts the body), 3 swing_up
(wheel thrust only, no stand help), 4 catch (falling: stand deploying), 5 balance (wheels took over, stand stowing),
6 lower (rest_down: leaning back onto the stand), 7 settle (lowering to the rest angle, then motors off).

Skill ids: 1 balance, 2 get_up, 3 rest_down, 4 turn_left, 5 turn_right, 6 spin_in_place, 7 drive_straight, 8 catch
(internal: started by the supervisor on a fall and reported in ACTUATORS `skill_id` during the catch; SKILL start of
8 → ACK 4 unknown skill); ids 32–63 are robot-package custom skills (the crab's moves: "Crab moves" below; 64–127: setup skills)
(`robots/<id>/skills/`, see docs/FLAMY_SKILLS_PLAN.md §3.4). SKILL start rules: 1 balance = ARM(1); 2 get_up from
RESTING/FALLEN/IDLE-lying; 3 rest_down from BALANCING (= ARM(0) with a stand); 4–7 only while BALANCING, arg = turn
angle in cdeg (4/5/6, default 9000 / 9000 / 36000) or distance in mm (7, default 500), they end by themselves and
any DRIVE from the owner cancels them. SKILL stop of a running motion skill ends it; stop of get_up = ARM(0).

## Setup skills (SKILL ids 64–127, every robot)

Bring-up and maintenance routines run from Studio's Setup page, declared per robot in `robot.yaml` `skills:`
(`{name: {id, arg?, title, description, needs: [disarmed|armed|lifted], timeout_s?, expect?, ranges?}}`).
Skill id ranges: 1–31 built-in motion skills (Flamy, above), 32–63 robot-package motion skills, **64–127 setup
skills**, 128–255 reserved. 64 is `imu_check` on every robot.

| robot | id | name | does |
|---|---|---|---|
| all | 64 | imu_check | 1 s still: pitch, roll, gyro bias + noise, \|a\|; PASS when \|bias\| < 1 °/s per axis, noise < 0.5 °/s, \|a\| = 1 ± 0.1 g |
| rover | 65 | channel_test | each of the 8 channels forward then back for 0.4 s at `arg` % duty (default 40), in pin order lff lfr lrf lrr rff rfr rrf rrr |
| rover | 66 | suspension_check | sim: drives over the step lane and reports each joint's swing. Firmware: **ACK 1** + a LOG (a manual check) |
| crab | 65 | servo_scan | pings servo ids 1–18 and reads position, voltage, temperature |
| crab | 66 | zero_pose | torque on, all joints to 0 (legs straight) over 1.5 s, reports done, holds `arg` s (default 60) or until SKILL stop |
| crab | 67 | stand_test | stand up, hold 3 s, sit; PASS when level (< 10°) and the IK stayed reachable |

Rules (firmware and sims): SKILL start of a setup skill is accepted only while the robot is **IDLE** (disarmed,
not ESTOP / CALIBRATING) and no other setup skill runs, else ACK 1 + a LOG with the reason. With no owner the
sender becomes the owner; another client gets ACK 3. Unknown ids → ACK 4. SKILL stop (action 0) is always ACK 0
and ends the running skill (FAIL "stopped"; for zero_pose it also releases the held pose). ESTOP, ARM(1), MODE
or any state change aborts a running setup skill (FAIL "aborted …").

**Reporting (LOG 0x83).** A run logs `skill <name> start`, then one line per item,
`<label> key=value key=value … ok|PASS|FAIL [- note]` (e.g. `servo 7 id=7 joint=leg2_coxa pos=2048 deg=+0.0
volt=12.1 temp=31 err=0 ok`, `ch 6 name=rfr side=right … FAIL - reversed`), and always ends with exactly one
**finish line**, the done signal (SKILL has no completion frame):

    skill <name> done PASS <summary>
    skill <name> done FAIL <summary>

ACTUATORS `skill_id` / `skill_t_ms` show the running setup skill on robots that send ACTUATORS (rover firmware).
Shared firmware helpers: `firmware/common/lib/setup_skills` (line queue, finish line, the IMU check).

## Crab moves (SKILL ids 32–51, crab)

Short expressive motions ("emotes") the crab plays while standing, so a brain (LLM, phone app, Studio) can show a
mood alongside the phone's face emote. Catalogue: `robots/crab/robot.yaml` `moves:` (`{name: {id, title, face,
duration_s, description, arg?}}`, `face` = the suggested phone face emote). Engine: `robots/crab/sim/crab_moves.py`,
ported 1:1 to `robots/crab/firmware/lib/crab_moves` (reference vectors in `firmware/test/data/moves_reference.json`).

| id | name | id | name | id | name | id | name |
|---|---|---|---|---|---|---|---|
| 32 | hello | 37 | bounce | 42 | look_around | 47 | shuffle |
| 33 | nod_yes | 38 | hula | 43 | tap | 48 | sleepy |
| 34 | shake_no | 39 | shimmy | 44 | clap | 49 | shiver |
| 35 | bow | 40 | scared | 45 | victory | 50 | leg_wave |
| 36 | sway | 41 | stretch | 46 | spin (arg = angle in deg, + left, default 360) | 51 | stomp |

They travel as plain `SKILL` frames on the robot link, with the same rules as `DRIVE3`:
- **Start** (action 1) only while **ACTIVE** (standing), else ACK 1 + LOG `move <name> refused: stand up first`;
  only from the **owner** (ACK 3 otherwise); ids 32–63 that are not moves → ACK 4.
- A new move while one plays replaces it (the running one blends back to the stance in 0.4 s first).
- **Stop** (action 0) of the running id ends it (blend back); a `DRIVE`/`DRIVE3` that moves cancels it; ARM(0) lets it
  blend back, then sits; ESTOP / a fall / any limp request aborts it at once.
- Pose moves keep the planted feet still and move the body over them (some lift one or two legs to gesture);
  `spin` and `shuffle` walk with the current gait. Every move ends on the stance it started from.
- LOG (0x83) lines, the done signal: `move <name> start`, `move <name> done`, `move <name> stopped: <why>`
  (`stopped`, `next move`, `drive command`, `disarmed`, `aborted`). Firmware ACTUATORS `skill_id` / `skill_t_ms`
  report the running move.

## Multi-robot notes (rover, crab)

- STATE is shared by all robots. For non-balancers: `pitch`/`pitch_rate` are body pitch, `v_left`/`v_right`
  are the left/right side ground speeds (crab: the commanded body velocity projected onto the sides),
  `state` uses IDLE → (ARM) → ACTIVE, and FALLEN means tipped over (|roll| or |pitch| > fall angle).
- Param ids are per robot. Flamy's table is the core table, ids 1–34 (`protocol.py` PARAMS, no manifest `params:`).
  Every other robot manifest (`robots/<id>/robot.yaml`) lists its own params under `params:` using ids 32–127.
  A robot rejects unknown ids with ACK status 2.
