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
| 0x20 | PARAM_SET | `u8 id`, `f32 value` → robot replies PARAM (the clamped, applied value) |
| 0x21 | PARAM_GET | `u8 id` (`0xFF` = all) |
| 0x22 | PARAM_SAVE | — persist all params to NVS → ACK |
| 0x23 | WIFI_SET | `u8 ssid_len`, `ssid bytes`, `u8 pass_len`, `pass bytes` → ACK |
| 0x24 | EMOTE_LED | `u8 r, u8 g, u8 b, u8 pattern` (0 solid, 1 breathe, 2 blink) — optional status LED |

### Robot → client

| type | name | payload |
|---|---|---|
| 0x80 | STATE | see below, sent at `telem_hz` (default 50) |
| 0x81 | PARAM | `u8 id`, `f32 value` |
| 0x82 | INFO | `u8 proto_ver`, `u8 board`, `u8 motor`, `u8 caps`, `char[16] fw_version`, `char[16] name` |
| 0x83 | LOG | `u8 level` (0 debug,1 info,2 warn,3 error), `utf8 text` (rest of payload) |
| 0x84 | ACK | `u8 acked_type`, `u8 acked_seq`, `u8 status` (0 ok, 1 refused, 2 bad payload, 3 not owner) |
| 0x85 | JOINTS | `u8 count`, then `count × i16` angle in mrad (≤ 64). Order defined by the robot manifest `joints:` list. Sent at ≤ 20 Hz by robots with articulated joints. |

`board`: 0 ESP32, 1 ESP32-S2, 2 ESP32-S3, 3 ESP32-C3, 4 ESP32-C6, 255 sim.
`motor`: 0 stepper (A4988/DRV8825/MP6500/TMC2208 STEP-DIR), 1 DC H-bridge (DRV8833/TB6612/L298N), 2 serial bus servos (crab), 3 multi-channel DC (rover).
`caps` bits: 0x01 BLE, 0x02 Wi-Fi, 0x04 wheel encoders, 0x08 status LED, 0x10 battery sense.

### STATE payload (35 bytes)

| field | type | unit |
|---|---|---|
| t_ms | u32 | ms since boot |
| pitch | i16 | 0.01 deg (+ = nose/top forward) |
| pitch_rate | i16 | 0.1 deg/s |
| yaw_rate | i16 | 0.1 deg/s (+ = CCW seen from above) |
| v_left | i16 | mm/s wheel ground speed |
| v_right | i16 | mm/s |
| x | i32 | mm odometry |
| y | i32 | mm |
| heading | i16 | 0.01 deg, wrapped ±180 |
| vbat | u16 | mV |
| state | u8 | 0 BOOT, 1 IDLE, 2 ARMED_WAIT, 3 BALANCING, 4 FALLEN, 5 ESTOP, 6 WHEELS_TEST, 7 CALIBRATING, 8 ACTIVE (armed and moving; robots that don't balance) |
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
| 7 | kp_yaw | 0.19 | 0 | 1 | yaw-rate feedback |
| 8 | pitch_trim_deg | 0.0 | -10 | 10 | balance point offset |
| 9 | max_tilt_deg | 8.0 | 1 | 20 | clamp of speed-loop target pitch |
| 10 | fall_angle_deg | 40.0 | 15 | 70 | |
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
| 25 | deadband_dc | 0.06 | 0 | 0.5 | DC only: PWM duty deadband |

## Control law (firmware and sim-robot must match)

At 200 Hz (stepper, DC):
1. `pitch` from complementary filter, with the accel weight scaled down when |a| deviates from 1 g
   (Eric Wang's "modified complementary filter" from the reference deck).
2. Speed loop (PI, 50 Hz decimated): `target_pitch = clamp(kp_speed·(cmd_v − v_meas) + ki_speed·∫, ±max_tilt) + pitch_trim`.
   Sign: to accelerate forward the body must lean forward, so `target_pitch` grows with positive speed error.
3. Pitch loop (PD): `a_cmd = kp_pitch·(pitch − target_pitch) + kd_pitch·pitch_rate` (m/s², wheel accel). Positive pitch (leaning forward) → drive wheels forward.
4. Integrate `a_cmd` into the common wheel speed `v_wheel` (stepper: `FastAccelStepper::moveByAcceleration`-style; DC: duty = kp_motor_dc·a_cmd + feedforward + deadband).
5. Yaw: `dv = (k_yaw·cmd_w + kp_yaw·(cmd_w − yaw_rate)) · track/2`; left = v_wheel − dv, right = v_wheel + dv.
6. Clamp to `max_speed_mm_s`.

## Multi-robot notes (rover, crab)

- STATE is shared by all robots. For non-balancers: `pitch`/`pitch_rate` are body pitch, `v_left`/`v_right`
  are the left/right side ground speeds (crab: the commanded body velocity projected onto the sides),
  `state` uses IDLE → (ARM) → ACTIVE, and FALLEN means tipped over (|roll| or |pitch| > fall angle).
- Param ids 1–25 belong to Flamy. Each robot manifest (`robots/<id>/robot.yaml`) lists its own params under
  `params:` using ids 32–127. A robot rejects unknown ids with ACK status 2.
