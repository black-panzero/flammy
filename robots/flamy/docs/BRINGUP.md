# Flamy bring-up

From a freshly wired robot (see `WIRING.md` in this folder) to balancing and teleop. The firmware is in
`robots/flamy/firmware/` (PlatformIO, Arduino-ESP32 core 3.3.12 via `espressif32 @ 8.0.0`).

> **Safety first.** Read the checklist in §8 before you power the motors. Keep one hand on the kill
> switch for every first test. Steppers at 1 A are strong enough to throw the robot off a table.

---

## 0. Tools

* PlatformIO Core 6.x. On this laptop it is installed with `uv tool install platformio` (binary at
  `~/.local/bin/pio`). The first build downloads the toolchains and frameworks into `~/.platformio`
  (about 5 GB for ESP32 + S3), so make sure there is free disk space.
* Verified builds (Nov 2026, Arduino-ESP32 3.3.12): `esp32dev` (RAM 20%, flash 52%) and `esp32s3`
  (RAM 19%, flash 24%). On the classic ESP32, `scripts/fas_iram_trim.py` runs automatically: Wi-Fi +
  BLE + FastAccelStepper overflow IRAM by ~1 KB, so the never-used I2S stepper driver is moved to
  flash and both steppers are pinned to the RMT driver.
* A USB cable with data lines. On the ESP32-S3-DevKitC-1, use the port labelled **UART**.
* Linux: add yourself to the `dialout` group (or `uucp`, depending on the distro) for `/dev/ttyUSB*`
  and `/dev/ttyACM*`.

## 1. Native tests (no hardware)

```bash
cd robots/flamy/firmware
./test/native_run.sh          # plain g++, no PlatformIO needed
pio test -e native            # same tests on real Unity, if PlatformIO is installed
```

Both must print `ALL NATIVE TESTS PASSED` / all green. They check FWP1 against
`protocol/test_vectors.json`, the control law, the safety state machine, the parameter table
against `protocol.py`, and the pin map.

## 2. Flash

| Board | Backend | Command |
|---|---|---|
| ESP32 DevKit V1 | stepper | `pio run -e esp32dev -t upload` |
| ESP32 DevKit V1 | DC | `pio run -e esp32dev_dc -t upload` |
| ESP32-S3-DevKitC-1 N16R8 | stepper | `pio run -e esp32s3 -t upload` |
| ESP32-S3-DevKitC-1 N16R8 | DC | `pio run -e esp32s3_dc -t upload` |
| ESP32-C3 (experimental) | stepper | `pio run -e esp32c3 -t upload` |
| ESP32-S2 (Wi-Fi only) | stepper | `pio run -e esp32s2 -t upload` |

Add `--upload-port /dev/ttyUSB0` if several boards are attached. If the upload does not start, hold
**BOOT**, tap **EN/RST**, and release BOOT.

To erase stored params, Wi-Fi credentials and the gyro bias: `pio run -e <env> -t erase`, then flash
again.

## 3. First boot (battery off, USB only)

```bash
pio device monitor -e esp32s3      # 115200 baud
```

Until a binary client attaches, the serial port prints human-readable log lines. Expected:

```
[    312 I] Flamy-A1B2 fw 0.1.0 board ESP32-S3 motor stepper, 0 stored params
[    420 I] MPU-6050 ok (WHO_AM_I=0x68), no stored gyro bias: run CALIBRATE_IMU
[    421 I] boot complete
[    690 I] BLE advertising as Flamy-A1B2
[    691 I] Wi-Fi soft-AP Flamy-A1B2 (pass flamy1234) at 192.168.4.1
```

* `MPU-6050 not found` means the wiring is wrong (SDA/SCL swapped, no 3V3, wrong address). The robot
  stays IDLE with the IMU fault set, and ARM is refused.
* Status LED: warm breathing = IDLE, blinking orange = waiting upright, green = balancing, red =
  ESTOP/fallen, blue = wheels test, purple = calibrating. On the S3 it is the RGB LED. On the DevKit
  V1 the blue LED gives blink codes.
* `reset by BROWNOUT` means the 5 V rail sags. Check the buck converter and the wiring, and do not run
  the motors from USB power.

### Connect

* **Wi-Fi:** join `Flamy-XXXX` / `flamy1234`. Studio discovers the robot by broadcasting HELLO to
  UDP 4210. To use your home network, send WIFI_SET (Studio *Robot → Wi-Fi*, or the Flamy app). The
  robot stores it, joins as a station and answers at `flamy.local`. If it cannot join within 20 s it
  falls back to the soft-AP.
* **BLE:** the Flamy app connects to `Flamy-XXXX` (service `6E400001-…`). Any BLE UART tool (nRF
  Connect, for example) can see the service, but the frames are binary FWP1.
* **USB serial:** a client that sends COBS-framed FWP1 (0x00-delimited) gets the same telemetry as
  the other links.

Without Studio, a quick Python REPL using the reference protocol module (run inside `studio/`)
works:

```python
import socket, perceptx_studio.protocol as P
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.settimeout(0.5)
robot = ("192.168.4.1", 4210)
tx = lambda t, p=b"": s.sendto(P.encode(t, p, 0, P.SRC_STUDIO), robot)
tx(P.HELLO, P.hello(2, "bench"))
for _ in range(30):
    try: print(P.to_dict(P.decode(s.recv(256))))
    except socket.timeout: break
```

## 4. IMU checks and calibration (battery off is fine)

1. **Sign check.** Watch `pitch` in the STATE telemetry while you tilt the robot by hand:
   * top forward (towards the camera side) → **pitch positive**
   * spin it CCW seen from above → **yaw_rate positive**

   If either is wrong, the IMU is not mounted X-forward/Z-up. Rebuild with the matching
   `-DFLAMY_IMU_ORIENT=1|2|3` (WIRING §5), or remount it.
2. **Gyro calibration.** Lay the robot down, completely still, and send `MODE 3` (CALIBRATE_IMU).
   The state goes to CALIBRATING for about 2 s, then back to IDLE with the log line
   `gyro bias saved to NVS`. If it reports `robot moved`, do it again on a steadier surface. Repeat
   after big temperature changes or after replacing the board.
3. **Balance point.** Hold the robot at the angle where it balances by itself (the centre of mass
   over the axle) and read `pitch`. If that angle is not about 0°, set `pitch_trim_deg` (param 8) to
   it.

## 5. Wheels test on a stand (battery on)

Put the robot **on a stand with both wheels off the ground.**

1. Claim and select the mode: `CLAIM 0`, then `MODE 2` (WHEELS_TEST), then `ARM 1`. The state shows
   WHEELS_TEST and EN goes active (the motors hold torque).
2. Send `DRIVE v=100 w=0 ttl=300` repeatedly (Studio's joystick does this at 20 Hz):
   * **Both wheels must turn forward** (the direction the camera looks). If one turns backwards, flip
     `invert_left` (21) or `invert_right` (22). Do not rewire.
   * `v_left` and `v_right` in STATE should read about +100 mm/s.
3. Send `DRIVE v=0 w=1000`: the **right wheel must go forward and the left backward** (CCW turn).
4. Release the joystick. The wheels ramp down within `ttl_ms`, then stop.
5. Check the distance: 10 wheel turns should give an odometry `x` of about 10 × π × 90 mm = 2827 mm.
   If not, fix `wheel_diameter_mm` (15) or `steps_per_rev` (17). MP6500/TMC2208 drivers at 1/8
   microstepping need **1600**.
6. `ESTOP`: the motors go limp at once, and the state stays ESTOP until the next `ARM 1`.
7. Leave with `ARM 0`, then send `MODE 1` (BALANCE).

Wheel-test speeds are open loop, and there is no tilt cutoff in this mode. Never run it on the
floor.

## 6. First balance

1. `PARAM_SAVE` anything you changed. Saving is refused while balancing, so do it while IDLE.
2. Hold the robot upright, with fingers loosely around the top, and send `ARM 1`. The state becomes
   ARMED_WAIT. Once `|pitch − pitch_trim| < 5°` holds for 0.5 s, it switches to BALANCING and the
   motors engage.
3. If it falls past `fall_angle_deg` (40°), the motors cut out (FALLEN). Nothing catches the fall. Stand it up
   again by hand: after 1 s upright it re-engages by itself, as long as it is still armed.
4. If it runs away or oscillates violently, use the kill switch, `ESTOP`, or just let it tip past
   40°.

## 6b. Park on the kickstand and stand up again

The kickstand is a parking leg on an MG90S (`ASSEMBLY.md`, "Rear kickstand"). It parks the robot. It does not
catch a fall and it cannot lift the robot off the floor.

1. Disarmed, robot held: Live page, Stand row, **Deploy**. The leg swings down until both arms sit on the stop
   bar of the bracket. **Stow** brings the foot pad back to the two stow-rest fingers. If either end is short,
   move the horn one spline tooth or set `stand_trim_deg` (Tune page, group Kickstand).
2. Balancing, hand ready: **disarm** (`ARM 0`). The leg goes down, the robot leans back and settles on it at
   13° (state LOWERING, then RESTING, motors off). There is no rest angle to choose.
3. **Arm** (`ARM 1`). The wheels stand the robot up (GETTING_UP, about 1.5 s), the leg stows, it balances.
4. Switch the robot off parked: it stays on the leg. Powered on there, `ARM 1` stands it up the same way.
5. After a fall onto its back it lies on the rear guard bar and the kickstand bracket. Arming it there logs
   "get-up failed after 3 tries: help me up" and it stays FALLEN: pick it up. Face down the wheels try to
   throw the body upright; in the simulator that works about half the time.

## 7. Tuning order (reference deck: Kp → Kd → Ki, then the speed loop)

Tune live with PARAM_SET from Studio's Tune panel. Each change is applied on the next 5 ms tick.
`PARAM_SAVE` once it behaves. Units: `kp_pitch` is the wheel acceleration (m/s²) per degree of lean.

1. **Inner loop only.** Set `kp_speed = 0`, `ki_speed = 0`, `ki_pitch = 0`, `kd_pitch = 0`.
2. **Kp (`kp_pitch`, param 1).** Too little and the robot falls over because there is not enough
   correction. Too much and it rocks back and forth wildly. Aim for a slight, steady oscillation. Start
   around 0.15 and raise it in steps of about 20 %.
3. **Kd (`kd_pitch`, param 3).** Raise it until the oscillation dies and the robot stands almost
   still, and survives a light push. Start at 0.01 and increase in steps of 0.005. If the motors buzz
   or whine, kd is too high (it amplifies gyro noise).
4. **Ki (`ki_pitch`, param 2).** Optional, and usually 0 with a speed loop. A small value shortens the
   settling time after you let go. Keep it ≤ 0.05.
5. **Speed loop.** Without it the robot balances but drifts away. Raise `kp_speed` (4) from 0.01
   towards about 0.035 until it holds position against a push, then add `ki_speed` (5) of about
   0.002–0.004 to remove the steady drift. If it starts a slow, growing back-and-forth walk, reduce
   `kp_speed`.
6. **Trim.** If it still creeps one way at `ki_speed = 0`, adjust `pitch_trim_deg` (8) in 0.2° steps.
7. **Driving.** Tune `max_tilt_deg` (9) for how aggressively it leans to accelerate, then
   `max_accel_mm_s2` (12) and `max_speed_mm_s` (11). Turning: `k_yaw` (6) is the feed-forward and
   `kp_yaw` (7) corrects using the gyro yaw rate.
8. Check `loop_us` in STATE. It should sit near 5000 µs; steady values far from that mean the loop is
   being starved.

Placement rule from the deck: put the heaviest parts high (battery mid-high, phone on top). A higher
centre of mass falls more slowly, and that gives the controller time to correct.

## 8. Safety checklist (before every powered session)

- [ ] Kill switch in the battery + lead, tested, and reachable while the robot moves.
- [ ] 100 µF capacitor across VMOT on each driver. Motors never plugged in or out under power.
- [ ] VREF set (WIRING §3.3). The drivers are not hot after 1 minute of holding torque.
- [ ] Buck output measured at 5.0 V before the ESP32 was connected.
- [ ] Pitch and yaw signs checked (§4). Wheel directions checked on the stand (§5).
- [ ] `fall_angle_deg` ≤ 45 for early tests. `max_speed_mm_s` ≤ 400 until tuned.
- [ ] ESTOP tested from **every** client you use (phone, Studio, gamepad): it must win even when that
      client is not the owner.
- [ ] Owner timeout tested: close the app while balancing. Within `cmd_timeout_ms` (500 ms) the
      CMD_TIMEOUT fault appears and the robot settles in place.
- [ ] Battery above `vbat_low_mv`. Stop when LOW_BATT appears, since a sagging 3S pack also weakens
      the steppers.
- [ ] Clear floor, no stairs, nothing within 2 m. Tether the robot on the first balance attempts.

## 9. Firmware behaviour reference

* **Tasks:** the control loop runs at 200 Hz on core 1 at priority 20 (core 0 on single-core C3/S2),
  paced by `vTaskDelayUntil` and subscribed to the task watchdog. Comms (BLE, Wi-Fi/UDP, serial,
  telemetry, logs, battery, LED) runs on core 0. If the control loop stops ticking for 50 ms while
  the motors are enabled, the comms task pulls EN off in hardware and latches a MOTOR fault (clear it
  by rebooting).
* **Ownership:** the first ARM or CLAIM sets the owner, and only the owner may send DRIVE. A studio
  CLAIM (or ARM) is refused while the phone has sent anything in the last 1 s, unless `force=1`.
  ESTOP from anyone always wins.
* **Setpoints:** each DRIVE lasts `ttl_ms` (capped at 1000). After that the setpoint ramps to 0 at
  `max_accel_mm_s2`, and the robot keeps balancing.
* **Saves:** PARAM_SAVE and WIFI_SET are refused while BALANCING, because flash writes stall both
  cores for several ms. Disarm first.
* **Telemetry:** STATE at `telem_hz` (default 50) to the BLE client, up to 3 UDP subscribers
  (whoever sent HELLO/HEARTBEAT in the last 5 s), and the serial client.

## 10. Troubleshooting

| Symptom | Likely cause |
|---|---|
| Motors hum but do not turn | VREF too low, a coil pair swapped, or `steps_per_rev` far too high |
| One wheel jitters back and forth | one coil disconnected (check continuity) |
| Robot falls immediately on the side it leans | pitch sign wrong (IMU orientation), or `invert_*` wrong so the wheels drive the wrong way |
| Fast buzzing while balancing | `kd_pitch` too high, or IMU vibration (soft-mount it) |
| Slow growing oscillation | `kp_speed` / `ki_speed` too high |
| Drifts steadily one way | `pitch_trim_deg`, or the speed loop is off |
| Random resets when the motors start | brownout. Check the buck rating (≥3 A), the wiring gauge, and the ground between the drivers and the ESP32 |
| `loop_us` spikes | I²C errors (cable too long or noisy). Check the IMU fault bit |
