# Crab wiring

Pin numbers come from `robots/crab/robot.yaml` (`firmware.boards.esp32s3`), transcribed in
`robots/crab/firmware/src/board_pins.h` (compile-time checked for duplicates and flash/PSRAM/USB pins).
The firmware (PlatformIO env `crab_esp32s3`) is a port of `robots/crab/sim/crab_sim.py`.

## Servo IDs

18 Feetech STS3215 on one half-duplex bus at 1 Mbaud. **ID = leg x 3 + joint + 1** (joint 0 coxa,
1 femur, 2 tibia):

| leg (yaw) | coxa | femur | tibia |
|---|---|---|---|
| 0 (30 deg) | 1 | 2 | 3 |
| 1 (90 deg) | 4 | 5 | 6 |
| 2 (150 deg) | 7 | 8 | 9 |
| 3 (210 deg) | 10 | 11 | 12 |
| 4 (270 deg) | 13 | 14 | 15 |
| 5 (330 deg) | 16 | 17 | 18 |

New servos all ship as ID 1: connect them **one at a time** to the bus adapter and write the new ID
with the Feetech FD tool (the firmware's `sts::Bus::set_id` does the same: unlock EPROM, write
register 5, lock). Label each servo. At boot the firmware pings ids 1-18 and logs
`servo bus: 18/18 STS3215 answered` or the missing ids; a missing servo sets fault MOTOR and ARM is
refused (bench builds with `-DCRAB_ALLOW_MISSING_SERVOS=1` skip that).

## Servo bus

- ESP32-S3 GPIO 17 (TX) / GPIO 18 (RX) -> bus servo adapter -> daisy-chained bus, 1 Mbaud
  (`servo_baud: 1000000`).
- Firmware: control loop 100 Hz on core 1; SYNC WRITE of 18 goal positions + goal speeds at 50 Hz
  (152 bytes, 1.5 ms of bus time); SYNC READ of position / speed / load / voltage / temperature at
  20 Hz on the other ticks (JOINTS telemetry, servo health). Servos whose firmware has no SYNC READ
  are read round-robin with plain READs instead (logged once).
- The adapter must switch direction by itself (Waveshare / Feetech bus servo adapter). If yours echoes
  the TX bytes back onto RX (single-wire + diode hack), build with `-DCRAB_SERVO_ECHO=1`.
- Servo joint zero = 2048 steps. Direction per joint type (`CRAB_DIR_COXA/FEMUR/TIBIA`, default +1)
  and a per-servo offset table (`CRAB_SERVO_OFFSETS`, steps) live in `firmware/src/crab_config.h`.

## Power branches

```
3S pack 11.1 V -- 15 A blade fuse -- switch -- distribution board --+-- branch A: legs 0 + 1 (6 servos)
                                                                     +-- branch B: legs 2 + 3 (6 servos)
                                                                     +-- branch C: legs 4 + 5 (6 servos)
                                                                     `-- MP1584 buck -> 5 V -> ESP32-S3 5V pin
```
- Servos run directly on the battery. They are the STS3215 12 V 30 kg cm variant (ST-3215-C018, input range
  4 to 14 V, `robots/parts/sts3215`); the pack is 9.0 to 12.6 V. Each servo draws 2.7 A at stall (12 V); a
  tripod loads ~9 servos, so plan for 6-10 A peaks. No single bus cable carries all 18.
- Each servo has two bus sockets side by side on its idler face (opposite the output shaft), between the rear
  boss and the board cover. The mounts leave them open: the coxa servos' plugs come up through the deck
  windows, the leg servos' plugs point sideways out of the leg on the rear-horn side.
- Logic only on the buck. All grounds common at the distribution board.

## Sensors and status

| signal | ESP32-S3 |
|---|---|
| MPU-6050 SDA / SCL | GPIO 8 / 9 (I2C, addr 0x68), at the body centre |
| battery sense divider | GPIO 1 (39k / 10k from the pack, ratio 4.9: 12.6 V = 2.57 V at the pin; `CRAB_VBAT_SCALE`) |
| status LED | GPIO 48 |

Without a divider fitted the firmware uses the median of the servos' own voltage readings (register 62)
as the pack voltage; low battery is 10.5 V for 2 s (half speed, ARM refused).
