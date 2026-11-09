# Crab wiring

Pin numbers come from `robots/crab/robot.yaml` (`firmware.boards.esp32s3`). The firmware is planned
(phase W3); until then `robots/crab/sim/crab_sim.py` is the reference.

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
(Feetech FD tool, or the firmware ID tool in W3). Label each servo.

## Servo bus

- ESP32-S3 GPIO 17 (TX) / GPIO 18 (RX) -> bus servo adapter -> daisy-chained bus, 1 Mbaud
  (`servo_baud: 1000000`).
- Firmware: SYNC WRITE of 18 goal positions at 100 Hz, SYNC READ of position / load / temperature at
  20 Hz (JOINTS telemetry).

## Power branches

```
3S pack 11.1 V -- 15 A blade fuse -- switch -- distribution board --+-- branch A: legs 0 + 1 (6 servos)
                                                                     +-- branch B: legs 2 + 3 (6 servos)
                                                                     +-- branch C: legs 4 + 5 (6 servos)
                                                                     `-- MP1584 buck -> 5 V -> ESP32-S3 5V pin
```
- Servos run directly on the battery (STS3215 12 V version: 9-12.6 V). An STS3215 can draw ~2.7 A at
  stall; a tripod loads ~9 servos, so plan for 6-10 A peaks. No single bus cable carries all 18.
- Logic only on the buck. All grounds common at the distribution board.

## Sensors and status

| signal | ESP32-S3 |
|---|---|
| MPU-6050 SDA / SCL | GPIO 8 / 9 (I2C, addr 0x68), at the body centre |
| battery sense divider | GPIO 1 |
| status LED | GPIO 48 |
