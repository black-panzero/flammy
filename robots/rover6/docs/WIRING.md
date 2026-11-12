# Rover 6 wiring

Pins come from `robot.yaml` `firmware.boards.esp32s3` (planned firmware; the sim is the reference).

```
2S pack -- BMS -- KCD1 -- +VBAT (7.4 V) --+-- STS3215 bus power (6 servos, daisy-chained, 3-pin: GND, VBAT, DATA)
                                          +-- TB6612 #1 VM --- A: left front wheel   B: left middle wheel
                                          +-- TB6612 #2 VM --- A: left rear wheel    B: right front wheel
                                          +-- TB6612 #3 VM --- A: right middle wheel B: right rear wheel
                                          +-- MP1584 -> 5 V -> ESP32-S3 5V, encoders, bus buffer, phone USB top-up
                                          `-- divider 100k/47k -> GPIO1 (vbat_adc)
ESP32-S3:
  wheels (IN1/IN2, PWM 20 kHz via LEDC): LF 4/5, LM 6/7, LR 15/16, RF 38/39, RM 40/41, RR 42/2; STBY = GPIO10
  encoders (slotted opto sensor DO, PCNT / timer capture): LF 11, LM 12, LR 13, RF 14, RM 21, RR 47  (direction from the command)
  servo bus: UART1 TX 17 / RX 18 through a 74HC126 half-duplex buffer, 1 Mbaud
  I2C SDA 8 / SCL 9 -> MPU-6050, status LED GPIO48
TB6612 VCC = 3.3 V; PWMA/PWMB tied high, INx get PWM.
```

The encoder pins are proposed here; add them to `robot.yaml` when the firmware is written.

## Servo ids (STS3215, set one at a time with the Feetech tool before assembly)

| id | joint | where |
|---|---|---|
| 1 | left_rocker | left hip, inside the tub |
| 2 | right_rocker | right hip |
| 3 | left_front_steer | on the left bogie |
| 4 | left_rear_steer | on the left rocker |
| 5 | right_front_steer | on the right bogie |
| 6 | right_rear_steer | on the right rocker |

Bus cable run: tub -> hip 1 -> along the left rocker to id 4, back along the bogie to id 3; the same on the right.
Leave a loop at each hip and at each bogie pivot for +-35 deg. The steering corners turn +-70 deg, so give each
corner motor and encoder lead a loop over the collar.

## Current

- STS3215 stall is about 2.7 A at 7.4 V. The sim's worst sustained total servo current is well under 1 A (hips
  holding the deck level on the 20 deg ramp). Fuse the bus at 5 A.
- A TT motor stalls at about 1.5 A at 6 V; one wheel per TB6612 channel (1.2 A continuous, 3.2 A peak). The firmware
  must limit how long a wheel may sit stalled at full duty (the sim's wheel PI has no such limit yet).
- Reverse the leads of the right-side motors (or set the right side inverted in firmware). Then the wheel test
  (`wheel_test`, wheels lifted) must report fwd_back on all six.
