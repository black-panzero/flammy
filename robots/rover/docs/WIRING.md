# Rover wiring

Pin numbers come from `robots/rover/robot.yaml` (`firmware.boards.esp32s3`) and are compiled into
`robots/rover/firmware/src/board_pins.h` (compile-time checks: no shared GPIO, no flash/PSRAM/USB pin,
no motor output on a strapping pin). Any pin can be overridden with `-DPIN_...` in `platformio.ini`.
The firmware mirrors `robots/rover/sim/rover_sim.py`.

## Drive: 8 channels on 4x TB6612FNG

Each of the 8 wheel-pair beams is one channel: one TT motor (1:120) drives both tyres of a pair (about 1.5 A
stall at 6 V per channel; a TB6612 channel is 1.2 A continuous / 3.2 A peak). Channel names are
side (l/r) + bogie (front/rear) + pair (front/rear).

| driver | channel | pair | ESP32-S3 IN1 / IN2 |
|---|---|---|---|
| TB6612 #1 A | `lff` | left front bogie, front pair | GPIO 4 / 5 |
| TB6612 #1 B | `lfr` | left front bogie, rear pair | GPIO 6 / 7 |
| TB6612 #2 A | `lrf` | left rear bogie, front pair | GPIO 15 / 16 |
| TB6612 #2 B | `lrr` | left rear bogie, rear pair | GPIO 17 / 18 |
| TB6612 #3 A | `rff` | right front bogie, front pair | GPIO 38 / 39 |
| TB6612 #3 B | `rfr` | right front bogie, rear pair | GPIO 40 / 41 |
| TB6612 #4 A | `rrf` | right rear bogie, front pair | GPIO 42 / 2 |
| TB6612 #4 B | `rrr` | right rear bogie, rear pair | GPIO 12 / 13 |

- `STBY` of all four drivers: GPIO 10 (low = all motors off).
- `PWMA` / `PWMB` tied to 3.3 V; the IN pins carry the PWM (LEDC, 20 kHz, 10 bit). The S3 has 8 LEDC
  channels for the 16 IN pins, so each drive channel has one LEDC channel that the firmware routes through
  the GPIO matrix to IN1 (forward) or IN2 (reverse); the other IN pin is held low (drive/coast).
  Stopped = short brake (IN1 = IN2 = high).
- `VCC` = 3.3 V from the DevKit, `VM` = battery (+VBAT, 7.4 V).
- The right side is inverted in firmware; wire all channels with the same polarity.

## Power

```
2S pack -- BMS -- KCD1 switch -- +VBAT 7.4 V --+-- VM of TB6612 #1..#4
                                              +-- MP1584 buck -> 5 V -> ESP32-S3 5V pin (+ phone top-up, optional)
                                              `-- divider 100k / 47k -> GPIO 1 (vbat_adc; ratio 3.128 = ROVER_VBAT_SCALE)
```
Grounds are common at the driver tray. Keep the motor leads twisted per pair.

## Sensors and status

| signal | ESP32-S3 |
|---|---|
| MPU-6050 SDA / SCL | GPIO 8 / 9 (I2C, addr 0x68) |
| battery sense | GPIO 1 |
| status LED | GPIO 48 (on-board RGB) |

## Before power-up

1. Battery off, ESP32 on USB only: flash (`BRINGUP.md`).
2. With the rover on a stand (wheels free), switch the battery on and check that nothing gets warm.
