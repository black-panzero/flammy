# Flamy 1 (TT DC) — wiring

Different from Flamy 2: there are no STEP/DIR signals and no A4988s. One DRV8833 (or TB6612FNG) drives both
TT motors from two PWM inputs per motor, and the battery is 2S (7.4 V).

## Signals

| signal | ESP32 DevKit V1 | ESP32-S3 DevKitC-1 | goes to |
|---|---|---|---|
| left motor IN1 / IN2 (PWM 20 kHz) | 25 / 26 | 4 / 5 | DRV8833 AIN1 / AIN2 |
| right motor IN1 / IN2 (PWM 20 kHz) | 32 / 33 | 6 / 7 | DRV8833 BIN1 / BIN2 |
| driver enable (active high) | 27 | 15 | DRV8833 nSLEEP (TB6612: STBY, with PWMA/PWMB tied high) |
| I²C SDA / SCL | 21 / 22 | 8 / 9 | MPU-6050 (GY-521), 3.3 V |
| battery sense (ADC) | 34 | 1 | divider 30 k / 10 k from the switched battery line |
| kickstand servo PWM | 13 | 14 | MG90S signal (6 V from the servo regulator) |
| neck pan / tilt servo PWM | 14 / 4 | 16 / 17 | MG90S signals (6 V from the servo regulator) |
| status LED | 2 | 48 | on board |
| encoders (unused) | 18 / 19, 16 / 17 | 10 / 11, 12 / 13 | only if you fit quadrature encoders and build with `-DDC_USE_ENCODERS=1` |

Forward = PWM on IN1 with IN2 low; reverse = IN1 low with PWM on IN2.

## Power

- Battery + → kill switch → **battery bus** (6.4–8.4 V).
- Battery bus → DRV8833 VM (add the 100 µF cap across VM/GND at the board).
- Battery bus → LM2596 buck set to **5.1 V** → ESP32 VIN.
- Battery bus → 6 V servo regulator → the three MG90S (kickstand, neck pan, neck tilt). Three stalled MG90S
  draw 2.1 A, so a 3 A module is enough. Below about 6.6 V of battery the 6 V regulator drops out and the
  servos weaken first. The servos stay off the ESP32's 5 V buck so a stalled servo cannot brown it out.
- All grounds common.

The TT motors are rated 6 V and run here from the 2S pack at up to 8.4 V, where they stall at about 2 A:
more than the DRV8833's 1.5 A per channel, so the driver current-limits a stalled wheel. Do not hold the
wheels while armed. The firmware's full-duty wheel speed (`DC_V_FULL_MM_S`) is 853 mm/s, the no-load
speed at 7.4 V.

## No encoders

TT motors have no encoders and the build does not use any. Thrust comes from the MPU-6050 alone: pitch and
pitch rate set a wheel acceleration, which becomes PWM duty (`kp_motor_dc` × acceleration + speed
feed-forward, plus `deadband_dc` to get past the gearbox's stiction). This is the same law on both Flamies;
Flamy 2 adds exact step counts. Wheel speed and distance here are taken from the command, so:

- balancing, standing still and driving work without encoders (checked in the simulator, `BRINGUP.md`);
- the robot moves slower than commanded (about 70 % in the simulator), because a DC motor droops under
  load and nothing measures it;
- a stalled or slipping wheel is invisible to the robot, and distance drifts. Use the phone's camera for
  position.
