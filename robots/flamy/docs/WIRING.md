# Flamy wiring

How to wire Flamy for the firmware in `robots/flamy/firmware/`. The pin numbers come from
`robots/flamy/robot.yaml` (`firmware.boards`) and are compiled into
`robots/flamy/firmware/src/board_pins.h`. If you change a pin, change all three files.
`board_pins.h` refuses to compile when two functions share a GPIO, when a pin is a
flash/PSRAM/USB pin, or when an output lands on an input-only GPIO.

Primary build: **ESP32 DevKit V1 or ESP32-S3-DevKitC-1 N16R8, MPU-6050 (GY-521), and two NEMA17
steppers on A4988 drivers** (DRV8825, MP6500 and TMC2208 drivers also work). The DC-gearmotor
build (DRV8833/TB6612) is the alternative.

---

## 1. Block diagram (stepper build)

```
                     KILL SWITCH (≥5 A, in the + lead)
 3S Li-ion  +  ──────────o/ o──────┬──────────────┬───────────────────┬──────────────┐
 11.1 V     │                      │              │                   │              │
 (12.6 full)│                  [30 kΩ]        VMOT (L)            VMOT (R)        BUCK IN+
            │                      │          ┌────────┐          ┌────────┐     LM2596/MP1584
            │      VBAT_ADC ◄──────┤          │ A4988  │          │ A4988  │     set to 5.0 V
            │                  [10 kΩ]  100µF═╡  LEFT  │   100µF══╡ RIGHT  │        │
            │                      │    ≥25V  │        │   ≥25V   │        │     BUCK OUT+ 5 V
 3S  −  ────┴──────────────────────┴──────────┴─GND────┴──────────┴─GND────┴──┬─────┘
                                                 │  ▲ ▲ ▲              │ ▲ ▲ ▲     │
                                            1A1B2A2B│ │ │         1A1B2A2B│ │ │   5V / VIN
                                              │  STEP DIR ~EN          STEP DIR ~EN │
                                         NEMA17 L │   │   │      NEMA17 R │   │   │ │
                                                  │   │   └──────┬────────│───│───┘ │
                                                  │   │          │        │   │     │
                     ┌────────────────────────────┴───┴──────────┴────────┴───┴─────┴──┐
                     │                    ESP32 / ESP32-S3 DevKit                       │
                     │  STEP_L DIR_L        EN (shared)         STEP_R DIR_R    5V  GND  │
                     │  SDA SCL  3V3 GND    VBAT_ADC    LED (on board)                   │
                     └───┬───┬────┬───┬─────────────────────────────────────────────────┘
                         │   │    │   │
                     ┌───┴───┴────┴───┴───┐     MPU-6050 (GY-521) on the axle plane,
                     │ SDA SCL VCC GND    │     X arrow → forward, Z up (chip flat)
                     └────────────────────┘     INT and AD0 not connected (address 0x68)

   Logic supply of both drivers: VDD ← ESP32 3V3, logic GND ← common GND.
   All grounds are common: battery −, buck −, driver GNDs, ESP32 GND, MPU GND.
```

## 2. Pin tables

### 2.1 ESP32 DevKit V1 (WROOM-32), `pio run -e esp32dev` / `-e esp32dev_dc`

| Function | GPIO | Stepper build | DC build | Notes |
|---|---|---|---|---|
| I²C SDA | 21 | MPU-6050 SDA | MPU-6050 SDA | 400 kHz; GY-521 has 4.7 kΩ pull-ups |
| I²C SCL | 22 | MPU-6050 SCL | MPU-6050 SCL | |
| Left STEP / IN1 | 25 | A4988 L STEP | DRV8833 AIN1 | |
| Left DIR / IN2 | 26 | A4988 L DIR | DRV8833 AIN2 | |
| Right STEP / IN1 | 32 | A4988 R STEP | DRV8833 BIN1 | |
| Right DIR / IN2 | 33 | A4988 R DIR | DRV8833 BIN2 | |
| Driver enable | 27 | both A4988 **~EN** (LOW = on) | DRV8833 **nSLEEP** / TB6612 **STBY** (HIGH = on) | the firmware holds it OFF unless BALANCING or WHEELS_TEST |
| Battery sense | 34 | divider mid-point | divider mid-point | ADC1_CH6, input-only |
| Status LED | 2 | on-board blue LED | on-board blue LED | strapping pin; fine as an output |
| Encoder L A/B | 18 / 19 | — | Hall encoder L | PCNT, quadrature ×4 |
| Encoder R A/B | 16 / 17 | — | Hall encoder R | WROOM only: on WROVER modules 16/17 are PSRAM |

### 2.2 ESP32-S3-DevKitC-1 N16R8, `pio run -e esp32s3` / `-e esp32s3_dc`

| Function | GPIO | Stepper build | DC build | Notes |
|---|---|---|---|---|
| I²C SDA | 8 | MPU-6050 SDA | MPU-6050 SDA | |
| I²C SCL | 9 | MPU-6050 SCL | MPU-6050 SCL | |
| Left STEP / IN1 | 4 | A4988 L STEP | DRV8833 AIN1 | |
| Left DIR / IN2 | 5 | A4988 L DIR | DRV8833 AIN2 | |
| Right STEP / IN1 | 6 | A4988 R STEP | DRV8833 BIN1 | |
| Right DIR / IN2 | 7 | A4988 R DIR | DRV8833 BIN2 | |
| Driver enable | 15 | both A4988 ~EN | nSLEEP / STBY | |
| Battery sense | 1 | divider mid-point | divider mid-point | ADC1_CH0 |
| Status LED | 48 | on-board WS2812 | on-board WS2812 | **DevKitC-1 v1.1 boards use GPIO38**: build with `-DPIN_LED=38` |
| Encoder L A/B | 10 / 11 | — | Hall encoder L | |
| Encoder R A/B | 12 / 13 | — | Hall encoder R | |

Do not use GPIO 33–37 on the N16R8 (octal PSRAM), 26–32 (flash) or 19/20 (USB). Use the USB-C
port labelled **UART** for flashing and the serial monitor.

### 2.3 Experimental boards

| Board | SDA | SCL | STEP_L | DIR_L | STEP_R | DIR_R | EN | VBAT | LED | Notes |
|---|---|---|---|---|---|---|---|---|---|---|
| ESP32-C3 (`esp32c3`) | 8 | 9 | 4 | 5 | 6 | 7 | 10 | 0 | — | single core. GPIO8 is a strapping pin (the I²C pull-up keeps it high, which is what boot needs). GPIO9 is the BOOT button: never press it while running. No PCNT, so no DC encoders. |
| ESP32-S2 (`esp32s2`) | 8 | 9 | 4 | 5 | 6 | 7 | 15 | 1 | — | Wi-Fi only (no Bluetooth). robot.yaml lists `led: 15`, which clashes with `en: 15`, so the firmware gives GPIO15 to EN and disables the LED. Wire an LED elsewhere and build with `-DPIN_LED=<gpio>`. |

## 3. Stepper drivers

### 3.1 Common to all STEP/DIR drivers

* **100 µF electrolytic (≥25 V, low-ESR) across VMOT–GND on each driver**, as close to the driver
  pins as possible (C6/C7 in the original schematic). Without it, the inductive spike when the motor
  stops can destroy the driver.
* Never connect or disconnect a motor while VMOT is powered.
* `~RESET` and `~SLEEP` must be tied together (Pololu-style boards leave RESET floating, which holds
  the driver in reset). Enable/disable is done only with `~EN`, which goes to the shared EN GPIO.
* Logic VDD comes from the ESP32's 3V3 pin. All of these drivers accept 3.3 V logic.
* Motor coils: the 1A/1B pair is one coil and 2A/2B is the other. Find the pairs with a multimeter
  (a few Ω between the two wires of a coil). If a wheel turns the wrong way, set `invert_left` /
  `invert_right` (params 21/22) rather than rewiring.

### 3.2 Microstepping (hard-wired, the firmware does not drive MS pins)

| Driver | Pins for the default | Microsteps | `steps_per_rev` (param 17) |
|---|---|---|---|
| A4988 | MS1 = MS2 = MS3 = HIGH (to VDD) | 1/16 | **3200** (default) |
| DRV8825 | M0 = LOW, M1 = LOW, M2 = HIGH | 1/16 | 3200 |
| MP6500 (Pololu) | MS1 = MS2 = HIGH | 1/8 (maximum) | **1600** |
| TMC2208 standalone | MS1 = MS2 = LOW (interpolated to 1/256 internally) | 1/8 | 1600 |

A 1.8° NEMA17 has 200 full steps per revolution, so `steps_per_rev = 200 × microsteps`.

### 3.3 Current limit (VREF)

Measure VREF between the trimpot wiper and GND, with logic powered and the motor connected. Set the
current limit to about **70 % of the motor's rated phase current** (for example 1.0 A for a 1.5 A
NEMA17). Balancing needs torque, but a cooler driver is more reliable. Raise the limit only if the
wheels skip steps.

| Driver | Formula | Example for 1.0 A |
|---|---|---|
| A4988 with R<sub>s</sub> = 0.068 Ω (current Pololu, marked R068) | I = VREF / (8 · 0.068) → VREF = 0.544 · I | **0.54 V** |
| A4988 with R<sub>s</sub> = 0.05 Ω (older Pololu, R050) | VREF = 0.40 · I | 0.40 V |
| A4988 with R<sub>s</sub> = 0.1 Ω (most clones, R100) | VREF = 0.80 · I | **0.80 V** |
| DRV8825 (R<sub>s</sub> = 0.1 Ω) | I = 2 · VREF → VREF = I / 2 | 0.50 V |
| MP6500 / TMC2208 | follow the board vendor's current-limit procedure | — |

Read the sense-resistor marking on your board before you use a formula. Drivers above about 1 A need
a heatsink and some airflow.

## 4. DC gearmotor build (alternate)

* **DRV8833**: AIN1/AIN2 → left IN1/IN2, BIN1/BIN2 → right IN1/IN2, nSLEEP → EN, VM → battery
  (after the kill switch). The DRV8833 is rated to 10.8 V, so a full 3S pack (12.6 V) is over its
  limit. Use a 2S pack with the DRV8833, or use a TB6612.
* **TB6612FNG** (VM up to 13.5 V): AIN1/AIN2 and BIN1/BIN2 as above, **PWMA and PWMB tied to VCC**
  (the firmware applies PWM on IN1/IN2), STBY → EN, VCC → 3V3.
* PWM is 20 kHz with 10-bit resolution (LEDC). `kp_motor_dc` (24) and `deadband_dc` (25) set the duty
  law, and the 100 % duty speed is `DC_V_FULL_MM_S` (build flag, default 1500 mm/s).
* Hall encoders (JGB37-520): power them from 3V3 (or 5 V with open-collector outputs pulled up to
  3V3). A/B go to the encoder GPIOs. Set `steps_per_rev` to encoder counts per *wheel* revolution
  ×4 (for example 11 PPR × 30:1 gearbox × 4 = 1320).

## 5. MPU-6050 (GY-521)

* VCC → **3V3** (the board's pull-ups then sit at 3.3 V), GND, SDA, SCL. INT and AD0 are left open:
  the firmware polls at 200 Hz, and the address is 0x68. If AD0 is tied high, the address becomes
  0x69 and you build with `-DFLAMY_IMU_ADDR=0x69`.
* **Mount it on the axle plane** (level with the wheel axis, centred), rigidly, with the
  printed **X arrow pointing forward** (the direction the phone camera looks) and the chip **flat, Z
  up**. That is `FLAMY_IMU_ORIENT=0`. Other flat mountings: `1` = X backward, `2` = Y forward,
  `3` = Y backward.
* Sign check (BRINGUP step 3): tilt the top forward and pitch must go **positive**.
* Keep I²C wires under about 20 cm, twisted with GND, and away from the motor leads. Soft-mount the
  board (foam tape) to reduce stepper vibration.

## 6. Battery sense and power

* Divider from pack + (after the kill switch) to GND: **30 kΩ top, 10 kΩ bottom**, mid-point → VBAT
  GPIO. Add 100 nF from the mid-point to GND. The ratio is 4.0, and `vbat_scale` (param 18) defaults
  to 4.03 to absorb resistor tolerance. Calibrate it: measure the pack with a multimeter, then set
  `vbat_scale = 4.03 × V_meter / V_reported`.
* At 12.6 V (full pack) the pin sees 3.15 V. That is at the top of the ESP32 ADC range at 11 dB, so
  readings near full charge may clip slightly. For an accurate full-charge reading use **39 kΩ / 10
  kΩ** and set `vbat_scale` ≈ 4.9.
* `vbat_low_mv` (param 19, default 10500 = 3.5 V/cell). Below it for 2 s the robot raises LOW_BATT:
  ARM is refused and drive speed is halved. Readings under 3 V are treated as "no battery" (USB
  bench power), and no fault is raised.
* Buck converter: set it to **5.0 V before connecting the ESP32** and feed the DevKit's 5V/VIN pin.
  Both DevKits have a diode between USB VBUS and 5V, so USB and the buck may be connected at the same
  time. Check this on clone boards.
* **Kill switch**: in the battery + lead, ahead of both the buck and VMOT. It cuts everything,
  including the drivers, whatever the firmware is doing. It must be reachable while the robot is
  balancing.
* A 5 A blade fuse right after the pack is cheap insurance.

## 6b. Servos (three MG90S)

| servo | ESP32 DevKit V1 | ESP32-S3-DevKitC-1 | note |
|---|---|---|---|
| kickstand | GPIO 13 | GPIO 14 | 500–2500 µs; stowed = 583 µs, down on the stop = 2417 µs |
| neck pan | GPIO 14 | GPIO 16 | |
| neck tilt | GPIO 4 | GPIO 17 | |

All three run from the 6.0 V servo regulator on the top deck (IN from the switched battery bus, GND common with
the ESP32). Three stalled MG90S draw 3 × 0.7 A = 2.1 A, so a 3 A module (LM2596 / MP1584 / XL4015) is enough;
the 4 A one fitted for the old 20 kg·cm kickstand servo also works. Keep the servos off the ESP32's 5 V buck: a
stalled servo must not brown out the controller. 470 µF across the servo supply.

## 7. From the Fritzing build (Arduino Due) to ESP32

The original schematic is `280e7e46-fb41-44e8-ac27-7920a8d70b0e.jpg`: an Arduino Due, 2× A4988/MP6500,
an MPU-6050, a Bluetooth Mate Silver, a 16×2 LCD, a battery divider, and power/sleep/reset switches.
What moves and what is dropped:

| Due build (as read from the schematic) | ESP32 Flamy | Why |
|---|---|---|
| MPU-6050 SDA/SCL on **D20/SDA, D21/SCL** | GPIO21/22 (DevKit), GPIO8/9 (S3) | same bus |
| MPU-6050 INT on **D2** | not connected | the 200 Hz loop polls the sensor (1 kHz internal sample, DLPF 42 Hz) |
| MPU-6050 VCC from **IOREF** (3.3 V on the Due) | 3V3 | same 3.3 V logic |
| STEP / DIR / MS1 / MS2 / SLP of both drivers on the Due's D22–D53 header (D22, D24, D34, D40, D44, D46, D48, D50, D53) | STEP/DIR → the four GPIOs in §2; MS pins hard-wired (§3.2) | microstepping is fixed at build time. The image does not show clearly which header pin drives which driver input, so wire by function. |
| "Sleep" switch on the drivers' SLP line | ~SLP tied to ~RESET (high), **~EN → EN GPIO** | the firmware enables the drivers only while BALANCING / WHEELS_TEST and cuts them on fall, ESTOP or a control-loop stall. You can keep a physical switch in series if you want one. |
| Battery divider **4.7 kΩ / 1 kΩ** into an analog pin (A6) | **30 kΩ / 10 kΩ** into ADC1 | 3S → 3.15 V max at the ESP32 pin; higher impedance |
| 10 kΩ trimmer into an analog pin (A7) | dropped | tuning is done live with PARAM_SET from Studio or the phone |
| C6/C7 electrolytics across VMOT | **kept**, 100 µF per driver | |
| Bluetooth Mate Silver on Serial1 (**D18/TX1, D19/RX1**) | **dropped**, replaced by built-in BLE (Nordic-UART-style FWP1 service) | the iPhone talks to the robot directly |
| 16×2 LCD (RS/E/DB4–DB7 on the D3–D12 row) + 10 kΩ contrast pot | **dropped**, replaced by the phone face (Flamy app) and Studio telemetry | |
| Reset button on MASTER-RESET | the DevKit's EN/RST button | |
| Power switch in the battery lead | **kill switch**, same position | |

## 8. Before first power-up

1. With **no ESP32 and no motors** connected, power the drivers and buck. Check 5.0 V at the buck
   output and battery voltage at both VMOT pins.
2. Set VREF on both drivers (§3.3).
3. Measure the battery-divider mid-point: it should be V<sub>bat</sub> / 4.
4. Connect the ESP32 over USB only (battery off) and flash it (see BRINGUP.md). Then switch the
   battery on with the motors connected. EN must read HIGH (stepper) or LOW (DC) until you ARM.
