# Flamy 1 — TT DC

The TT DC gear-motor Flamy. Flamy 2 (`robots/flamy`) is the stepper one.

| | Flamy 1 (this) | Flamy 2 |
|---|---|---|
| motors | 2 × TT DC gear motor 1:48 | 2 × NEMA17 stepper |
| driver / signals | 1 × DRV8833, IN1/IN2 PWM per motor + enable | 2 × A4988, STEP/DIR + enable |
| wheel speed | estimated from the command (no encoders) | step count |
| battery | 2S 18650, 7.4 V | 3S 18650, 11.1 V |
| firmware | `firmware/` → `flamy_dc_esp32s3`, `flamy_dc_esp32dev` | `robots/flamy/firmware` → `esp32s3`, `esp32dev`, … |
| mass / wheel | 949 g / 66 mm | 1568 g / 90 mm |
| kickstand | MG90S parking leg, 49 mm, bracket under the electronics deck, parks at 9° lean back | MG90S parking leg, 47 mm, bracket on the bottom deck, parks at 13° |

Every servo is an MG90S. The kickstand only parks the robot: it does not catch a fall and cannot lift the body,
so there is no get-up from the back (`docs/BRINGUP.md`).

Shared with Flamy 2, not copied: the CAD script (`robots/flamy/cad`, `FLAMY_DRIVE=tt`), the firmware
sources (`robots/flamy/firmware/src`, `lib`), and the simulator's firmware model (`sim/flamy_dc_sim.py`
subclasses `FlamySim`). Docs: `docs/ASSEMBLY.md`, `docs/WIRING.md`, `docs/BRINGUP.md`.
