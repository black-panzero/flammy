# Flamy 1 (TT DC) — bring-up

1. **Flash** the DC build from Studio's Firmware page (`flamy_dc_esp32s3` or `flamy_dc_esp32dev`), or
   `pio run -d robots/flamy_dc/firmware -e flamy_dc_esp32s3 -t upload`. The project compiles the shared
   sources in `robots/flamy/firmware` with `-DFLAMY_MOTOR_DC -DFLAMY_ROBOT_DC`.
2. Nothing to import: the build carries this robot's defaults, and Studio shows the same ones.

   | param | value | why |
   |---|---|---|
   | `wheel_diameter_mm` / `track_mm` | 66 / 155.5 | CAD |
   | `vbat_low_mv` | 6600 | 2S pack |
   | `max_speed_mm_s` / `max_accel_mm_s2` | 500 / 300 | wheel-speed headroom for balancing; gentle setpoint ramp |
   | `kp_pitch` / `kd_pitch` | 1.625 / 0.206 | LQR on this robot's model |
   | `kp_speed` / `ki_speed` | 0.0217 / 0.00115 | same |
   | `kp_motor_dc` | 0.3 | duty per m/s² of wheel acceleration, about m·r / (2·T_stall). Higher (the table default 0.8) makes the motors hammer through the gear play |
   | `front_stand_enable` | 0 | no front kickstand |

   A board that ran an older build keeps its saved values: use "reset to defaults" on the Tune page once.
3. **Calibrate the IMU** with the robot still.
4. **Wheels test** on a stand: both wheels must turn forward for a forward command. If one runs backward
   set `invert_left` / `invert_right`. If a wheel does not start at low speed raise `deadband_dc`
   (0.06 → 0.10–0.15 is typical for TT gearboxes).
5. **First balance**, hand ready.
6. **Neck**: Live page → Head tab, drag the dot (or Tune page, group Neck: `neck_pan_deg` ±90, `neck_tilt_deg` −30 … +60). If a
   servo turns the wrong way, rebuild with `-DNECK_PAN_SIGN=-1.0f` or `-DNECK_TILT_SIGN=-1.0f`.
7. **Kickstand**, hand ready. Tune page, group Kickstand, or the Stand row on Live: Deploy must swing the leg
   down onto the stop bar, Stow must bring the pad back to the stow-rest fingers. If either end is short, set
   `stand_trim_deg`. Then, balancing: disarm. The leg goes down, the robot leans back and settles on it at 9°.
   Arm: the wheels stand it up and the leg stows. There is no rest angle to choose.
8. **Phone**: press both side pads, lift the holder's top cap, slide the phone in, click the cap back on, twist the holder onto the puck until it clicks, pair.

## What to expect

Simulator, Studio → Train → Evaluation: 11 / 11 pass. The plant is a duty-driven DC motor (0.8 kgf·cm
stall, 200 rpm at 6 V, run at 7.4 V) with 4° of gearbox play and no encoders.

| scenario | result |
|---|---|
| standing 10 s | wobbles ±1° (0.5° rms), 6 cm drift |
| push 0.5 / 1 / 1.5 / 2 N for 0.2 s | recovers, peak lean 1.7 / 3.1 / 4.6 / 8.1° |
| drive 0.15 / 0.25 / 0.35 m/s commanded | holds, peak lean 3.3 / 3.5 / 3.5°; covers about 70 % of the commanded distance |
| weak motors (0.6 kgf·cm) with 8° of play, 1 N push | recovers |

A sweep over motor strength 0.6–1.0 kgf·cm, play 2–8° and battery 6.6–8.2 V passed 90 / 90 episodes.

Kickstand and falls (simulator, `python3 robots/flamy/cad/stand_parking_study.py --robot flamy_dc`, 10
randomized trials each: friction, phone mass, CoM, servo torque 80–100 %, TT stall 0.65–0.85 kgf·cm, battery
6.8–8.2 V, gear play 2–8°):

| scenario | result |
|---|---|
| rest down onto the leg (disarm while balancing) | 10 / 10, parked 3.0–3.3 s after disarming at 9.1°. Servo with the foot on the floor: 0.02 N·m at most. Stop bar: 0.13 N·m peak at touchdown |
| parked, disarmed | servo holds 0.003 N·m, stop bar 0.012 N·m. Stays parked with the servo switched off. Stays through 0.5, 1 and 2 N shoves for 0.2 s, forward and backward |
| stand up from the leg (arm while parked) | 9 / 10, balancing 1.1–1.2 s after arming. The one failure had the weakest motors (0.665 kgf·cm at 7.1 V) and the CoM 1.2 mm back: three tries, then FALLEN |
| get-up from flat on its back | 0 / 10, as designed: FALLEN after 0.75 s with the log "help me up", the leg does not move |
| backward shove while balancing (3.5 N for 0.3 s) | not caught. It rolls over the rear guard, the back of the phone holder touches the floor (10 / 10), then it rocks back and lies on the guard and the bracket at 81°, phone 99 mm up |
| power off while standing, tips over backward | 8 / 10 land on the rear guard with the phone at least 50 mm up; 2 / 10 roll over it and stay lying on the guard and the back of the holder |
| ESTOP while balancing | leg goes down; 6 / 10 end parked on it, 4 / 10 fall forward onto the bumper. When the body lands on the leg before it reaches the stop the servo sees up to its stall torque for a moment |
| get-up from face down | 0 / 10, as before the servo swap |
| forward shove 3 N × 0.3 s or more | tumbles over the bumper onto the holder, screen side down (the lips land, the glass does not), 0.9–1.2 m/s (like a 4–8 cm drop); lift it by hand |

Limits: two TT motors can hold only about 10° of lean, so anything beyond a 2 N tap tips it. It does not get
up from the floor by itself, on its back or face down: pick it up. With the old 20 kg·cm kickstand servo a
backward shove up to 3 N was caught on the stand; that is gone with the MG90S. The simulator has no wheel slip model beyond friction and assumes a
head that starts facing forward.

Not available yet: learned skills (its `skills/` folder is empty; the built-in controllers run).
The simulated head is jointed and servo-driven, so these results include it being pushed around.
