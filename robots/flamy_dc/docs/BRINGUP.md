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
   | `kp_motor_dc` | 0.8 | below 0.2 it falls in the simulator: the motor needs the acceleration term |
   | `front_stand_enable` | 0 | no front kickstand |

   A board that ran an older build keeps its saved values: use "reset to defaults" on the Tune page once.
3. **Calibrate the IMU** with the robot still.
4. **Wheels test** on a stand: both wheels must turn forward for a forward command. If one runs backward
   set `invert_left` / `invert_right`. If a wheel does not start at low speed raise `deadband_dc`
   (0.06 → 0.10–0.15 is typical for TT gearboxes).
5. **First balance**, hand ready.
6. **Neck**: Live page → Head tab, drag the dot (or Tune page, group Neck: `neck_pan_deg` ±90, `neck_tilt_deg` −30 … +60). If a
   servo turns the wrong way, rebuild with `-DNECK_PAN_SIGN=-1.0f` or `-DNECK_TILT_SIGN=-1.0f`.
7. **Phone**: press both side pads, lift the holder's top cap, slide the phone in, click the cap back on, twist the holder onto the puck until it clicks, pair.

## What to expect

Simulator, Studio → Train → Evaluation: 11 / 11 pass. The plant is a duty-driven DC motor (0.8 kgf·cm
stall, 200 rpm at 6 V, run at 7.4 V) with 4° of gearbox play and no encoders.

| scenario | result |
|---|---|
| standing 10 s | wobbles ±1° (0.5° rms), 6 cm drift |
| push 0.5 / 1 / 1.5 / 2 N for 0.2 s | recovers, peak lean 1.4 / 2.7 / 4.0 / 5.2° |
| drive 0.15 / 0.25 / 0.35 m/s commanded | holds, peak lean 2.9 / 3.7 / 3.8°; covers about 70 % of the commanded distance |
| weak motors (0.6 kgf·cm) with 8° of play, 1 N push | recovers |

A sweep over motor strength 0.6–1.0 kgf·cm, play 2–8° and battery 6.6–8.2 V passed 90 / 90 episodes.

Kickstand and falls (simulator):

| scenario | result |
|---|---|
| get-up from resting on the stand | 4 / 4, balancing 1.4–1.5 s after arming |
| backward shove up to 3 N × 0.3 s | caught, rests at 46° on tyres + stand foot, holder off the floor |
| backward shove of 4 N × 0.3 s or more | tumbles over the stand onto the holder's back at 0.5–0.9 m/s (like a 1–4 cm drop); lift it by hand |
| forward shove 3 N × 0.3 s or more | tumbles over the bumper onto the holder, screen side down (the lips land, the glass does not), 0.9–1.2 m/s (like a 4–8 cm drop); lift it by hand |

Limits: two TT motors can hold only about 10° of lean, so anything beyond a 2 N tap tips it, and it does
not get up from face-down by itself. The simulator has no wheel slip model beyond friction and assumes a
head that starts facing forward.

Not available yet: learned skills (its `skills/` folder is empty; the built-in controllers run).
The simulated head is jointed and servo-driven, so these results include it being pushed around.
