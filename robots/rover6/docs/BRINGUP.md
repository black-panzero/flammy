# Rover 6 bring-up

Studio's Setup page walks through these steps (`robot.yaml` `workspace.setup`). Each skill runs in the sim too
(Setup -> "Run in sim"), so you can see what a pass looks like before the hardware exists.

1. **Charge** the 2S pack above 7.0 V.
2. **Servo scan** (`servo_scan`, SKILL 65): all 6 ids answer, voltage 6.5-8.5 V, temperature under 60 C. If a
   servo reports an over-voltage fault on a full pack, its voltage limit is still at the factory 7.4 V
   (docs/WIRING.md, "Servo variant and voltage").
3. **IMU calibration** (MODE calibrate) with the rover still and level, then **IMU check** (`imu_check`, SKILL 64).
4. **Steering check** (`steer_check`, SKILL 67, arg = sweep deg, default 40): every corner goes to +40, -40 and
   0 deg within 3 deg. If a corner turns the wrong way, its horn is on the wrong way round: + must point the
   wheel to the left.
5. **Wheel test** (`wheel_test`, SKILL 66, wheels lifted, arg = duty %): each wheel forward then back. "rev" means
   swap that motor's leads.
6. **Suspension check** (`suspension_check`, SKILL 68): swing each bogie by hand to its +-35 deg stops; it must
   fall back freely. With the hips powered, push the body nose-down: the deck should come back level within a
   second (`level_gain` 1.0). Rock it side to side: it should roll freely (virtual differential).
7. **First drive** (armed, Live page): straight at 0.1 m/s, then turn in place. The corners must swing to about
   +-40 deg before the wheels start.
8. **Moves**: Live -> Moves. Try `nod_yes` and `bow` first (hips only), then `hello` (steering only).
9. **Phone**: mount it in the head (landscape, camera forward) and pair. The Face tab shows the landscape face.

## Tune (Tune page)

- `level_gain` (1/s): 0 lets the body ride at the rockers' average like Curiosity; 1-2 keeps the deck level on
  slopes. Higher values make it hunt.
- `hip_trim_deg`: deck pitch trim, + = nose down. Use it if the phone looks too far up or down.
- `steer_speed_dps`: steering slew. The default 270 deg/s is under the servo's no-load speed (312 deg/s at
  7.4 V); lower is quieter.
