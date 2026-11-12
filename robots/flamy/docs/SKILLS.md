# Flamy skills: training, evaluation, promotion

Flamy's motion skills (balance, get up, rest down, turn left/right, drive straight) run inside the
**skill runtime** (`sim/skill_runtime.py`, with the C++ twin in `firmware/lib/skills`). Every skill has a
hand-written built-in controller. A **robot-package skill** in `skills/<name>/` with the same id replaces that
built-in on the sim virtual firmware and, once it is compiled in, on the ESP32
(docs/FLAMY_SKILLS_PLAN.md §3.4). Training searches for a package that does better than the built-in in
MuJoCo, then checks it against the built-in on the same randomized episodes. It is promoted only if it beats
or matches the built-in.

Latest numbers: [`training/results/skills.md`](../training/results/skills.md) (table) and
`training/results/skills.png` (plot).

## Status (2026-11-13, after the kickstand servo became an MG90S)

- The kickstand is a parking leg now. It parks the robot at 13° and nothing else: no catch, no get-up from the
  back, no choice of rest angle (`ASSEMBLY.md`, "Rear kickstand").
- **Promoted** to `skills/` (`index.yaml: [balance, get_up, turn_left, turn_right]`):
  - `get_up` v2 (gains), retrained on the new robot. Standing up from the parked lean: 100 % with or without it.
    Face down on the nose bumper: 54 % against 14 % for the built-in constants.
  - `turn_left` / `turn_right` v1 (mlp). 100 % on flat and rough, re-checked on the new model.
  - `balance` v1 (gains). **Now worse than the default gains**: 33 % against 86–90 % push recovery on the current
    model, and already 40 % on the model before the servo swap. It is still installed; see the note in
    `training/results/skills.md`.
- **Built-ins run** for rest_down and drive_straight:
  - rest_down: retrained, the candidate was no better (95 % against 96 %). The v1 package tuned for the strong
    servo is removed.
  - drive_straight: the learned candidate was worse.
- catch is gone: the leg cannot catch a fall.

## How it works

- **Physics + firmware:** every episode runs `sim/flamy_sim.py` (FlamySim, the virtual firmware: supervisor,
  complementary filter, PD balance loop, step generator, servo slew, skill runtime) on the CAD-derived MJCF.
  It is driven through FWP1 frames the way Studio drives it (HELLO, ARM, SKILL, DRIVE, heartbeats). So a
  policy is trained and scored through the same code path that runs it on the robot. Its observations come
  from the runtime's `Obs` (fused IMU pitch, gyro rates, step-generator wheel speed, stand angle, params,
  SKILL arg), never from MuJoCo ground truth. Ground truth is used only for scoring.
- **Terrains** (`training/envs.py`):
  - `flat`
  - `rough`: heightfield with 0–14 mm bumps
  - `rocks`: 70 boxes 5–14 mm high
  - `step`: a 15 mm step up at x = 0.30 m
  - `ramp`: an 8° ramp up to a 60 mm plateau

  The same geometry goes to the Studio arena as `arena_scene`.
- **Domain randomization** per episode:
  - phone mass ±40 g, CoM height ±15 mm, CoM x ±3 mm
  - rotor lag 1–6 ms, loop latency 0–6 ms
  - stepper pull-out torque 0.30–0.45 N m
  - IMU noise ×0.5–2, gyro bias ±0.3 °/s, initial tilt ±2°
  - floor and terrain friction = tire friction, 0.5–1.2. MuJoCo takes the larger friction of a contact
    pair, so changing only the tire would do nothing.
  - stand servo (MG90S) torque 80–100 % (80 % = on a 5 V rail), servo speed 480–660 °/s
- **Scenarios** (`envs.TASKS`):

  | scenario | what happens |
  |---|---|
  | `balance_push` | ±2–5 N shove, then recover |
  | `balance_track` | 0.2–0.4 m/s speed tracking, then stop |
  | `get_up_rest` | ARM while parked on the kickstand (13° lean back): the wheels stand the body up |
  | `get_up_nose` | ARM while face-down on the nose bumper (~47°) |
  | `get_up_guard` | lying face down on the nose + phone holder (~79–112°). Unrecoverable: success means it gives up cleanly in FALLEN with the phone clear |
  | `rest_down` | DISARM while balancing: lean back onto the kickstand, end parked at 13° |
  | `turn_left` / `turn_right` | 30–180°, the arg sign is random (the skill uses \|arg\|) |
  | `drive_straight` | 0.3–0.8 m |

- **Metrics** per episode:
  - success
  - time to upright / rest / done
  - peak stand-servo torque (MG90S stall is 0.216 N m; the leg swinging freely already shows up to that for a moment, the load on the parked leg goes into its hard stop)
  - drift (xy displacement)
  - phone clearance: lowest phone-box corner above the terrain under it, ray-cast
  - turn and drive errors

## What is learned per skill, and why

The ES (`training/es.py`) is numpy CMA-ES (OpenAI-ES is also available). It runs over a handful of
**structured parameters**, not raw network weights. On 2 CPU workers, a 100+-dimensional MLP needs hours
of 1 s episodes. A 2–5-D structured search converges in minutes and stays interpretable. Each search
starts at the built-in's values.

| skill | package kind | searched parameters |
|---|---|---|
| balance | `gains` (runtime applies them while BALANCING) | kp_pitch, kd_pitch, kp_speed, ki_speed |
| turn_left / turn_right | `mlp` (relu 8 → tanh 5 → linear 2; policy.h) | gain K, max rate W, yaw-rate lead, done window (angle tol, rate tol) |
| get_up | `gains` = built-in constant overrides | GETUP_HANDOVER_DEG, SWING_ACCEL, SWING_CATCH_DEG, GETUP_SETTLE_S |
| rest_down | same | REST_LEAN_DEG, REST_LEAN_S |
| drive_straight | same | DRIVE_SPEED, DRIVE_GAIN |

The **turn MLP** is compiled exactly from a structured controller, `skillpack.turn_mlp`, with unit tests
checking that the two are equal:

- goal = |arg| in cdeg → rad, or 90° when arg = 0 (built in through a relu "hat" unit)
- error: e = goal − sign·progress − lead·sign·yaw_rate
- command: yaw_rate_cmd = sign·W·tanh(K·e/W)
- `done` turns on inside a window |e| < tol and |yaw rate| < rtol

The obs/act names are the runtime's: `target`, `progress`, `yaw_rate` → `yaw_rate`, `done`. So the same
weights run in skill_runtime.PolicyNet and in the firmware's float-array MLP.

**Limits, honestly:**
- **The kickstand is an MG90S parking leg** (`ASSEMBLY.md`, "Rear kickstand"). It cannot lift the body or stop a
  fall. There is no `catch` skill to train (`envs.task_catch` returns "not available"), `get_up` from the back
  always fails by design, and `rest_down` / `get_up_rest` have one pose, the 13° park lean. The swing-leg and
  front-stand code paths are still in the runtime and are tested on a fake model (`studio/tests/flamy_front_fake.py`).
- `get_up` and `rest_down` packages are `gains` packages: overrides of the built-in controller's tuning constants.
  For the parking leg only GETUP_HANDOVER_DEG, GETUP_SETTLE_S and the two SWING_* constants (face-down wheel
  throw) matter in `get_up`, and REST_LEAN_DEG / REST_LEAN_S in `rest_down`.
- The face-down wheel throw is the weak spot: about half the starts on the nose bumper get up with the promoted
  constants, 14 % with the built-in ones. Treat it as "sometimes", not as a feature.
- `drive_straight` cannot be an `mlp` package today: there is no action for the balancing speed setpoint
  (`cmd_v`).
- The nose + phone-holder pose (~79–112°, wheels off the floor) is **not recoverable** by any controller
  tried. The skill must end in FALLEN and wait for a human. `get_up_guard` checks that it does.

## Commands

```bash
# train one skill (CMA-ES, then 50 episodes per scenario vs the built-in), candidate -> training/runs/<job>/<name>/
python3 robots/flamy/training/skillpack.py train turn_left --iters 10 --pop 8 --eval 50
# promote a candidate (refuses one that is worse than the built-in or that the runtime cannot run)
python3 robots/flamy/training/skillpack.py promote <job_id> turn_left
# list installed / built-in / candidate skills
python3 robots/flamy/training/skillpack.py list
# evaluate what is installed: FlamySim loads robots/flamy/skills/ itself
python3 robots/flamy/training/skillpack.py eval --n 50
# tests (a few seconds)
python3 -m unittest robots.flamy.training.tests.test_skills
cd studio && python3 -m unittest tests.test_arena
```

On the Simulate & Train page in Studio, the training jobs (`training/jobs.py`) are:

- `train_balance`, `train_get_up`, `train_rest_down`, `train_turn_left`, `train_turn_right`,
  `train_drive_straight`: config `iters`, `pop`, `episodes` per generation, `eval_episodes`, `seed`,
  `workers` ≤ 2, and `promote` (auto-promote when it beats or matches the built-in)
- `eval_skills`
- `promote_skill`: `{job, name}`

Each run writes the following to `training/runs/<job_id>/`:

- `<name>_es.json`: the checkpoint. A search resumes from it, and the arena watches its current mean.
- `<name>_result.json`
- `<name>/`: skill.yaml, policy.json, policy.h

**Promote** does the following:

1. Copies the candidate into `skills/<name>/`.
2. Bumps `version` and sets `status: promoted`.
3. Regenerates `policy.h`.
4. Writes `skills/index.yaml` (`skills: [names]`).
5. Runs `firmware/scripts/gen_skills.py` to rebuild `lib/skills/src/skills_generated.h`.

The training arena (Studio, `studio/perceptx_studio/arena.py`) plays episodes of an installed skill, or of a
training job's latest candidate, on any terrain at ¼–4× real time.

## Files

- `training/envs.py`: terrains, randomization, tasks, the picklable `evaluate()` worker
- `training/es.py`: CMA-ES / OpenAI-ES, process pool (≤ 2 workers), checkpoints, progress callback
- `training/skillpack.py`: per-skill parameter spaces, turn-MLP compiler, packaging, evaluation vs baseline,
  promote, list, report
- `training/jobs.py`: the Studio jobs
- `training/tests/test_skills.py`
- `skills/`: installed packages + `index.yaml`
- `training/runs/`: candidates
- `training/results/skills.md` and `skills.png`
