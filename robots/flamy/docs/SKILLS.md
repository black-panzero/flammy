# Flamy skills: training, evaluation, promotion

Flamy's motion skills (balance, get up, rest down, catch, turn left/right, drive straight) run inside the
**skill runtime** (`sim/skill_runtime.py`, with the C++ twin in `firmware/lib/skills`). Every skill has a
hand-written built-in controller. A **robot-package skill** in `skills/<name>/` with the same id replaces that
built-in on the sim virtual firmware and, once it is compiled in, on the ESP32
(docs/FLAMY_SKILLS_PLAN.md §3.4). Training searches for a package that does better than the built-in in
MuJoCo, then checks it against the built-in on the same randomized episodes. It is promoted only if it beats
or matches the built-in.

Latest numbers: [`training/results/skills.md`](../training/results/skills.md) (table) and
`training/results/skills.png` (plot).

## Status (2026-11-10)

- **Promoted** to `skills/` (`index.yaml: [balance, turn_left, turn_right]`):
  - `balance` v1 (gains). Success 52 % vs 40 % pooled over the strict push and tracking scenarios. Push
    recovery on flat goes from 70 to 92 %.
  - `turn_left` / `turn_right` v1 (mlp). 100 % like the built-in, but done in 1.3 s instead of 2.0 s, with
    final error 0.5–0.8° instead of 2°.
- **Built-ins still run** for get_up, rest_down, catch and drive_straight:
  - The learned get_up candidate (nose recovery 68 → 80 %) and rest_down candidate (2.0–3.5 s faster, ¼ the
    drift) are in `training/runs/`. They wait for the runtime to accept `gains` overrides on built-ins.
  - catch: the search found nothing better.
  - drive_straight: the learned candidate was worse.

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
  - stand servo torque 85–105 %, servo speed 300–420 °/s
- **Scenarios** (`envs.TASKS`):

  | scenario | what happens |
  |---|---|
  | `balance_push` | ±2–5 N shove, then recover |
  | `balance_track` | 0.2–0.4 m/s speed tracking, then stop |
  | `get_up_rest` | ARM while resting on the stand at α 2.5–60° |
  | `get_up_nose` | ARM while face-down on the nose bumper (~47°) |
  | `get_up_guard` | lying face down on the nose + phone holder (~79–112°). Unrecoverable: success means it gives up cleanly in FALLEN with the phone clear |
  | `rest_down` | DISARM while balancing, stand_rest_deg 10–60 |
  | `catch` | 15–30 N backward shove, then the stand catch |
  | `turn_left` / `turn_right` | 30–180°, the arg sign is random (the skill uses \|arg\|) |
  | `drive_straight` | 0.3–0.8 m |

- **Metrics** per episode:
  - success
  - time to upright / rest / done
  - peak stand-servo torque (DS3218MG stall is 1.96 N m)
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
| rest_down | same | REST_TOUCH_DEG, REST_LEAN_DEG, REST_LEAN_S |
| catch | same | CATCH_FAST_MAX_ALPHA, CATCH_SLOW_DPS, CATCH_HOLD_S |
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
- `get_up`, `rest_down`, `catch` and `drive_straight` stay **candidates**. A `gains` package for a skill
  other than balance needs the runtime to apply the overrides to the built-in controller. Today
  `PackageSkill` returns DONE at once for a non-balance `gains` package, which would break get-up.
  `promote` detects this (`skillpack.runtime_can_run`) and refuses. Those skills keep running the built-in
  hand-written controllers. What has to change for them to ship:
  - **sim:** skill_runtime has to apply `policy.json gains` to the built-in with the same id. The keys are
    the constant names above.
  - **firmware:** the matching constants in firmware/lib/skills/src/skills.h have to become runtime
    floats. Today they are `constexpr`.
- A learned replacement for the whole get-up (an MLP driving `wheel_accel` + `stand`) is possible with the
  runtime's action set, but it is not trained here. Each package skill uses one wheel mode for the whole
  skill, so a single network would have to free the wheels during the stand push and balance afterwards. On
  4 shared CPU cores that is hours of ES, not minutes. The face-down swing-up/catch handover is the weak spot
  of the built-in. It is the most valuable next learning target, once the runtime can run a learned swing
  phase inside the built-in state machine.
- `drive_straight` cannot be an `mlp` package today: there is no action for the balancing speed setpoint
  (`cmd_v`).
- The nose + phone-holder pose (~79–112°, wheels off the floor) is **not recoverable** by any controller
  tried. The skill must end in FALLEN and wait for a human. `get_up_guard` checks that it does.
- At α ≈ 31–34° the chassis' rear-bottom edge touches the floor as well as the stand foot. This comes from
  the CAD. The robot still counts as resting (the phone is clear), but the contact is reported.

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

- `train_balance`, `train_get_up`, `train_rest_down`, `train_catch`, `train_turn_left`, `train_turn_right`,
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
