# Workspace contract (W1 + W2, W4 additions)

Binding interface between the Studio backend and the web UI for robot workspaces. Plan: docs/WORKSPACES.md.
Source of the per-robot content: the `workspace:` block in `robots/<id>/robot.yaml`.

## Robot package layout (W2)

```
robots/<id>/
  robot.yaml                 manifest; `sim.module` becomes a package-relative file path
  sim/<id>_sim.py            sim class (moved from studio/perceptx_studio/sims/<id>.py, or sim_core.py for flamy)
  training/jobs.py           JOBS registry (below); evals/scripts for this robot live here too
  docs/                      ASSEMBLY.md, WIRING.md, BRINGUP.md (+ README.md); paths referenced by `workspace.setup[].doc`
  ui/instrument.js           Live-view plugin (below)
  firmware/                  PlatformIO project (Flamy now; rover/crab placeholder README until W3)
```
Manifest `sim:` after the move: `{file: sim/<id>_sim.py, class: XxxSim, mjcf: mjcf/scene.xml}` (paths
relative to the package). Studio imports the sim by file path; the sim imports the protocol as
`from perceptx_studio import protocol` (Studio puts `studio/` on sys.path). Old import paths
(`perceptx_studio.sim_core`, `perceptx_studio.sims.rover|crab`) remain as thin re-export shims for one release.

### training/jobs.py
```python
JOBS = {
  "<kind>": {
    "title": "Gait search", "description": "...",
    "config": {"generations": 8, ...},          # defaults; UI renders number/enum fields from these
    "run": callable(config: dict, progress_cb(frac: float, metrics: dict|None)) -> dict,  # result JSON
  },
}
```
Flamy: lqr, cem_gains, eval (from training/api.py). Rover: eval (rover_eval scenarios), terrain_sweep.
Crab: eval (crab_eval), gait_search (random/CEM over step_height, stride, cycle_s per gait). Jobs run in
a subprocess (existing train_worker) with the package dir as cwd context.

## Data layout
`studio/data/workspaces/<id>/{recordings/, train/, params/, missions/, setup.json, link.json, session.json}`
(W4: `setup.json` = `{steps: {id: {done, done_at, auto?}}, skills: {name: last result}}`; `params/` = Tune snapshots)
`studio/data/shared/{places.json, datasets/, phone/}`. Migrate existing `studio/data/{recordings,train,places.json}`
on first start (flamy gets the old recordings/train; places → shared).

## HTTP
- `GET /robots/<id>/ui/<file>.js` (JS modules), `GET /robots/<id>/docs/<file>.md`, `GET /robots/<id>/cad/renders/<img>`,
  `GET /robots/<id>/urdf/<file>.urdf` and `GET /robots/<id>/meshes/<file>.stl` (the Overview's live CAD view, read-only).
  Whitelist exactly those five subfolders, each with its own extensions (`.xacro`, FreeCAD/STEP sources, `mjcf/`, `sim/`
  stay unreachable). Keep `/assets/robots/<id>/cad/renders/*` as an alias.
- `GET /api/config` unchanged.

## WebSocket (additions; everything in STUDIO_API.md stays)

### Server → UI
| type | fields |
|---|---|
| `hello` | + `workspaces`: [WorkspaceCard], + `active_workspace`: id |
| `workspace` | the full **WorkspaceDescriptor** of the active robot. Sent on connect and after every switch. |
| `workspace_switch` | `{status: "ok" \| "refused" \| "confirm", from, to, reason}` |
| `setup` | `{robot, steps: [{id, title, doc_url, action, done, done_at, auto, skill?, check?, check_status?, check_error?}] , progress: 0..1}` (W4: STUDIO_API.md "Setup") |
| `setup_action` | `{robot, step, action, skill?, context: "setup"\|"sim", status: running\|done\|failed\|refused, lines: [], result, reason?, needs?, needs_confirm?}` (W4) |
| `tune_snapshots` / `tune_diff` / `tune_result` | Tune page answers (W4: STUDIO_API.md "Tune") |
| `firmware` | `{robot, project_exists, envs, default_env, pio_available, status, monitor_baud}` + the Firmware tool state (`history`, `job`, `monitor`, `pio_path`; jobs and the serial monitor: STUDIO_API.md "Firmware") |

**WorkspaceCard** `{id, name, kind, glyph, render_url|null, status: "sim"|"online"|"offline", sim_available,
setup_progress: 0..1, last_session: iso|null, firmware_status: "ready"|"planned"}`

**WorkspaceDescriptor**
```
{ id, name, kind, glyph, version, status, capabilities,
  drive: {...}, holonomic: bool, joints: [names], physical: {...}, mass_properties: {...}, components: {...},
  params_schema: [{id,name,default,min,max,unit,note}], tune_groups: [{title, params:[names]}],
  tune_charts: [{title, unit, series: [STATE/IMU field names]}],      # W4, manifest workspace.tune.charts
  skills: [{name, id, arg, title, description, needs, timeout_s, expect?, ranges?}],   # W4, manifest skills:
  moves: [{name, id, title, face, duration_s, description, arg?}],   # manifest moves: (STUDIO_API.md "Moves")
  pages: ["overview","live","setup","firmware","tune","train","missions","hardware","logs"],
  live: {instrument_url: "/robots/<id>/ui/instrument.js" | null, controls: [...]},
  setup: {steps: [...], progress},
  firmware: {project_exists, envs, default_env, monitor_baud, status: "ready"|"planned", pins: {...}},
  training: {jobs: [{kind, title, description, config}], history: [last 20 results summaries, each with `params` {name: value} | null]},
  sim: {available, error, scenarios, terrains},
  missions: {skills: [...], history: [last 20]},
  hardware: {renders: [urls], docs: [{title, url}], bom: components,
             urdf_url: "/robots/<id>/urdf/<id>.urdf" | null},   # flat URDF (else the only urdf/*.urdf); null = no CAD view
  link: {last_addr|null}, data_dir }
```

### UI → Server
| type | fields |
|---|---|
| `workspace` | `{action: "select", id, confirm?: bool}` — switch flow below. The old `robot` select stays as an alias. |
| `setup` | `{action: "set", step, done: bool}` → persisted to setup.json, answered with `setup` |
| `action` | `{name: "skill.<n>" \| "mode.<m>" \| "firmware.<a>", step?, confirm?, arg?, stop?, context?: "setup"(default, real robot only)\|"sim"}` → `setup_action` (W4) |
| `tune` | `{action: snapshots\|save\|restore\|delete\|diff\|export\|import\|apply_result, …}` (W4) |
| `train` | `{kind, config}` resolved against the **active workspace's** JOBS |
| `move` | `{name, action?: start\|stop, arg?}` → SKILL on the robot link; answered by `move` status (STUDIO_API.md "Moves") |

### Switch flow (server)
1. If armed (state BALANCING/ACTIVE/ARMED_WAIT) → `workspace_switch {status:"refused", reason:"Disarm first"}`.
2. If a training job runs and `confirm` is not true → `{status:"confirm", reason:"Training job running; switching stops it"}`.
3. Else: stop drive streaming → stop recorder → stop job → stop sim → close link → activate → restore link
   (sim if the previous robot was on sim, else its last_addr) → start sim if it was running → send `workspace`,
   `robot`, `link`, `sim`, `setup`, params → `{status:"ok"}`. Phone link and places persist.
4. Persist `session.json` (last active, timestamps) so Studio reopens the last workspace.

## UI plugin contract: `robots/<id>/ui/instrument.js`
```js
export function mount(el, ctx) {   // ctx: {robot: WorkspaceDescriptor, theme: "light"|"dark", send(msg), tokens}
  return {
    update(state, joints) {},      // called from the shared rAF loop; state = latest STATE dict, joints = {names, angles_rad}
    resize(w, h) {},
    destroy() {},
  };
}
```
No imports from outside `/robots/<id>/ui/` except the shared helpers `"/js/frame.js"` and `"/js/ui.js"`
(absolute paths). Must draw with the CSS tokens (read via getComputedStyle) so light/dark work.

## URL
`#/<robot>/<page>`; `#/` = Home (workspace picker). Unknown robot → Home. Opening a URL for a robot
that is not active triggers a `workspace` select (with the same refusal rules).

## Overview CAD view (live design)
The Overview hero draws `hardware.urdf_url` with the STL meshes it names (three.js, vendored in `studio/web/vendor/three`,
MIT; nothing loads from the network). Mesh `filename`s resolve as `package://<pkg>/<path>` → `/robots/<id>/<path>`,
relative paths against the URDF URL; STL in metres, binary or ASCII. Link colours come from the URDF `<material>` rgba
(sRGB). Driven from the active workspace's telemetry, generically:
- JOINTS angles by name onto URDF joints of the same name (revolute/continuous about `axis`, prismatic along it);
  `<mimic>` joints follow their master (`multiplier`, `offset`). Unknown names are ignored, unreported joints stay at 0.
- STATE `pitch_deg` (+ = nose/top forward) → +rotation about body y; `roll_deg` when present (+ = right side down) → +about x.
- `continuous` joints not in JOINTS whose axis is the body's lateral axis are wheels: spin = ∫ v_side / r (side from the
  joint's body-frame y; r from a collision cylinder, else the visual's extent).
- `x_mm`, `y_mm`, `heading_deg` slide and turn the ground grid; the robot stays centred, lowest point on the ground.
- No STATE for 1.5 s → eases back to the zero pose with an "Offline / No telemetry" note.
The WebGL context exists only while that workspace is active and its Overview is on screen (disposed on switch).
