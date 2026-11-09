# training/ (moved)

Training and evaluation now live in each robot package (docs/WORKSPACES.md, protocol/WORKSPACE_CONTRACT.md):

| Robot | Folder | Studio jobs (`training/jobs.py` JOBS) | Scripts |
|---|---|---|---|
| Flamy | [`robots/flamy/training/`](../robots/flamy/training/) | `lqr`, `cem_gains`, `eval` | `api.py`, `lqr.py`, `gain_search.py`, `eval.py`, `scenarios.py`, `results/` |
| Rover | [`robots/rover/training/`](../robots/rover/training/) | `eval`, `terrain_sweep` | `rover_eval.py` |
| Crab  | [`robots/crab/training/`](../robots/crab/training/) | `eval`, `gait_search` | `crab_eval.py` |

Run the scripts from the repo root as before, with the new path, for example
`python3 robots/flamy/training/eval.py`, `python3 robots/rover/training/rover_eval.py --quick`,
`python3 robots/crab/training/crab_eval.py --selftest`.

In Studio, the Simulate & Train page lists the active robot's JOBS; each job runs in a subprocess
(`perceptx_studio.train_worker`) with the robot package as working directory, and its result lands in
`studio/data/workspaces/<id>/train/<job_id>.json`.

A `jobs.py` is a plain module:

```python
JOBS = {
    "<kind>": {"title": "...", "description": "...",
               "config": {...defaults...},          # the UI renders a field per key
               "options": {"key": ["a", "b"]},      # optional: enum choices for string fields
               "run": lambda config, progress_cb: {...result JSON...}},   # progress_cb(frac, metrics)
}
```
Keep heavy imports (MuJoCo, the sim) inside the run functions: Studio imports jobs.py to list the jobs.
