# Flamy 3 run recordings

Telemetry from the real robot during bring-up (see ../docs/BRINGUP_LOG.md). Studio records every armed run.

- `<time>.jsonl.gz`: everything in the run, one JSON object per line: state (50 Hz), IMU, motor output,
  commands, the robot's log and the settings at arm time.
- `<time>.report.txt`: the automatic diagnosis. `<time>.png`: tilt, wheel speed and motor power.

Re-analyse one: `gunzip -k <file>.jsonl.gz`, then from `studio/`:
`python3 -m perceptx_studio.run_report <file>.jsonl`.

Live recordings are written to `studio/data/workspaces/flamy_shell/recordings/` (not in git); copy the ones
worth keeping here.
