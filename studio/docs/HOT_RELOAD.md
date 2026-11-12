# Hot reload

Studio watches its own files while it runs, so the browser on this PC follows your edits without a manual refresh.
It is on by default.

| What changed | What happens |
|---|---|
| A stylesheet in `studio/web/css/` | Open pages swap that stylesheet in place. No reload, nothing on screen resets. |
| Any other file in `studio/web/` | Open pages reload on the same route. |
| A robot's `ui/`, `docs/`, `cad/renders/`, `meshes/` or `urdf/` | Open pages reload. |
| Studio's Python (`studio/perceptx_studio/`), a `robot.yaml`, or a robot's `mjcf/`, `params/`, `sim/`, `training/` | The server restarts itself with the same arguments (about a second), then pages reload. |
| A USB serial board is plugged in or removed | The Firmware page rescans its ports by itself. |

Connected devices (phones, other browsers) were already live: the server pushes the `sessions` list whenever
one joins or leaves.

## Rules the restart follows

- The new code is imported in a separate process first. If it does not load (a file saved half-way, a syntax
  error), Studio keeps running the old code and shows the error in a small note at the bottom of the page.
- It waits while a firmware build or upload is running, while a training run is going, and while a real robot
  is armed. A note on the page says what it is waiting for.
- The simulator restarts with the server, so a simulated robot starts again from its start pose.

## Switches

- `--no-restart`: pages still reload, the server never restarts itself.
- `--no-hot`: everything off.
- `?hot=0` in the address bar: this one page ignores hot reload.

The phone pages (`face.html`, `phone.html`) do not load the hot reload script: a reload there would drop the
motion and camera permissions the phone granted.

## How it works

`perceptx_studio/hotreload.py` polls file times twice a second (standard library only) and publishes events on
`GET /api/hot` as Server-Sent Events. `web/js/hot.js` listens. Each server process has a boot id; a page that
reconnects and sees a new one reloads. Tests: `tests/test_hotreload.py`.
