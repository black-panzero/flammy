# Flamy 3 · Locked

The covered TT-motor Flamy with the locked holder (cradle + latched cap). Twin: `robots/flamy_shell_mag` (same body, drive, electronics and
firmware profile; only the phone mount differs).

- Design, motor fit, wheel, printing, phone mounts: `robots/flamy_dc/docs/BODY_SHELL.md`
- Build and bring-up: `docs/BUILD.md`
- Print files: `robots/flamy_dc/cad/body/print/`
- Models here (`meshes/`, `mjcf/`, `urdf/`, the `physical` and `mass_properties` sections of `robot.yaml`) are
  generated: `python3 robots/flamy_dc/cad/body/export_models.py`

Servos: three MG90S (neck pan, neck tilt, tail). The tail is a parking leg only: it props the parked robot and
cannot lift it, so the robot does not get up after a fall and has to be picked up.

Status: designed and simulated. Nothing has been printed yet.
