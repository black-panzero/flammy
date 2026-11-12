# TT gear motor (dual shaft)

`tt_motor_dual_shaft.step` is the yellow TT DC gear motor with a shaft out of both sides, copied from the
project owner's download folder (`motor cad/tt-motor-dual-shaft-1.snapshot.1.zip`, "TT Motor Dual Shaft").
It is a third-party model: check its licence before publishing this folder.

`tt_motor.py` loads it under `freecadcmd` and places it (shaft along y, motor end up). The rovers' CAD builds use
it: `robots/rover6/cad/build_rover6.py` (one motor per wheel) and `robots/rover/cad/build_rover.py`.

Key dimensions (mm): housing 70.2 x 22.5 x 18.8, shaft 5.4 double-D with 3.6 flats, 7.9 mm stub each side,
2 x M3 holes 17.6 apart 20.6 from the shaft, locating nub 11.3 from the shaft, 30.6 g.
