"""Deprecated shim (one release): the rover sim moved to robots/rover/sim/rover_sim.py (WORKSPACE_CONTRACT.md)."""
from . import reexport as _reexport

_reexport("rover", "sim/rover_sim.py", globals())
