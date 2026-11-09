"""Deprecated shim (one release): the crab sim moved to robots/crab/sim/crab_sim.py (WORKSPACE_CONTRACT.md)."""
from . import reexport as _reexport

_reexport("crab", "sim/crab_sim.py", globals())
