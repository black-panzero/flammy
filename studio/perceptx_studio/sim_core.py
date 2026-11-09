"""Deprecated shim (one release): Flamy's sim moved to robots/flamy/sim/flamy_sim.py (WORKSPACE_CONTRACT.md).
`from perceptx_studio.sim_core import FlamySim` keeps working; new code loads the sim from the manifest."""
from .sims import reexport as _reexport

_reexport("flamy", "sim/flamy_sim.py", globals())
