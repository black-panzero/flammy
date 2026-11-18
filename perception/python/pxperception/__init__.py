"""PerceptX Perception: SLAM, world model and navigation for phone-class robots (Python side).

The algorithms live in the portable C++ core (perception/core); this package binds it (core.py),
feeds it from cameras / recordings / the MuJoCo room (sources.py, sim.py), serves a live viewer
(service.py) and runs reproducible experiments with metrics (experiment.py, evaluate.py).
"""
from .core import Engine, build_library  # noqa: F401

__version__ = "0.1.0"
