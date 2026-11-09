"""Per-robot simulators, loaded from each manifest's `sim:` block (protocol/SIM_INTERFACE.md).

    factory = load_sim("rover")      # -> zero-arg callable returning a RoverSim (built lazily)
    sim = factory()                  # raises SimUnavailable if the module/class/MJCF isn't there yet

`load_sim` itself never imports the simulator, so Studio can list robots and switch between them
while a sim is still being written; the error surfaces when the sim thread starts it.
"""
from __future__ import annotations

import importlib
import importlib.util
import logging
from pathlib import Path
from typing import Any, Callable, Dict, Optional, Tuple

log = logging.getLogger("studio.sims")

REPO_ROOT = Path(__file__).resolve().parents[3]
TERRAINS = ("flat", "rough", "rocks", "ramp")


class SimUnavailable(RuntimeError):
    """The robot has no usable simulator (yet)."""


def manifest(robot_id: str, repo_root: Optional[Path] = None) -> Dict[str, Any]:
    root = Path(repo_root or REPO_ROOT)
    path = root / "robots" / robot_id / "robot.yaml"
    if not path.is_file():
        raise SimUnavailable(f"no manifest robots/{robot_id}/robot.yaml")
    try:
        import yaml  # type: ignore
    except ImportError as e:  # pragma: no cover
        raise SimUnavailable("PyYAML not installed") from e
    return yaml.safe_load(path.read_text()) or {}


def sim_spec(robot_id: str, repo_root: Optional[Path] = None) -> Tuple[str, str, Optional[Path]]:
    """(module, class, mjcf path or None) from the manifest `sim:` block."""
    m = manifest(robot_id, repo_root)
    sim = m.get("sim") or {}
    module, cls = sim.get("module"), sim.get("class")
    if not module or not cls:
        raise SimUnavailable(f"robots/{robot_id}/robot.yaml has no sim: module/class")
    mjcf = sim.get("mjcf")
    mjcf_path = (Path(repo_root or REPO_ROOT) / mjcf) if mjcf else None
    return str(module), str(cls), mjcf_path


def sim_status(robot_id: str, repo_root: Optional[Path] = None) -> Tuple[bool, Optional[str]]:
    """Cheap availability check (no import of the sim module): (available, reason-if-not)."""
    try:
        module, _cls, mjcf = sim_spec(robot_id, repo_root)
    except SimUnavailable as e:
        return False, str(e)
    try:
        found = importlib.util.find_spec(module) is not None
    except (ImportError, ValueError):
        found = False
    if not found:
        return False, f"{module} not written yet"
    if mjcf is not None and not mjcf.is_file():
        return False, f"{_rel(mjcf, repo_root)} missing"
    if importlib.util.find_spec("mujoco") is None:
        return False, "mujoco not installed"
    return True, None


def load_sim(robot_id: str, repo_root: Optional[Path] = None) -> Callable[[], Any]:
    """Return a factory for the robot's simulator. Never raises; the factory raises SimUnavailable."""

    def factory() -> Any:
        module, cls_name, mjcf = sim_spec(robot_id, repo_root)
        try:
            mod = importlib.import_module(module)
        except ModuleNotFoundError as e:
            if e.name and module.startswith(e.name):
                raise SimUnavailable(f"{robot_id}: {module} not written yet") from e
            raise
        cls = getattr(mod, cls_name, None)
        if cls is None:
            raise SimUnavailable(f"{robot_id}: {module} has no class {cls_name}")
        if mjcf is not None and mjcf.is_file():
            sim = cls(mjcf_path=str(mjcf))
        elif mjcf is not None and robot_id != "flamy":
            raise SimUnavailable(f"{robot_id}: {_rel(mjcf, repo_root)} missing")
        else:
            sim = cls()
        if not getattr(sim, "robot_id", None):
            try:
                sim.robot_id = robot_id
            except AttributeError:
                pass
        return sim

    factory.robot_id = robot_id  # type: ignore[attr-defined]
    return factory


def _rel(p: Path, repo_root: Optional[Path]) -> str:
    try:
        return str(p.relative_to(Path(repo_root or REPO_ROOT)))
    except ValueError:
        return str(p)
