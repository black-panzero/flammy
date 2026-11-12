"""Per-robot simulators, loaded from each robot package (protocol/SIM_INTERFACE.md, WORKSPACE_CONTRACT.md).

The manifest `sim:` block names the sim inside the package:

    sim: {file: sim/rover_sim.py, class: RoverSim, mjcf: mjcf/scene.xml}     # paths relative to robots/<id>/

    factory = load_sim("rover")      # -> zero-arg callable returning a RoverSim (built lazily)
    sim = factory()                  # raises SimUnavailable if the file/class/MJCF isn't there yet

The sim file is imported by path (importlib.util.spec_from_file_location) under the module name
`perceptx_robot_<id>_<stem>`, once per process (cached in sys.modules), with studio/ on sys.path so it can
`from perceptx_studio import protocol`. `load_sim` and `sim_status` never import the sim, so Studio can list
robots and switch between them while a sim is still being written. A legacy `module:` (dotted import path,
repo-relative mjcf) is still accepted.
"""
from __future__ import annotations

import copy
import importlib
import importlib.util
import logging
import re
import sys
from pathlib import Path
from types import ModuleType
from typing import Any, Callable, Dict, Optional, Tuple

log = logging.getLogger("studio.sims")

REPO_ROOT = Path(__file__).resolve().parents[3]
STUDIO_DIR = Path(__file__).resolve().parents[2]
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
    # Parsed once per file version: the pure-Python YAML parser takes ~80 ms a manifest, and the UI's first
    # message asks for every robot's twice (that was over a second before the page heard anything).
    st = path.stat()
    key = (str(path), st.st_mtime_ns, st.st_size)
    hit = _MANIFESTS.get(str(path))
    if hit is None or hit[0] != key:
        loader = getattr(yaml, "CSafeLoader", yaml.SafeLoader)
        hit = _MANIFESTS[str(path)] = (key, yaml.load(path.read_text(), Loader=loader) or {})
    return copy.deepcopy(hit[1])


_MANIFESTS: Dict[str, Any] = {}


def _ensure_studio_path() -> None:
    if str(STUDIO_DIR) not in sys.path:
        sys.path.insert(0, str(STUDIO_DIR))


def module_name(robot_id: str, rel: str) -> str:
    stem = re.sub(r"\W", "_", Path(rel).stem)
    rid = re.sub(r"\W", "_", robot_id)
    return f"perceptx_robot_{rid}_{stem}"


def import_package_file(robot_id: str, rel: str, repo_root: Optional[Path] = None) -> ModuleType:
    """Import robots/<id>/<rel> by file path, once per process (sys.modules cache)."""
    root = Path(repo_root or REPO_ROOT)
    path = (root / "robots" / robot_id / rel).resolve()
    name = module_name(robot_id, rel)
    mod = sys.modules.get(name)
    if mod is not None and Path(getattr(mod, "__file__", "") or "").resolve() == path:
        return mod
    if not path.is_file():
        raise SimUnavailable(f"{robot_id}: robots/{robot_id}/{rel} not written yet")
    _ensure_studio_path()
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:  # pragma: no cover
        raise SimUnavailable(f"{robot_id}: cannot import {rel}")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    try:
        spec.loader.exec_module(mod)
    except BaseException:
        sys.modules.pop(name, None)
        raise
    return mod


def sim_spec(robot_id: str, repo_root: Optional[Path] = None) -> Tuple[str, str, Optional[Path], str]:
    """(file-or-module, class, mjcf path or None, kind "file" | "module") from the manifest `sim:` block."""
    root = Path(repo_root or REPO_ROOT)
    m = manifest(robot_id, root)
    sim = m.get("sim") or {}
    cls = sim.get("class")
    mjcf = sim.get("mjcf")
    if sim.get("file") and cls:
        pkg = root / "robots" / robot_id
        return str(sim["file"]), str(cls), (pkg / mjcf) if mjcf else None, "file"
    if sim.get("module") and cls:  # legacy: dotted module, repo-relative mjcf
        return str(sim["module"]), str(cls), (root / mjcf) if mjcf else None, "module"
    raise SimUnavailable(f"robots/{robot_id}/robot.yaml has no sim: file/class")


def sim_status(robot_id: str, repo_root: Optional[Path] = None) -> Tuple[bool, Optional[str]]:
    """Cheap availability check (file existence only, no import of the sim): (available, reason-if-not)."""
    root = Path(repo_root or REPO_ROOT)
    try:
        target, _cls, mjcf, kind = sim_spec(robot_id, root)
    except SimUnavailable as e:
        return False, str(e)
    if kind == "file":
        if not (root / "robots" / robot_id / target).is_file():
            return False, f"robots/{robot_id}/{target} not written yet"
    else:
        try:
            found = importlib.util.find_spec(target) is not None
        except (ImportError, ValueError):
            found = False
        if not found:
            return False, f"{target} not written yet"
    if mjcf is not None and not mjcf.is_file():
        return False, f"{_rel(mjcf, root)} missing"
    if importlib.util.find_spec("mujoco") is None:
        return False, "mujoco not installed"
    return True, None


def load_sim(robot_id: str, repo_root: Optional[Path] = None) -> Callable[[], Any]:
    """Return a factory for the robot's simulator. Never raises; the factory raises SimUnavailable."""

    def factory() -> Any:
        target, cls_name, mjcf, kind = sim_spec(robot_id, repo_root)
        if kind == "file":
            mod = import_package_file(robot_id, target, repo_root)
        else:
            try:
                mod = importlib.import_module(target)
            except ModuleNotFoundError as e:
                if e.name and target.startswith(e.name):
                    raise SimUnavailable(f"{robot_id}: {target} not written yet") from e
                raise
        cls = getattr(mod, cls_name, None)
        if cls is None:
            raise SimUnavailable(f"{robot_id}: {target} has no class {cls_name}")
        if mjcf is not None:
            if not mjcf.is_file():
                raise SimUnavailable(f"{robot_id}: {_rel(mjcf, repo_root)} missing")
            sim = cls(mjcf_path=str(mjcf))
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


def reexport(robot_id: str, rel: str, namespace: Dict[str, Any]) -> ModuleType:
    """For the one-release shims at the old import paths: copy a package module's names into `namespace`."""
    mod = import_package_file(robot_id, rel)
    namespace.update({k: v for k, v in vars(mod).items() if not (k.startswith("__") and k.endswith("__"))})
    return mod


def _rel(p: Path, repo_root: Optional[Path]) -> str:
    try:
        return str(p.relative_to(Path(repo_root or REPO_ROOT)))
    except ValueError:
        return str(p)
