"""Robot registry: robots/*/robot.yaml manifests + the FWP1 parameter schema."""
from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Dict, List

from . import protocol

log = logging.getLogger("studio.registry")

ASSET_DIRS = ("cad", "meshes", "urdf", "mjcf", "firmware")


def _jsonable(x: Any) -> Any:
    if isinstance(x, dict):
        return {str(k): _jsonable(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [_jsonable(v) for v in x]
    if isinstance(x, (str, int, float, bool)) or x is None:
        return x
    return str(x)


def load_robots(robots_dir: Path) -> List[Dict[str, Any]]:
    """Return one summary per robots/<id>/robot.yaml (the whole manifest + path + present assets)."""
    try:
        import yaml  # type: ignore
    except ImportError:  # pragma: no cover
        log.warning("PyYAML not available; robot registry empty")
        return []
    out: List[Dict[str, Any]] = []
    for path in sorted(Path(robots_dir).glob("*/robot.yaml")):
        try:
            data = yaml.safe_load(path.read_text()) or {}
        except Exception as e:
            log.warning("bad manifest %s: %s", path, e)
            continue
        summary = _jsonable(data)
        summary.setdefault("id", path.parent.name)
        summary.setdefault("name", summary["id"])
        summary["path"] = str(path.relative_to(Path(robots_dir).parent))
        summary["assets"] = {d: (path.parent / d).is_dir() and any((path.parent / d).iterdir())
                             for d in ASSET_DIRS}
        out.append(summary)
    return out


def params_schema() -> List[Dict[str, Any]]:
    return [{"id": pid, "name": n, "default": d, "min": lo, "max": hi}
            for pid, (n, d, lo, hi) in sorted(protocol.PARAMS.items())]


def resolve_param(id_or_name: Any) -> int:
    """Accept an id (int / numeric str) or a param name; raise KeyError if unknown."""
    if isinstance(id_or_name, str) and not id_or_name.isdigit():
        return protocol.PARAM_IDS[id_or_name]
    pid = int(id_or_name)
    if pid not in protocol.PARAMS:
        raise KeyError(pid)
    return pid
