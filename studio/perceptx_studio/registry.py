"""Robot registry: robots/*/robot.yaml manifests + each robot's parameter schema.

Flamy's params are FWP1 ids 1-31 (protocol.PARAMS); every other robot lists its own under `params:`
in its manifest (ids 32-127, PROTOCOL.md "Multi-robot notes")."""
from __future__ import annotations

import logging
from pathlib import Path
from typing import Any, Dict, List, Optional

from . import protocol

log = logging.getLogger("studio.registry")

ASSET_DIRS = ("cad", "meshes", "urdf", "mjcf", "firmware")
RENDER_EXT = (".png", ".jpg", ".jpeg", ".webp", ".svg")
ASSET_PREFIX = "/assets/robots"
ORDER = ("flamy", "rover", "crab")  # preferred switcher order of the bundled robots; any other package follows alphabetically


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
        summary["param_defaults"] = _param_defaults(summary.get("param_defaults"), path.parent)
        summary["assets"] = {d: (path.parent / d).is_dir() and any((path.parent / d).iterdir())
                             for d in ASSET_DIRS}
        rdir = path.parent / "cad" / "renders"
        summary["renders"] = sorted(f"{ASSET_PREFIX}/{summary['id']}/cad/renders/{f.name}"
                                    for f in (rdir.iterdir() if rdir.is_dir() else [])
                                    if f.is_file() and f.suffix.lower() in RENDER_EXT)
        out.append(summary)
    out.sort(key=lambda r: (ORDER.index(r["id"]) if r["id"] in ORDER else len(ORDER), r["id"]))
    return out


def _param_defaults(spec: Any, pkg: Path) -> Dict[str, float]:
    """Manifest `param_defaults:` = {name: value} or a package-relative perceptx-params JSON file: this robot's
    defaults on top of the shared FWP1 table (two robots on one firmware, e.g. Flamy 1 / Flamy 2)."""
    if isinstance(spec, str):
        try:
            import json
            spec = (json.loads((pkg / spec).read_text()) or {}).get("params")
        except (OSError, ValueError) as e:
            log.warning("bad param_defaults file %s: %s", pkg / spec, e)
            return {}
    if not isinstance(spec, dict):
        return {}
    out: Dict[str, float] = {}
    for k, v in spec.items():
        try:
            out[str(k)] = float(v)
        except (TypeError, ValueError):
            log.warning("bad param default %s=%r in %s", k, v, pkg)
    return out


def params_schema(robot: Optional[Dict[str, Any]] = None) -> List[Dict[str, Any]]:
    """Param schema of a robot: its manifest `params:` (ids 32+), else the FWP1 core table protocol.PARAMS
    (ids 1-25, Flamy's firmware table) for a manifest without `params:` (or no robot)."""
    if robot is None or not robot.get("params"):
        own = (robot or {}).get("param_defaults") or {}
        return [{"id": pid, "name": n, "default": min(max(float(own.get(n, d)), lo), hi), "min": lo, "max": hi}
                for pid, (n, d, lo, hi) in sorted(protocol.PARAMS.items())]
    out: List[Dict[str, Any]] = []
    for p in robot.get("params") or []:
        try:
            entry = {"id": int(p["id"]), "name": str(p["name"]), "default": float(p["default"]),
                     "min": float(p["min"]), "max": float(p["max"])}
        except (KeyError, TypeError, ValueError):
            log.warning("bad param entry in %s manifest: %r", robot.get("id"), p)
            continue
        for k in ("unit", "note"):
            if p.get(k) not in (None, ""):
                entry[k] = str(p[k])
        out.append(entry)
    return sorted(out, key=lambda e: e["id"])


def resolve_param(id_or_name: Any, schema: Optional[List[Dict[str, Any]]] = None) -> int:
    """Accept an id (int / numeric str) or a param name; raise KeyError if unknown to the schema."""
    schema = schema if schema is not None else params_schema()
    if isinstance(id_or_name, str) and not id_or_name.isdigit():
        for p in schema:
            if p["name"] == id_or_name:
                return p["id"]
        raise KeyError(id_or_name)
    pid = int(id_or_name)
    if not any(p["id"] == pid for p in schema):
        raise KeyError(pid)
    return pid


def param_name(pid: int, schema: Optional[List[Dict[str, Any]]] = None) -> str:
    for p in schema if schema is not None else params_schema():
        if p["id"] == pid:
            return p["name"]
    return protocol.PARAMS.get(pid, (f"p{pid}",))[0]
