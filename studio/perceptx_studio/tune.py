"""Tune page backend (W4): param snapshots per workspace, diff, export / import, training results.

Snapshots live in the active workspace's `params/` folder, one JSON each:

    {"format": "perceptx-params", "version": 1, "robot": "crab", "name": "soft gait", "t": iso,
     "source": "save" | "param_save" | "import" | "training" | "restore_backup", "params": {name: value}}

Older auto snapshots written by `param_save` (no name/format) are read as source "param_save".
Pure file + dict logic; the server sends the PARAM_SET / PARAM_SAVE frames.
"""
from __future__ import annotations

import math
import os
import re
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from . import registry
from .workspace import Workspace, iso, read_json, write_json

FORMAT = "perceptx-params"
VERSION = 1
MAX_SNAPSHOTS = 500


class TuneError(ValueError):
    pass


def _slug(name: str) -> str:
    s = re.sub(r"[^\w.-]+", "_", name.strip()).strip("._")[:48]
    return s or "snapshot"


def _clean_params(params: Any, schema: List[Dict[str, Any]]) -> Tuple[Dict[str, float], List[str]]:
    """{name|id: value} -> ({name: float} for names in the schema, [skipped keys])."""
    if not isinstance(params, dict):
        raise TuneError("params must be an object {name: value}")
    out: Dict[str, float] = {}
    skipped: List[str] = []
    for k, v in params.items():
        try:
            pid = registry.resolve_param(k, schema)
            val = float(v)
        except (KeyError, ValueError, TypeError):
            skipped.append(str(k))
            continue
        if not math.isfinite(val):
            skipped.append(str(k))
            continue
        out[registry.param_name(pid, schema)] = val
    return out, skipped


def defaults(schema: List[Dict[str, Any]]) -> Dict[str, float]:
    return {str(p["name"]): float(p["default"]) for p in schema if p.get("default") is not None}


def live_params(link_params: Dict[int, float], schema: List[Dict[str, Any]]) -> Dict[str, float]:
    return {registry.param_name(pid, schema): float(v) for pid, v in sorted(link_params.items())}


class TuneStore:
    def __init__(self, ws: Workspace) -> None:
        self.ws = ws
        self.dir = ws.data_dir / "params"

    # ------------------------------------------------------------------ snapshots
    def _files(self) -> List[Path]:
        if not self.dir.is_dir():
            return []
        return sorted((f for f in self.dir.glob("*.json") if f.is_file()), key=lambda f: f.stat().st_mtime_ns,
                      reverse=True)[:MAX_SNAPSHOTS]

    def _read(self, f: Path) -> Optional[Dict[str, Any]]:
        d = read_json(f, None)
        if not isinstance(d, dict) or not isinstance(d.get("params"), dict):
            return None
        return {"id": f.stem, "name": str(d.get("name") or f"PARAM_SAVE {d.get('t', f.stem)}"),
                "t": d.get("t") or iso(f.stat().st_mtime), "source": d.get("source") or "param_save",
                "robot": d.get("robot", self.ws.id), "note": d.get("note"), "params": d["params"]}

    def list(self) -> List[Dict[str, Any]]:
        out = []
        for f in self._files():
            d = self._read(f)
            if d:
                out.append({k: d[k] for k in ("id", "name", "t", "source", "note")} | {"count": len(d["params"])})
        return out

    def get(self, sid: str) -> Dict[str, Any]:
        sid = str(sid)
        if not re.fullmatch(r"[\w.-]+", sid) or sid.startswith("."):
            raise TuneError(f"bad snapshot id {sid!r}")
        d = self._read(self.dir / f"{sid}.json")
        if d is None:
            raise TuneError(f"{self.ws.name} has no snapshot {sid!r}")
        return d

    def save(self, name: str, params: Dict[str, Any], source: str = "save", note: Optional[str] = None) -> Dict[str, Any]:
        clean, _ = _clean_params(params, self.ws.schema)
        if not clean:
            raise TuneError("nothing to save: no params (connect to the robot or the sim first)")
        name = str(name or "").strip() or time.strftime("snapshot %Y-%m-%d %H:%M:%S")
        sid = time.strftime("%Y%m%d-%H%M%S-") + _slug(name)
        n = 1
        while (self.dir / f"{sid}.json").exists():
            n += 1
            sid = f"{sid.rsplit('~', 1)[0]}~{n}"
        data = {"format": FORMAT, "version": VERSION, "robot": self.ws.id, "name": name, "t": iso(),
                "source": source, "params": clean}
        if note:
            data["note"] = str(note)[:500]
        newest = max((f.stat().st_mtime_ns for f in self._files()[:1]), default=0)
        path = self.dir / f"{sid}.json"
        write_json(path, data)
        # The list is newest first by file time. The kernel stamps files with a coarse clock (a few ms), so two saves
        # in a row can get the same time and swap places: make this one strictly newer than everything before it.
        st = path.stat()
        if st.st_mtime_ns <= newest:
            os.utime(path, ns=(st.st_atime_ns, newest + 1))
        return {"id": sid, "name": name, "t": data["t"], "source": source, "note": data.get("note"),
                "count": len(clean)}

    def delete(self, sid: str) -> None:
        self.get(sid)
        (self.dir / f"{sid}.json").unlink(missing_ok=True)

    # ------------------------------------------------------------------ resolve a, b for diff / export
    def find(self, ref: str) -> Dict[str, Any]:
        """A snapshot by id, else by name (newest of that name)."""
        try:
            return self.get(ref)
        except TuneError:
            pass
        for s in self.list():
            if s["name"] == ref:
                return self.get(s["id"])
        raise TuneError(f"{self.ws.name} has no snapshot {ref!r}")

    def resolve(self, ref: Any, live: Dict[str, float]) -> Tuple[str, Dict[str, float]]:
        """'@default' | '@robot' (live) | '@saved' (last PARAM_SAVE snapshot) | snapshot id or name
        -> (label, {name: value}). 'defaults' / 'default' / 'live' are accepted aliases."""
        ref = "@default" if ref in (None, "", "default", "defaults", "@default", "@defaults") else str(ref)
        if ref == "@default":
            return "@default", defaults(self.ws.schema)
        if ref in ("live", "@robot", "@live"):
            if not live:
                raise TuneError("no live params: connect to the robot or the sim first")
            return "@robot", dict(live)
        if ref == "@saved":
            saved = next((s for s in self.list() if s["source"] == "param_save"), None)
            if saved is None:
                raise TuneError("no saved params yet (PARAM_SAVE writes one)")
            snap = self.get(saved["id"])
            return "@saved", _clean_params(snap["params"], self.ws.schema)[0]
        snap = self.find(ref)
        return snap["name"], _clean_params(snap["params"], self.ws.schema)[0]

    def diff(self, a: Dict[str, float], b: Dict[str, float], include_all: bool = False) -> Dict[str, Any]:
        schema = {str(p["name"]): p for p in self.ws.schema}
        groups = {p: g.get("title") for g in (self.ws.ws.get("tune") or {}).get("groups") or [] if isinstance(g, dict)
                  for p in g.get("params") or []}
        rows = []
        names = [n for n in schema if n in a or n in b] + sorted(n for n in set(a) | set(b) if n not in schema)
        for n in names:
            va, vb = a.get(n), b.get(n)
            changed = va is None or vb is None or not math.isclose(va, vb, rel_tol=1e-6, abs_tol=1e-6)
            if not changed and not include_all:
                continue
            p = schema.get(n, {})
            rows.append({"id": p.get("id"), "name": n, "unit": p.get("unit", ""), "group": groups.get(n),
                         "a": va, "b": vb, "delta": (vb - va) if va is not None and vb is not None else None,
                         "changed": changed})
        return {"rows": rows, "changed": sum(r["changed"] for r in rows), "total": len(names)}

    # ------------------------------------------------------------------ export / import
    def export(self, ref: Any, live: Dict[str, float]) -> Dict[str, Any]:
        label, params = self.resolve(ref if ref not in (None, "") else "live", live)
        return {"format": FORMAT, "version": VERSION, "robot": self.ws.id, "name": label, "t": iso(),
                "params": params}

    def import_(self, data: Any, name: Optional[str] = None, force: bool = False) -> Tuple[Dict[str, Any], List[str]]:
        if isinstance(data, str):
            import json
            try:
                data = json.loads(data)
            except ValueError as e:
                raise TuneError(f"not JSON: {e}") from None
        if not isinstance(data, dict):
            raise TuneError("import data must be a JSON object")
        params = data.get("params") if isinstance(data.get("params"), dict) else None
        if params is None:  # a bare {name: value} map is accepted too
            params = {k: v for k, v in data.items() if k not in ("format", "version", "robot", "name", "t")}
        if data.get("format") not in (None, FORMAT):
            raise TuneError(f"unknown format {data.get('format')!r}")
        robot = data.get("robot")
        if robot and robot != self.ws.id and not force:
            raise TuneError(f"these params are for {robot!r}, not {self.ws.id!r} (import with force to use them)")
        clean, skipped = _clean_params(params, self.ws.schema)
        if not clean:
            raise TuneError(f"no {self.ws.name} params in the import" + (f" (unknown: {', '.join(skipped[:8])})"
                                                                         if skipped else ""))
        snap = self.save(name or str(data.get("name") or "imported"), clean, source="import")
        return snap, skipped

    # ------------------------------------------------------------------ training results
    def training_params(self, job_id: Optional[str] = None, file: Optional[str] = None) -> Tuple[str, Dict[str, float], List[str]]:
        """Params of a training history entry (result.params) -> (job label, {name: value}, [skipped keys])."""
        train = (self.ws.data_dir / "train").resolve()
        cands: List[Path] = []
        if file:
            f = Path(str(file)).resolve()
            if f.parent != train:
                raise TuneError("training result file must be in this workspace's train/ folder")
            cands = [f]
        elif job_id:
            cands = [f for f in train.glob("*.json") if f.stem == str(job_id)] or \
                [f for f in train.glob("*.json") if (read_json(f, {}) or {}).get("job_id") == str(job_id)]
        else:
            raise TuneError("apply_result needs job_id or file")
        d = read_json(cands[0], None) if cands else None
        if not isinstance(d, dict):
            raise TuneError(f"no training result {job_id or file!r} for {self.ws.name}")
        result = d.get("result") or {}
        params = result.get("params") if isinstance(result, dict) else None
        if not isinstance(params, dict) or not params:
            raise TuneError(f"training result {d.get('job_id', job_id)!r} ({d.get('kind')}) has no params")
        clean, skipped = _clean_params(params, self.ws.schema)
        if not clean:
            raise TuneError(f"training result has no {self.ws.name} params (only {', '.join(skipped[:8])})")
        return f"{d.get('kind', 'train')} {d.get('job_id', job_id)}", clean, skipped
