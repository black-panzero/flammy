"""Robot workspaces (protocol/WORKSPACE_CONTRACT.md, docs/WORKSPACES.md).

One `Workspace` per robot package `robots/<id>/`. It reads the manifest (`robot.yaml`, its `workspace:`
block) and the package files, and owns that robot's data dir:

    studio/data/workspaces/<id>/{recordings/, train/, params/, missions/, setup.json, link.json, session.json}
    studio/data/shared/{places.json, datasets/, phone/}

Everything here is cheap and side-effect free except the small JSON writes (setup, link, session, missions).
Training jobs (`training/jobs.py`) are imported lazily, only to *describe* them; they run in train_worker.
No robot names in this module: a new robots/<id>/ folder with a robot.yaml becomes a workspace by itself.
"""
from __future__ import annotations

import json
import logging
import os
import re
import shutil
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

from . import registry
from . import setup as setup_mod

log = logging.getLogger("studio.workspace")

PAGES = ["overview", "live", "setup", "firmware", "tune", "train", "arena", "missions", "hardware", "logs"]
DATA_SUBDIRS = ("recordings", "train", "params", "missions")
HISTORY_N = 20
URL_PREFIX = "/robots"
RENDER_EXT = (".png", ".jpg", ".jpeg", ".webp", ".svg")
# the only package folders served over HTTP, and the file types allowed in each (http_static uses this)
SERVED = {
    "ui": (".js", ".mjs", ".css", ".svg", ".json"),
    "docs": (".md",) + RENDER_EXT,
    "cad/renders": RENDER_EXT,
    "urdf": (".urdf",),
    "meshes": (".stl",),
    "cad": (".step", ".stp", ".fcstd"),          # the whole robot (files directly in cad/, no subfolders)
    "cad/parts": (".stl", ".step", ".stp"),      # one file per part
}
CAD_ASSEMBLY_EXT = (".step", ".stp", ".fcstd")
CAD_PART_EXT = (".stl", ".step", ".stp")
CAD_ZIP_EXT = (".step", ".stp", ".stl")          # what "download all" packs
LEGACY_ROBOT = "flamy"   # pre-workspace studio/data/{recordings,train} belonged to the only robot of v0.1


def iso(t: Optional[float] = None) -> str:
    return time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(time.time() if t is None else t))


def read_json(path: Path, default: Any) -> Any:
    try:
        return json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return default


def write_json(path: Path, data: Any) -> None:
    path = Path(path)
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_name(path.name + ".tmp")
        tmp.write_text(json.dumps(data, indent=2, default=str))
        os.replace(tmp, path)
    except OSError as e:
        log.error("could not write %s: %s", path, e)


def pio_available() -> bool:
    return (Path.home() / ".local" / "bin" / "pio").is_file() or shutil.which("pio") is not None


def platformio_envs(ini: Path, include_native: bool = False) -> List[str]:
    try:
        text = Path(ini).read_text()
    except OSError:
        return []
    # flashable board envs only: `native` is the host unit-test env (run via the Test action)
    return [e for e in re.findall(r"^\s*\[env:([^\]\s]+)\]", text, flags=re.M) if include_native or e != "native"]


def data_layout(data_root: Path) -> Tuple[Path, Path]:
    """(workspaces dir, shared dir) under the Studio data root."""
    return Path(data_root) / "workspaces", Path(data_root) / "shared"


def migrate_legacy(data_root: Path, legacy_robot: str = LEGACY_ROBOT) -> List[str]:
    """One-time move of the v0.1 layout (data/{recordings,train,places.json}) into the workspace layout.
    Never overwrites: files already present at the destination are left where they are. Returns what moved."""
    data_root = Path(data_root)
    ws_dir, shared = data_layout(data_root)
    moved: List[str] = []
    moves = [(data_root / "recordings", ws_dir / legacy_robot / "recordings"),
             (data_root / "train", ws_dir / legacy_robot / "train"),
             (data_root / "places.json", shared / "places.json")]
    for src, dst in moves:
        if not src.exists():
            continue
        try:
            if src.is_dir():
                dst.mkdir(parents=True, exist_ok=True)
                for f in sorted(src.iterdir()):
                    if not (dst / f.name).exists():
                        shutil.move(str(f), str(dst / f.name))
                        moved.append(f"{src.name}/{f.name}")
                if not any(src.iterdir()):
                    src.rmdir()
            elif not dst.exists():
                dst.parent.mkdir(parents=True, exist_ok=True)
                shutil.move(str(src), str(dst))
                moved.append(src.name)
        except OSError as e:
            log.error("data migration %s -> %s failed: %s", src, dst, e)
    if moved:
        log.info("migrated %d legacy data item(s) into %s", len(moved), ws_dir)
    return moved


class Workspace:
    """A robot package + its per-robot Studio state."""

    def __init__(self, manifest: Dict[str, Any], repo_root: Path, data_root: Path) -> None:
        self.manifest = manifest
        self.id = str(manifest["id"])
        self.name = str(manifest.get("name", self.id))
        self.repo_root = Path(repo_root)
        self.pkg_dir = self.repo_root / "robots" / self.id
        self.data_dir = data_layout(data_root)[0] / self.id
        self.schema = registry.params_schema(manifest)
        self._jobs: Optional[Dict[str, Any]] = None
        self._jobs_error: Optional[str] = None
        self.check_status: Dict[str, Dict[str, Any]] = {}   # step id -> {status, error}; set by the server

    # ------------------------------------------------------------------ basics
    @property
    def ws(self) -> Dict[str, Any]:
        return self.manifest.get("workspace") or {}

    @property
    def glyph(self) -> str:
        return str(self.ws.get("accent_glyph") or self.manifest.get("kind") or self.id)

    def ensure_dirs(self) -> None:
        for d in DATA_SUBDIRS:
            (self.data_dir / d).mkdir(parents=True, exist_ok=True)

    def path(self, name: str) -> Path:
        return self.data_dir / name

    def url(self, rel: str) -> str:
        return f"{URL_PREFIX}/{self.id}/{rel}"

    # ------------------------------------------------------------------ setup checklist
    def skills(self) -> Dict[str, Dict[str, Any]]:
        """Manifest `skills:` (setup / maintenance skills, SKILL ids 64-127)."""
        return setup_mod.skill_specs(self.manifest)

    def moves(self) -> Dict[str, Dict[str, Any]]:
        """Manifest `moves:` (expressive moves / emotes, SKILL ids 32-63; PROTOCOL.md "Crab moves")."""
        return move_specs(self.manifest)

    def _setup_file(self) -> Dict[str, Any]:
        st = read_json(self.path("setup.json"), {})
        return st if isinstance(st, dict) else {}

    def _write_setup_file(self, d: Dict[str, Any]) -> None:
        d.update(robot=self.id, updated=iso())
        write_json(self.path("setup.json"), d)

    def _setup_state(self) -> Dict[str, Any]:
        st = self._setup_file().get("steps", {})
        return st if isinstance(st, dict) else {}

    def check_names(self) -> set:
        return setup_mod.allowed_names(self.skills(), [p["name"] for p in self.schema])

    def setup_checks(self) -> Dict[str, str]:
        """step id -> check expression, for the steps that have one."""
        return {str(s.get("id") or f"step{i}"): str(s["check"]) for i, s in enumerate(self.ws.get("setup") or [])
                if isinstance(s, dict) and s.get("check")}

    def setup_steps(self) -> List[Dict[str, Any]]:
        done = self._setup_state()
        skills = self.skills()
        out = []
        for i, s in enumerate(self.ws.get("setup") or []):
            if not isinstance(s, dict):
                continue
            sid = str(s.get("id") or f"step{i}")
            doc = s.get("doc")
            rec = done.get(sid) or {}
            action = s.get("action")
            step = {"id": sid, "title": str(s.get("title", sid)),
                    "doc_url": self.url(str(doc)) if doc else None,
                    "action": action, "done": bool(rec.get("done")), "done_at": rec.get("done_at"),
                    "auto": bool(rec.get("auto")) and bool(rec.get("done"))}
            if isinstance(action, str) and action.startswith("skill."):
                sk = skills.get(action.split(".", 1)[1])
                step["skill"] = {k: sk[k] for k in ("name", "id", "title", "description", "needs")} if sk else None
            if s.get("check"):
                cs = self.check_status.get(sid) or {}
                step["check"] = str(s["check"])
                step["check_status"] = cs.get("status", "unknown")
                if cs.get("error"):
                    step["check_error"] = cs["error"]
            out.append(step)
        return out

    def setup_progress(self, steps: Optional[List[Dict[str, Any]]] = None) -> float:
        steps = self.setup_steps() if steps is None else steps
        return round(sum(s["done"] for s in steps) / len(steps), 4) if steps else 0.0

    def setup(self) -> Dict[str, Any]:
        steps = self.setup_steps()
        return {"steps": steps, "progress": self.setup_progress(steps)}

    def setup_message(self) -> Dict[str, Any]:
        return {"type": "setup", "robot": self.id, **self.setup()}

    def set_setup(self, step: str, done: bool, auto: bool = False) -> Dict[str, Any]:
        ids = [s["id"] for s in self.setup_steps()]
        if step not in ids:
            raise KeyError(f"{self.name} has no setup step {step!r}")
        d = self._setup_file()
        state = d.get("steps") if isinstance(d.get("steps"), dict) else {}
        state[step] = {"done": bool(done), "done_at": iso() if done else None, **({"auto": True} if auto and done else {})}
        d["steps"] = state
        self._write_setup_file(d)
        return self.setup_message()

    def skill_results(self) -> Dict[str, Dict[str, Any]]:
        r = self._setup_file().get("skills", {})
        return r if isinstance(r, dict) else {}

    def save_skill_result(self, name: str, result: Dict[str, Any]) -> None:
        d = self._setup_file()
        res = d.get("skills") if isinstance(d.get("skills"), dict) else {}
        res[name] = {k: v for k, v in result.items() if k != "items"} | {"items": (result.get("items") or [])[:64]}
        d["skills"] = res
        self._write_setup_file(d)

    # ------------------------------------------------------------------ link + session
    def link_settings(self) -> Dict[str, Any]:
        d = read_json(self.path("link.json"), {})
        return d if isinstance(d, dict) else {}

    def save_link(self, target: str, addr: Optional[str]) -> None:
        d = self.link_settings()
        d.update({"target": target, "updated": iso()})
        if target == "real" and addr:
            d["last_addr"] = addr
        write_json(self.path("link.json"), d)

    def last_addr(self) -> Optional[str]:
        return self.link_settings().get("last_addr")

    def save_wifi(self, ip: Optional[str], ssid: Optional[str]) -> None:
        """The network the robot joined (from its "Wi-Fi status" log); ip None = it forgot it."""
        d = self.link_settings()
        if (d.get("wifi_addr"), d.get("wifi_ssid")) == (ip, ssid):
            return
        d.update({"wifi_addr": ip, "wifi_ssid": ssid, "updated": iso()})
        write_json(self.path("link.json"), d)

    def session(self) -> Dict[str, Any]:
        d = read_json(self.path("session.json"), {})
        return d if isinstance(d, dict) else {}

    def touch_session(self, activated: bool = False, **extra: Any) -> None:
        d = self.session()
        now = time.time()
        d["last_session"] = iso(now)
        if activated:
            d["activated_at"] = iso(now)
            d["activated_t"] = now
        d.update(extra)
        write_json(self.path("session.json"), d)

    # ------------------------------------------------------------------ firmware
    def firmware(self) -> Dict[str, Any]:
        fw = self.ws.get("firmware") or {}
        project = self.pkg_dir / str(fw.get("project", "firmware"))
        ini = project / "platformio.ini"
        exists = ini.is_file()
        envs = platformio_envs(ini) if exists else []
        only = [str(e) for e in fw.get("only_envs") or []]
        if envs and only:     # this robot's builds out of a project that also holds another robot's (Flamy 2 / Flamy 1)
            envs = [e for e in envs if e in only] or envs
        envs = envs or [str(e) for e in fw.get("envs") or []]
        default = fw.get("default_env")
        default = default if default in envs else (envs[0] if envs else None)
        return {"project_exists": exists, "envs": envs, "default_env": default,
                "monitor_baud": int(fw.get("monitor_baud", 115200)), "status": "ready" if exists else "planned",
                "pins": (self.manifest.get("firmware") or {}).get("boards") or {}, "pio_available": pio_available()}

    def firmware_message(self) -> Dict[str, Any]:
        f = self.firmware()
        return {"type": "firmware", "robot": self.id, **{k: f[k] for k in
                ("project_exists", "envs", "default_env", "pio_available", "status", "monitor_baud")}}

    # ------------------------------------------------------------------ training jobs
    def jobs_file(self) -> Optional[Path]:
        rel = (self.ws.get("training") or {}).get("module", "training/jobs.py")
        f = self.pkg_dir / str(rel)
        return f if f.is_file() else None

    def jobs(self) -> Dict[str, Any]:
        """The package's JOBS registry, imported once (describe only, never run here). {} if none/broken."""
        if self._jobs is not None:
            return self._jobs
        f = self.jobs_file()
        if f is None:
            self._jobs, self._jobs_error = {}, None
            return self._jobs
        try:
            from .sims import import_package_file
            mod = import_package_file(self.id, str(f.relative_to(self.pkg_dir)), self.repo_root)
            jobs = getattr(mod, "JOBS", None)
            if not isinstance(jobs, dict):
                raise TypeError("jobs.py has no JOBS dict")
            self._jobs, self._jobs_error = jobs, None
        except Exception as e:  # a broken jobs.py must not take Studio down
            log.warning("%s: training/jobs.py failed to import: %s", self.id, e)
            self._jobs, self._jobs_error = {}, f"{type(e).__name__}: {e}"
        return self._jobs

    def job_list(self) -> List[Dict[str, Any]]:
        out = []
        for kind, j in self.jobs().items():
            if not isinstance(j, dict):
                continue
            entry = {"kind": str(kind), "title": str(j.get("title", kind)),
                     "description": str(j.get("description", "")), "config": registry._jsonable(j.get("config") or {})}
            if j.get("options"):
                entry["options"] = registry._jsonable(j["options"])
            out.append(entry)
        return out

    def training_history(self, n: int = HISTORY_N) -> List[Dict[str, Any]]:
        files = sorted((self.data_dir / "train").glob("*.json"), key=lambda p: p.stat().st_mtime)[-n:]
        out = []
        for f in reversed(files):
            d = read_json(f, None)
            if not isinstance(d, dict):
                continue
            out.append({"job_id": d.get("job_id", f.stem), "kind": d.get("kind"), "status": d.get("status", "done"),
                        "finished_at": d.get("finished_at") or iso(f.stat().st_mtime),
                        "metrics": d.get("metrics") or {}, "summary": _summary(d.get("result") or {}),
                        "params": _params_of(d.get("result")), "file": str(f)})
        return out

    def training(self) -> Dict[str, Any]:
        jobs = self.job_list()
        out: Dict[str, Any] = {"jobs": jobs, "history": self.training_history()}
        if self._jobs_error:
            out["error"] = self._jobs_error
        return out

    # ------------------------------------------------------------------ missions
    def save_mission(self, msg: Dict[str, Any]) -> None:
        mid = re.sub(r"[^\w.-]", "_", str(msg.get("id", "mission")))
        write_json(self.data_dir / "missions" / f"{mid}.json", {**msg, "robot": self.id, "finished_at": iso()})

    def mission_history(self, n: int = HISTORY_N) -> List[Dict[str, Any]]:
        files = sorted((self.data_dir / "missions").glob("*.json"), key=lambda p: p.stat().st_mtime)[-n:]
        return [d for d in (read_json(f, None) for f in files) if isinstance(d, dict)]

    # ------------------------------------------------------------------ hardware (renders, docs)
    def renders(self) -> List[str]:
        d = self.pkg_dir / "cad" / "renders"
        if not d.is_dir():
            return []
        return [self.url(f"cad/renders/{f.name}") for f in sorted(d.iterdir())
                if f.is_file() and f.suffix.lower() in RENDER_EXT]

    def render_url(self) -> Optional[str]:
        r = self.renders()
        return next((u for u in r if "front34" in u), r[0] if r else None)

    def docs(self) -> List[Dict[str, Any]]:
        d = self.pkg_dir / "docs"
        out = []
        for f in sorted(d.glob("*.md")) if d.is_dir() else []:
            title = f.stem.replace("_", " ").title()
            try:
                for line in f.read_text(errors="replace").splitlines()[:20]:
                    if line.startswith("# "):
                        title = line[2:].strip()
                        break
            except OSError:
                pass
            out.append({"title": title, "url": self.url(f"docs/{f.name}"), "file": f.name})
        return out

    def cad_files(self) -> List[Path]:
        """Every file "download all" packs: cad/*.step, cad/parts/*.{stl,step}; for a robot without cad/parts,
        its link meshes (meshes/*.stl) stand in as the individual files."""
        cad, out = self.pkg_dir / "cad", []
        if cad.is_dir():
            out += [f for f in sorted(cad.iterdir()) if f.is_file() and f.suffix.lower() in CAD_ZIP_EXT]
        parts = cad / "parts"
        src = parts if parts.is_dir() and any(parts.iterdir()) else self.pkg_dir / "meshes"
        if src.is_dir():
            out += [f for f in sorted(src.iterdir()) if f.is_file() and f.suffix.lower() in CAD_ZIP_EXT]
        return out

    def cad(self) -> Dict[str, Any]:
        """Hardware page "CAD files": the whole robot (STEP / FreeCAD), the disassembled (exploded) views, and one
        row per part with its STL and STEP."""
        cad = self.pkg_dir / "cad"
        entry = lambda f, rel: {"name": f.name, "url": self.url(rel), "bytes": f.stat().st_size,  # noqa: E731
                                "format": {".fcstd": "FreeCAD", ".stp": "STEP"}.get(f.suffix.lower(), f.suffix[1:].upper())}
        assembly = [entry(f, f"cad/{f.name}") for f in sorted(cad.iterdir())
                    if f.is_file() and f.suffix.lower() in CAD_ASSEMBLY_EXT] if cad.is_dir() else []
        parts_dir = cad / "parts"
        own = parts_dir.is_dir() and any(parts_dir.iterdir())
        src, rel = (parts_dir, "cad/parts") if own else (self.pkg_dir / "meshes", "meshes")
        parts: Dict[str, Dict[str, Any]] = {}
        for f in sorted(src.iterdir()) if src.is_dir() else []:
            if f.is_file() and f.suffix.lower() in CAD_PART_EXT:
                row = parts.setdefault(f.stem, {"name": f.stem, "files": []})
                row["files"].append(entry(f, f"{rel}/{f.name}"))
        files = self.cad_files()
        return {"assembly": assembly, "parts": list(parts.values()), "parts_kind": ("parts" if (parts_dir / "parts.json").is_file() else "printed parts") if own else "link meshes",
                "exploded": [u for u in self.renders() if "explod" in u.lower()],
                "zip_url": self.url("cad.zip") if files else None, "zip_name": f"{self.id}_cad.zip",
                "zip_files": len(files), "zip_bytes": sum(f.stat().st_size for f in files)}

    def urdf_url(self) -> Optional[str]:
        """The flat URDF the Overview's CAD view loads: urdf/<id>.urdf, else the only *.urdf in urdf/."""
        d = self.pkg_dir / "urdf"
        if not d.is_dir():
            return None
        own = d / f"{self.id}.urdf"
        found = [own] if own.is_file() else sorted(f for f in d.glob("*.urdf") if f.is_file())
        return self.url(f"urdf/{found[0].name}") if found else None

    def instrument_url(self) -> Optional[str]:
        rel = (self.ws.get("live") or {}).get("instrument")
        return self.url(str(rel)) if rel and (self.pkg_dir / str(rel)).is_file() else None

    # ------------------------------------------------------------------ card + descriptor
    def card(self, status: str, sim: Tuple[bool, Optional[str]]) -> Dict[str, Any]:
        return {"id": self.id, "name": self.name, "kind": self.manifest.get("kind"), "glyph": self.glyph,
                "render_url": self.render_url(), "status": status, "sim_available": bool(sim[0]),
                "setup_progress": self.setup_progress(), "last_session": self.session().get("last_session"),
                "firmware_status": self.firmware()["status"]}

    def face(self) -> Dict[str, Any]:
        """Manifest `workspace.face`: how the robot carries the phone it wears as a face (Live page, Face tab)."""
        f = self.ws.get("face") or {}
        orient = str(f.get("orientation", "landscape")).lower()
        return {"orientation": orient if orient in ("portrait", "landscape") else "landscape"}

    def descriptor(self, status: str, sim: Tuple[bool, Optional[str]]) -> Dict[str, Any]:
        m = self.manifest
        drive = m.get("drive") or {}
        wsim = self.ws.get("sim") or {}
        missions = self.ws.get("missions") or {}
        live = self.ws.get("live") or {}
        return {
            "type": "workspace",
            "id": self.id, "name": self.name, "kind": m.get("kind"), "glyph": self.glyph,
            "version": m.get("version"), "status": status, "capabilities": list(m.get("capabilities") or []),
            "drive": drive, "holonomic": drive.get("interface") == "holonomic",
            "joints": [str(j) for j in m.get("joints") or []], "physical": m.get("physical") or {},
            "mass_properties": m.get("mass_properties") or {}, "components": m.get("components") or {},
            "params_schema": self.schema,
            "tune_groups": [{"title": str(g.get("title", "")), "params": [str(p) for p in g.get("params") or []]}
                            for g in (self.ws.get("tune") or {}).get("groups") or [] if isinstance(g, dict)],
            "tune_charts": [{"title": str(c.get("title", "")), "unit": str(c.get("unit", "")),
                             "series": [str(x) for x in c.get("series") or []]}
                            for c in (self.ws.get("tune") or {}).get("charts") or [] if isinstance(c, dict)],
            "skills": [{k: v for k, v in sk.items()} for sk in self.skills().values()],
            "moves": list(self.moves().values()),
            "pages": list(PAGES),
            "live": {"instrument_url": self.instrument_url(), "controls": list(live.get("controls") or [])},
            "face": self.face(),
            "setup": self.setup(),
            "firmware": self.firmware(),
            "training": self.training(),
            "sim": {"available": bool(sim[0]), "error": sim[1], "scenarios": list(wsim.get("scenarios") or []),
                    "terrains": list(wsim.get("terrains") or [])},
            "missions": {"skills": list(missions.get("skills") or []), "history": self.mission_history()},
            "hardware": {"renders": self.renders(), "docs": self.docs(), "bom": m.get("components") or {}, "cad": self.cad(),
                         "urdf_url": self.urdf_url()},
            "link": {k: self.link_settings().get(k) for k in ("last_addr", "wifi_addr", "wifi_ssid")},
            "data_dir": str(self.data_dir),
        }


def _summary(result: Dict[str, Any]) -> Dict[str, Any]:
    """Small scalar view of a job result for the history list."""
    out = {}
    for k, v in result.items():
        if isinstance(v, (int, float, bool, str)) and not (isinstance(v, str) and len(v) > 120):
            out[k] = v
        elif k == "params" and isinstance(v, dict) and len(v) <= 16:
            out[k] = v
    return out


def _params_of(result: Any) -> Optional[Dict[str, Any]]:
    """result.params as {name: number} (what Tune's "Apply training result" applies), else None."""
    p = result.get("params") if isinstance(result, dict) else None
    if not isinstance(p, dict):
        return None
    out = {str(k): v for k, v in p.items() if isinstance(v, (int, float)) and not isinstance(v, bool)}
    return out or None


def discover(repo_root: Path, data_root: Path) -> Dict[str, Workspace]:
    """Every robots/<id>/robot.yaml as a Workspace, in switcher order."""
    return {r["id"]: Workspace(r, repo_root, data_root) for r in registry.load_robots(Path(repo_root) / "robots")}


MOVE_IDS = range(32, 64)
FACES = ("neutral", "happy", "curious", "focused", "surprised", "sleepy", "sad", "love", "dizzy", "listening", "thinking")


def move_specs(manifest: Dict[str, Any]) -> Dict[str, Dict[str, Any]]:
    """Manifest `moves:` -> {name: {name, id, title, face, duration_s, description, arg?}} in id order
    (rows with a bad id or outside 32-63 are skipped; an unknown face becomes "neutral")."""
    rows = []
    for name, s in (manifest.get("moves") or {}).items():
        if not isinstance(s, dict):
            continue
        try:
            mid = int(s["id"])
        except (KeyError, TypeError, ValueError):
            continue
        if mid not in MOVE_IDS:
            continue
        face = str(s.get("face", "neutral"))
        row = {"name": str(name), "id": mid, "title": str(s.get("title") or str(name).replace("_", " ").capitalize()),
               "face": face if face in FACES else "neutral", "duration_s": float(s.get("duration_s") or 0.0),
               "description": str(s.get("description", ""))}
        if s.get("arg"):
            row["arg"] = str(s["arg"])
        rows.append(row)
    return {r["name"]: r for r in sorted(rows, key=lambda r: r["id"])}
