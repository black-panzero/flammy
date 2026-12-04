#!/usr/bin/env python3
"""Versioned firmware for the Flamy 3 robots: build + archive, flash an archived version, roll back.

Every build that goes onto a robot is archived once under releases/<version>/<env>/:
  bootloader.bin  partitions.bin  boot_app0.bin  firmware.bin  firmware.elf
  source.patch    uncommitted changes to the shared firmware against the commit in the manifest
  manifest.json   version, env, git commit, dirty files, sha256 of every file, flash offsets, build time
A version that already has an archive is never overwritten: bump FLAMY_FW_VERSION (robots/flamy/firmware/src/
flamy_config.h) first. Flashing always writes the archived files, so what is on the robot is what is archived.

  python3 release.py build  [--env flamy_shell_esp32dev]               build and archive the current version
  python3 release.py flash  <version> [--env ...] [--port /dev/ttyUSB0]  write an archived version (app only;
                                                                         saved settings in NVS are kept)
  python3 release.py list                                               archived versions
  python3 release.py restore-full <backup.bin> [--port ...]             write a full 4 MB flash backup back
                                                                         (bootloader, app AND saved settings)
Rollback = `flash <older version>`.
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
FW = REPO / "robots" / "flamy" / "firmware"
RELEASES = HERE / "releases"
PIO_HOME = Path.home() / ".platformio"
ESPTOOL = PIO_HOME / "packages" / "tool-esptool" / "esptool"
BOOT_APP0 = PIO_HOME / "packages" / "framework-arduinoespressif32" / "tools" / "partitions" / "boot_app0.bin"
DEFAULT_ENV = "flamy_shell_esp32dev"
# ESP32 (classic) layout; the S3 bootloader sits at 0x0
OFFSETS = {"esp32": {"bootloader.bin": 0x1000, "partitions.bin": 0x8000, "boot_app0.bin": 0xE000, "firmware.bin": 0x10000},
           "esp32s3": {"bootloader.bin": 0x0, "partitions.bin": 0x8000, "boot_app0.bin": 0xE000, "firmware.bin": 0x10000}}
CHIP = {"flamy_shell_esp32dev": "esp32", "flamy_shell_esp32dev_pwm500": "esp32", "flamy_shell_esp32s3": "esp32s3"}


def version() -> str:
    m = re.search(r'#define FLAMY_FW_VERSION "([^"]+)"', (FW / "src" / "flamy_config.h").read_text())
    if not m:
        sys.exit("FLAMY_FW_VERSION not found in flamy_config.h")
    return m.group(1)


def sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def git(*a: str) -> str:
    return subprocess.run(["git", *a], cwd=REPO, capture_output=True, text=True).stdout


def pio() -> str:
    for c in (shutil.which("pio"), str(Path.home() / ".local" / "bin" / "pio")):
        if c and Path(c).exists():
            return c
    sys.exit("pio not found")


def build(env: str) -> None:
    ver = version()
    out = RELEASES / ver / env
    if (out / "manifest.json").exists():
        sys.exit(f"{ver} / {env} is already archived ({out}). Bump FLAMY_FW_VERSION for a new build.")
    subprocess.run([pio(), "run", "-e", env], cwd=HERE, check=True)
    b = HERE / ".pio" / "build" / env
    out.mkdir(parents=True, exist_ok=True)
    files = {n: b / n for n in ("bootloader.bin", "partitions.bin", "firmware.bin", "firmware.elf")}
    files["boot_app0.bin"] = BOOT_APP0
    for n, src in files.items():
        shutil.copy2(src, out / n)
    paths = ["robots/flamy/firmware", "robots/flamy_shell/firmware/platformio.ini"]
    (out / "source.patch").write_text(git("diff", "HEAD", "--", *paths))
    chip = CHIP.get(env, "esp32")
    manifest = {
        "version": ver, "env": env, "chip": chip,
        "built": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "git_commit": git("rev-parse", "HEAD").strip(),
        "git_dirty_files": [l[3:] for l in git("status", "--porcelain", "--", *paths).splitlines()],
        "source_patch": "source.patch: apply on git_commit to get the exact sources",
        "flash_offsets": {k: hex(v) for k, v in OFFSETS[chip].items()},
        "sha256": {n: sha(out / n) for n in sorted(files) + ["source.patch"]},
        "flashed": [],
    }
    (out / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"archived {ver} / {env} -> {out}")


def esptool(port: str, chip: str, *a: str) -> None:
    cmd = [str(ESPTOOL), "--chip", chip, "--port", port, "--baud", "115200", *a]
    print(" ".join(cmd))
    subprocess.run(cmd, check=True)


def flash(ver: str, env: str, port: str) -> None:
    out = RELEASES / ver / env
    mf = out / "manifest.json"
    if not mf.exists():
        sys.exit(f"no archive for {ver} / {env}; `release.py list`")
    m = json.loads(mf.read_text())
    for n in m["flash_offsets"]:          # the files written (firmware.elf is kept on the build PC, not in git)
        if not (out / n).is_file() or sha(out / n) != m["sha256"][n]:
            sys.exit(f"{n} does not match its manifest checksum: archive damaged, not flashing")
    pairs = []
    for n, off in m["flash_offsets"].items():
        pairs += [off, str(out / n)]
    esptool(port, m["chip"], "write-flash", "-z", *pairs)
    m["flashed"].append({"at": dt.datetime.now().astimezone().isoformat(timespec="seconds"), "port": port})
    mf.write_text(json.dumps(m, indent=2) + "\n")
    (RELEASES / "FLASHED.log").open("a").write(f"{m['flashed'][-1]['at']}  {ver}  {env}  {port}\n")
    print(f"flashed {ver} / {env} on {port}")


def restore_full(backup: str, port: str, chip: str) -> None:
    esptool(port, chip, "write-flash", "-z", "0x0", backup)
    (RELEASES / "FLASHED.log").open("a").write(
        f"{dt.datetime.now().astimezone().isoformat(timespec='seconds')}  full-backup {backup}  {port}\n")


def list_() -> None:
    for mf in sorted(RELEASES.glob("*/*/manifest.json")):
        m = json.loads(mf.read_text())
        last = m["flashed"][-1]["at"] if m["flashed"] else "never flashed"
        print(f"{m['version']:<10} {m['env']:<24} built {m['built']}  commit {m['git_commit'][:8]}"
              f"{' +patch' if m['git_dirty_files'] else ''}  last flashed: {last}")
    for b in sorted((RELEASES / "backups").glob("*.bin")):
        print(f"full flash backup: {b}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=["build", "flash", "list", "restore-full"])
    ap.add_argument("arg", nargs="?")
    ap.add_argument("--env", default=DEFAULT_ENV)
    ap.add_argument("--port", default="/dev/ttyUSB0")
    a = ap.parse_args()
    if a.cmd == "build":
        build(a.env)
    elif a.cmd == "flash":
        flash(a.arg or version(), a.env, a.port)
    elif a.cmd == "restore-full":
        restore_full(a.arg, a.port, CHIP.get(a.env, "esp32"))
    else:
        list_()


if __name__ == "__main__":
    main()
