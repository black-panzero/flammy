#!/usr/bin/env python3
"""Check every robot's robot.yaml `workspace.firmware.envs` (and firmware.boards.*.pio_env)
against the [env:*] sections of its platformio.ini. Host-test envs (native) are excluded.

Usage: check_envs.py [--strict]  (exit 1 on a mismatch; a robot without a firmware
project yet is reported as "missing" and only fails with --strict). Stdlib only."""
import os
import re
import sys

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
HOST_ENVS = {"native"}


def yaml_envs(text):
    m = re.search(r"^\s*firmware:\s*\{[^}\n]*envs:\s*\[([^\]]*)\]", text, re.M)
    envs = [e.strip() for e in m.group(1).split(",") if e.strip()] if m else None
    proj = re.search(r"^\s*firmware:\s*\{[^}\n]*project:\s*([\w./-]+)", text, re.M)
    boards = re.findall(r"pio_env:\s*([\w-]+)", text)
    return envs, (proj.group(1) if proj else "firmware"), boards


def ini_envs(path):
    with open(path) as fh:
        return [m.group(1) for m in re.finditer(r"^\[env:([^\]]+)\]", fh.read(), re.M)]


def main():
    strict = "--strict" in sys.argv
    bad = False
    robots_dir = os.path.join(ROOT, "robots")
    for rid in sorted(os.listdir(robots_dir)):
        y = os.path.join(robots_dir, rid, "robot.yaml")
        if not os.path.isfile(y):
            continue
        with open(y) as fh:
            envs, proj, boards = yaml_envs(fh.read())
        if envs is None:
            print(f"{rid}: no workspace.firmware.envs")
            continue
        ini = os.path.join(robots_dir, rid, proj, "platformio.ini")
        if not os.path.isfile(ini):
            print(f"{rid}: missing {os.path.relpath(ini, ROOT)} (yaml envs {envs})")
            bad |= strict
            continue
        have = [e for e in ini_envs(ini) if e not in HOST_ENVS]
        problems = []
        if set(envs) != set(have):
            problems.append(f"yaml envs {envs} != platformio.ini envs {have}")
        missing_boards = [b for b in boards if b not in have]
        if missing_boards:
            problems.append(f"firmware.boards pio_env not in platformio.ini: {missing_boards}")
        if problems:
            bad = True
            print(f"{rid}: MISMATCH: " + "; ".join(problems))
        else:
            print(f"{rid}: OK {have}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
