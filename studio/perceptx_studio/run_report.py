"""Run report: one recorded run (recorder.py .jsonl) -> a plain-text diagnosis, a CSV and a plot, next to it.

    python3 -m perceptx_studio.run_report                      # the newest recording of the last workspace
    python3 -m perceptx_studio.run_report <file.jsonl> [...]   # specific runs

Studio writes one automatically when an armed run ends (server._auto_record). The checks are the ones that
explain most first-balance failures:

- runaway: balancing, the wheels ramp to max speed while the pitch barely moves. The balance loop sets wheel
  ACCELERATION, so if the body does not respond to the wheels (IMU not on the robot, robot held in the hand or
  on a stand) the speed integrates forever. On the floor the wheels move the body and the loop closes.
- direction: while the body leans (pitch - trim), the wheel speed must move the same way (+ pitch = leaning
  forward -> wheels forward). The wrong sign = a motor wired backwards (invert_left / invert_right) or the
  MPU mounted backwards.
- saturation: duty pinned at 100 % = the motors cannot keep up (battery, L298N drop, gains too high).
- falls, refusals and faults from the robot's log.
"""
from __future__ import annotations

import csv
import json
import math
import sys
from pathlib import Path
from typing import Any, Dict, List, Optional

BAL = ("balancing",)
COLS = ["t", "state", "pitch_deg", "pitch_rate_dps", "v_left", "v_right", "cmd_v", "cmd_w", "duty_l", "duty_r",
        "vbat_mv", "loop_us", "faults"]


def load(path: Path) -> Dict[str, Any]:
    meta: Dict[str, Any] = {}
    rows: List[Dict[str, Any]] = []
    logs: List[Dict[str, Any]] = []
    cmds: List[Dict[str, Any]] = []
    duty = (0.0, 0.0)
    for line in Path(path).read_text().splitlines():
        try:
            d = json.loads(line)
        except ValueError:
            continue
        k = d.get("kind")
        if k == "meta":
            meta = d
        elif k == "actuators":
            duty = (float(d.get("duty_l") or 0), float(d.get("duty_r") or 0))
        elif k == "state":
            rows.append({"t": d["t"], "state": d.get("state_name"), "pitch_deg": d.get("pitch_deg"),
                         "pitch_rate_dps": d.get("pitch_rate_dps"), "v_left": d.get("v_left"),
                         "v_right": d.get("v_right"), "cmd_v": d.get("cmd_v"), "cmd_w": d.get("cmd_w"),
                         "duty_l": duty[0], "duty_r": duty[1], "vbat_mv": d.get("vbat_mv"),
                         "loop_us": d.get("loop_us"), "faults": ",".join(d.get("fault_names") or [])})
        elif k == "log":
            logs.append(d)
        elif k == "cmd":
            cmds.append(d)
    t0 = rows[0]["t"] if rows else (meta.get("t") or 0)
    for r in rows:
        r["t"] = round(r["t"] - t0, 3)
    for x in logs + cmds:
        x["t_rel"] = round(x["t"] - t0, 3)
    return {"meta": meta, "rows": rows, "logs": logs, "cmds": cmds}


def _corr(a: List[float], b: List[float]) -> Optional[float]:
    n = len(a)
    if n < 10:
        return None
    ma, mb = sum(a) / n, sum(b) / n
    va = sum((x - ma) ** 2 for x in a)
    vb = sum((y - mb) ** 2 for y in b)
    if va <= 1e-9 or vb <= 1e-9:
        return None
    return sum((x - ma) * (y - mb) for x, y in zip(a, b)) / math.sqrt(va * vb)


def analyze(run: Dict[str, Any]) -> Dict[str, Any]:
    rows, meta = run["rows"], run["meta"]
    params = meta.get("params") or {}
    trim = float(params.get("pitch_trim_deg", 0.0) or 0.0)
    vmax = float(params.get("max_speed_mm_s", 900) or 900)
    out: Dict[str, Any] = {"duration_s": rows[-1]["t"] if rows else 0.0, "samples": len(rows), "trim_deg": trim,
                           "findings": [], "states": []}
    # state timeline
    for r in rows:
        if not out["states"] or out["states"][-1][1] != r["state"]:
            out["states"].append((r["t"], r["state"]))
    bal = [r for r in rows if r["state"] in BAL]
    out["balancing_s"] = round(sum(b["t"] - a["t"] for a, b in zip(rows, rows[1:]) if a["state"] in BAL), 2)
    f = out["findings"]
    if not rows:
        f.append("No STATE samples: the robot was not sending telemetry.")
        return out
    if bal:
        e = [r["pitch_deg"] - trim for r in bal]
        v = [(r["v_left"] + r["v_right"]) / 2 for r in bal]
        out["pitch_err"] = {"mean": round(sum(e) / len(e), 2), "min": round(min(e), 2), "max": round(max(e), 2),
                            "std": round(math.sqrt(sum((x - sum(e) / len(e)) ** 2 for x in e) / len(e)), 2)}
        out["wheel_v"] = {"max_abs": round(max(abs(x) for x in v), 0)}
        if params.get("bal_mode"):      # direct law: the wheel "speed" is duty x no-load speed, so use the duty
            sat = sum(1 for r in bal if max(abs(r["duty_l"]), abs(r["duty_r"])) >= 0.98) / len(bal)
        else:
            sat = sum(1 for x in v if abs(x) >= 0.95 * vmax) / len(v)
        out["at_max_speed_pct"] = round(100 * sat, 1)
        span = max(e) - min(e)
        if sat > 0.2 and span < 4.0:
            f.append(f"RUNAWAY: the wheels sat at full speed {100 * sat:.0f}% of the balancing time while the pitch "
                     f"only moved {span:.1f}°. The wheels are not moving the body: the IMU is not on the robot, or "
                     "the robot is held / on a stand. Balancing only works with the robot on the floor (hold it "
                     "loosely). Use the Tilt test for bench checks.")
        c = _corr(e, v)
        out["dir_corr"] = None if c is None else round(c, 2)
        if c is not None and c < -0.3 and span >= 2.0:
            f.append(f"DIRECTION: the wheels moved against the lean (correlation {c:+.2f}). Forward lean must drive "
                     "the wheels forward: flip invert_left/invert_right (Tune > DC motors) if both wheels go the "
                     "wrong way, or check the MPU's X arrow points forward.")
        if abs(out["pitch_err"]["mean"]) > 3.0 and sat < 0.2:
            f.append(f"OFFSET: the pitch sat {out['pitch_err']['mean']:+.1f}° from the upright point on average: "
                     "set the upright point again (Live > Set upright here) with the robot held at its balance angle.")
    duty = [max(abs(r["duty_l"]), abs(r["duty_r"])) for r in rows if r["state"] in BAL]
    if duty:
        ds = sum(1 for d in duty if d >= 0.98) / len(duty)
        out["duty_saturated_pct"] = round(100 * ds, 1)
        if ds > 0.3:
            f.append(f"SATURATION: motor duty at 100% for {100 * ds:.0f}% of the balancing time: the motors cannot "
                     "keep up (battery charge, the L298N's ~2 V drop, or gains too high).")
    loops = [r["loop_us"] for r in rows if r.get("loop_us")]
    if loops and max(loops) > 20000:
        f.append(f"LOOP: the control loop's longest period was {max(loops) / 1000:.0f} ms (5 ms nominal).")
    falls = [x for x in run["logs"] if any(w in x.get("text", "") for w in ("fallen", "stalled", "fault", "refused",
                                                                                "failed"))]
    for x in falls[:8]:
        f.append(f"ROBOT @ {x['t_rel']:.1f}s: {x['text']}")
    if not f:
        f.append("Nothing unusual found.")
    return out


def summary_line(a: Dict[str, Any]) -> str:
    bits = [f"{a['duration_s']:.1f} s", f"balancing {a.get('balancing_s', 0):.1f} s"]
    if "pitch_err" in a:
        bits.append(f"pitch err {a['pitch_err']['mean']:+.1f}±{a['pitch_err']['std']:.1f}°")
    if "at_max_speed_pct" in a:
        bits.append(f"max speed {a['at_max_speed_pct']:.0f}%")
    tag = next((x.split(":")[0] for x in a["findings"] if x.split(":")[0].isupper()), None)
    if tag:
        bits.append(tag)
    return ", ".join(bits)


def write_report(path: Path) -> Dict[str, Any]:
    path = Path(path)
    run = load(path)
    a = analyze(run)
    stem = path.with_suffix("")
    csv_path, txt_path, png_path = Path(f"{stem}.csv"), Path(f"{stem}.report.txt"), Path(f"{stem}.png")
    with open(csv_path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=COLS)
        w.writeheader()
        for r in run["rows"]:
            w.writerow({k: r.get(k) for k in COLS})
    lines = [f"Run {path.name}", f"robot {run['meta'].get('robot')}  ·  {a['samples']} samples  ·  "
             f"{a['duration_s']:.1f} s  ·  upright point {a['trim_deg']:+.2f}°", "",
             "States: " + "  ".join(f"{t:.1f}s {s}" for t, s in a["states"]), ""]
    for k in ("pitch_err", "wheel_v", "at_max_speed_pct", "duty_saturated_pct", "dir_corr", "balancing_s"):
        if k in a:
            lines.append(f"{k}: {a[k]}")
    lines += ["", "Findings:"] + [f"  - {x}" for x in a["findings"]]
    cmds = [c for c in run["cmds"] if c.get("type") in ("arm", "mode", "drive") and
            (c.get("type") != "drive" or c.get("v") or c.get("w"))]
    if cmds:
        lines += ["", f"Commands: {len(cmds)} (first: " + ", ".join(
            f"{c['t_rel']:.1f}s {c.get('type')}" for c in cmds[:6]) + ")"]
    txt_path.write_text("\n".join(lines) + "\n")
    png = _plot(run, a, png_path)
    return {"summary_line": summary_line(a), "report": txt_path, "csv": csv_path, "png": png,
            "findings": a["findings"]}


def _plot(run: Dict[str, Any], a: Dict[str, Any], png: Path) -> Optional[Path]:
    rows = run["rows"]
    if len(rows) < 2:
        return None
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception:
        return None
    t = [r["t"] for r in rows]
    fig, ax = plt.subplots(3, 1, figsize=(11, 7), sharex=True)
    ax[0].plot(t, [r["pitch_deg"] for r in rows], label="pitch", color="#1f5fa8")
    ax[0].axhline(a["trim_deg"], color="#888", ls="--", lw=1, label="upright point")
    ax[0].set_ylabel("deg")
    ax[1].plot(t, [r["v_left"] for r in rows], label="left wheel", color="#c2571a")
    ax[1].plot(t, [r["v_right"] for r in rows], label="right wheel", color="#2e8b57")
    ax[1].plot(t, [r["cmd_v"] for r in rows], label="drive command", color="#555", lw=1)
    ax[1].set_ylabel("mm/s")
    ax[2].plot(t, [r["duty_l"] for r in rows], label="duty L", color="#c2571a")
    ax[2].plot(t, [r["duty_r"] for r in rows], label="duty R", color="#2e8b57")
    ax[2].set_ylabel("duty")
    ax[2].set_xlabel("s")
    for x in ax:
        x.grid(alpha=.3)
        x.legend(loc="upper right", fontsize=8)
        for (t0, s), nxt in zip(a["states"], a["states"][1:] + [(t[-1], None)]):
            if s in BAL:
                x.axvspan(t0, nxt[0], color="#2e8b57", alpha=.06)
    fig.suptitle(summary_line(a), fontsize=10)
    fig.tight_layout()
    fig.savefig(png, dpi=90)
    plt.close(fig)
    return png


def main(argv: List[str]) -> int:
    files = [Path(x) for x in argv]
    if not files:
        root = Path(__file__).resolve().parent.parent / "data" / "workspaces"
        cands = sorted(root.glob("*/recordings/*.jsonl"), key=lambda p: p.stat().st_mtime)
        if not cands:
            print("no recordings found")
            return 1
        files = [cands[-1]]
    for f in files:
        out = write_report(f)
        print(Path(out["report"]).read_text())
        print(f"csv  {out['csv']}\nplot {out['png']}\n")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
