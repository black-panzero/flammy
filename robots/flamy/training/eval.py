"""Evaluate a param set on the acceptance scenarios and save plots.

    python3 robots/flamy/training/eval.py                     # tuned_params.json (falls back to protocol defaults)
    python3 robots/flamy/training/eval.py --defaults          # protocol.py defaults
    python3 robots/flamy/training/eval.py --params '{"kp_pitch": 1.2}'

Scenarios (nominal robot unless noted): stand still 30 s, push 2 N 0.2 s, track 0.3 m/s, turn 1 rad/s,
and stand + push + track with the phone at 134 g and 214 g (+-40 g). Prints a table, writes
robots/flamy/training/results/eval.json and eval_*.png.
"""
from __future__ import annotations

import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import scenarios as S  # noqa: E402

RESULTS = os.path.join(HERE, "results")


def load_params(argv):
    if "--defaults" in argv:
        return {"_protocol_defaults": True}, "protocol defaults"
    if "--params" in argv:
        return json.loads(argv[argv.index("--params") + 1]), "cli"
    f = os.path.join(RESULTS, "tuned_params.json")
    if os.path.exists(f):
        return json.load(open(f)), "tuned_params.json"
    return {"_protocol_defaults": True}, "protocol defaults"


def run_all(params: dict, progress_cb=None, plots=True, tag="eval"):
    rows, eps = [], {}
    plan = [
        ("stand 30 s", lambda: S.sc_stand(params, T=30.0)),
        ("push 2 N 0.2 s", lambda: S.sc_push(params, 2.0, 0.2)),
        ("track 0.3 m/s", lambda: S.sc_track(params, 0.3)),
        ("turn 1 rad/s", lambda: S.sc_turn(params, 1.0)),
    ]
    for g in (134.0, 214.0):
        plan += [(f"phone {g:.0f} g stand 30 s", lambda g=g: S.sc_stand(params, phone_g=g, T=30.0)),
                 (f"phone {g:.0f} g push 2 N", lambda g=g: S.sc_push(params, 2.0, 0.2, phone_g=g)),
                 (f"phone {g:.0f} g track 0.3", lambda g=g: S.sc_track(params, 0.3, phone_g=g))]
    plan.append(("push 4 N 0.2 s (margin)", lambda: S.sc_push(params, 4.0, 0.2)))
    for i, (name, fn) in enumerate(plan):
        m, ep = fn()
        rows.append((name, m))
        eps[name] = ep
        if progress_cb:
            progress_cb((i + 1) / len(plan), {"scenario": name, "ok": m["ok"]})
    if plots:
        save_plots(eps, tag)
    return rows


def fmt(m):
    keys = [("survived_s", "alive %.1fs"), ("pitch_std_deg", "pitch std %.2f°"), ("pitch_mean_deg", "mean %.2f°"),
            ("drift_m", "drift %.2fm"), ("est_err_deg", "est err %.2f°"), ("max_pitch_dev_deg", "max dev %.1f°"),
            ("settle_s", "settle %.2fs"), ("displacement_m", "disp %.2fm"), ("v_mean", "v %.3f m/s"),
            ("v_ripple", "ripple %.3f"), ("rise_s", "rise %.2fs"), ("stop_settle_s", "stop %.2fs"),
            ("yaw_rate_mean", "yaw %.2f rad/s"), ]
    out = []
    for k, f in keys:
        if k in m and m[k] is not None:
            out.append(f % m[k] if math.isfinite(m[k]) else f.split()[0] + " inf")
    return ", ".join(out)


def table(rows):
    lines = [f"| {'scenario':28s} | pass | metrics |", f"|{'-' * 30}|------|---------|"]
    for name, m in rows:
        lines.append(f"| {name:28s} | {'PASS' if m['ok'] else 'FAIL'} | {fmt(m)} |")
    return "\n".join(lines)


def save_plots(eps, tag):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    os.makedirs(RESULTS, exist_ok=True)
    ink, ember, grey = "#16140F", "#FF5B1F", "#9A968D"
    plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                         "axes.edgecolor": grey, "axes.labelcolor": ink, "xtick.color": ink, "ytick.color": ink})
    names = [n for n in eps if not n.startswith("phone")][:4] + [n for n in eps if "push" in n and n.startswith("phone")]
    fig, axs = plt.subplots(len(names), 2, figsize=(10, 2.0 * len(names)), sharex=False)
    for r, n in enumerate(names):
        L = eps[n].log
        t = np.array(L["t"])
        axs[r, 0].plot(t, L["pitch"], color=ink, lw=1.0, label="pitch (true)")
        axs[r, 0].plot(t, L["pitch_est"], color=ember, lw=0.8, alpha=0.8, label="pitch (filter)")
        axs[r, 0].set_ylabel("deg"); axs[r, 0].set_title(n, loc="left", fontsize=9)
        if "turn" in n:
            axs[r, 1].plot(t, L["yaw_rate"], color=ink, lw=1.0, label="yaw rate")
            axs[r, 1].plot(t, L["w_cmd"], color=grey, lw=1.0, ls="--", label="cmd")
            axs[r, 1].set_ylabel("rad/s")
        else:
            axs[r, 1].plot(t, L["v"], color=ink, lw=1.0, label="ground speed")
            axs[r, 1].plot(t, L["v_cmd"], color=grey, lw=1.0, ls="--", label="cmd")
            axs[r, 1].set_ylabel("m/s")
        if r == 0:
            axs[r, 0].legend(frameon=False, fontsize=8); axs[r, 1].legend(frameon=False, fontsize=8)
    for a in axs[-1]:
        a.set_xlabel("time (s)")
    fig.tight_layout()
    fig.savefig(os.path.join(RESULTS, f"{tag}_timeseries.png"), dpi=110)
    plt.close(fig)


def clean(m):
    out = {}
    for k, v in m.items():
        if isinstance(v, (bool, np.bool_)):
            out[k] = bool(v)
        elif isinstance(v, (float, np.floating)):
            out[k] = float(v) if math.isfinite(v) else None
        else:
            out[k] = v
    return out


def main():
    params, src = load_params(sys.argv)
    tag = "eval_defaults" if "--defaults" in sys.argv else "eval"
    rows = run_all(params, tag=tag)
    print(f"params ({src}): {params}")
    print(table(rows))
    os.makedirs(RESULTS, exist_ok=True)
    with open(os.path.join(RESULTS, f"{tag}.json"), "w") as f:
        json.dump(dict(params=params, source=src, rows=[dict(scenario=n, **clean(m)) for n, m in rows]), f, indent=2)
    with open(os.path.join(RESULTS, f"{tag}_table.md"), "w") as f:
        f.write(f"params ({src}): `{json.dumps(params)}`\n\n" + table(rows) + "\n")


if __name__ == "__main__":
    main()
