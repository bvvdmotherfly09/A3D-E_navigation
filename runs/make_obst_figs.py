#!/usr/bin/env python3
"""Thesis figures for the outdoor obstacle-avoidance suite (V1.6).

    python3 runs/make_obst_figs.py [--out runs/paper]

Runs are runs/<world>/<arm>_t<task>r<rep>/ produced by runs/ablation_v16.sh.
Writes:
  fig8_obst_paths.png    2x3 plan view: obstacles + every trajectory per world
  fig9_obst_summary.png  success rate / first-arrival / final error per world
  fig10_obst_tasks.png   per (world, task) success rate, A3D vs A3D-E
"""
import argparse
import json
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Patch, Rectangle

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from make_figs import load_csv, f  # noqa: E402

TOL = 0.5
C_A3D = "#212121"
C_SEED = ["#1b9e77", "#d95f02", "#7570b3", "#8c564b"]
OBST = "#6d4c41"


def worlds():
    try:
        with open(os.path.join(HERE, "obstacle_tasks.json")) as fh:
            return json.load(fh)
    except (OSError, ValueError):
        return {"tasks": {}, "note": {}}


def runs_of(world, arm):
    out = []
    base = os.path.join(HERE, world)
    if not os.path.isdir(base):
        return out
    for d in sorted(os.listdir(base)):
        if d.startswith(arm) and os.path.isfile(os.path.join(base, d, "run.csv")):
            out.append((d, os.path.join(base, d)))
    return out


def series(d):
    rows = load_csv(os.path.join(d, "run.csv"))
    if len(rows) < 2:
        return None
    t = np.array([f(r["t"]) for r in rows])
    x = np.array([f(r["x"]) for r in rows])
    y = np.array([f(r["y"]) for r in rows])
    dist = np.array([f(r["dist"]) for r in rows])
    st = [r.get("state", "") for r in rows]
    first = next((k for k, v in enumerate(dist) if v <= TOL), None)
    return dict(t=t - t[0], x=x, y=y, dist=dist, st=st, first=first,
                t_arr=(None if first is None else t[first] - t[0]))


def draw_obstacles(ax, items):
    for it in items:
        if it[0] == "box":
            _, x, y, z, sx, sy, sz, yaw = it
            ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy,
                                   color=OBST, alpha=0.9, zorder=2))
        else:
            _, x, y, z, r, h = it
            ax.add_patch(Circle((x, y), r, color=OBST, alpha=0.9, zorder=2))


# --------------------------------------------------------------------- figs
def fig_paths(spec, out):
    names = list(spec["tasks"])
    cols, rows_n = 3, int(math.ceil(len(names) / 3))
    fig, axes = plt.subplots(rows_n, cols, figsize=(15, 4.6 * rows_n),
                             constrained_layout=True, squeeze=False)
    for k, w in enumerate(names):
        ax = axes[k // cols][k % cols]
        draw_obstacles(ax, spec["note"][w]["items"])
        for arm, color in (("a3d", C_A3D), (None, None)):
            pass
        for arm in ("a3d", "a3de"):
            for j, (tag, d) in enumerate(runs_of(w, arm)):
                s = series(d)
                if s is None:
                    continue
                c = C_A3D if arm == "a3d" else C_SEED[j % len(C_SEED)]
                lw = 1.5 if arm == "a3d" else 1.0
                ax.plot(s["x"], s["y"], color=c, lw=lw, alpha=0.85,
                        ls="-" if arm == "a3d" else "--")
                if s["first"] is not None:
                    ax.plot(s["x"][s["first"]], s["y"][s["first"]], "o", color=c, ms=4)
                else:
                    ax.plot(s["x"][-1], s["y"][-1], "x", color=c, ms=6)
        ax.plot(0, 0, "^", color="#2e7d32", ms=11, zorder=6)
        for ti, (gx, gy) in enumerate(spec["tasks"][w]):
            ax.plot(gx, gy, "*", color="#0d47a1", ms=15, zorder=6)
            ax.annotate("AB"[ti], (gx, gy), textcoords="offset points",
                        xytext=(5, 6), fontsize=8, color="#0d47a1")
        ax.set_aspect("equal")
        ax.set_title(w.replace("obst_", ""), fontsize=10)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        ax.grid(alpha=0.15)
        handles = [Patch(color=C_A3D, label="A3D (4 reps)"),
                   Patch(color=C_SEED[0], label="A3D-E (4 reps)"),
                   Patch(color=OBST, label="obstacle"),
                   Patch(color="#2e7d32", label="start"),
                   Patch(color="#0d47a1", label="goal")]
        ax.legend(handles=handles, fontsize=7, loc="best")
    for k in range(len(names), rows_n * cols):
        axes[k // cols][k % cols].set_axis_off()
    fig.suptitle("Outdoor obstacle suite: all trajectories (dashed = A3D-E, "
                 "o = first entry in the 0.5 m tolerance, x = final pose)",
                 fontsize=11)
    fig.savefig(out, dpi=130)
    plt.close(fig)


def _stats(spec):
    """{(world, arm): {succ: [...], t: [...], err: [...]}} over tasks x reps."""
    out = {}
    for w in spec["tasks"]:
        for arm in ("a3d", "a3de"):
            succ, ts, err = [], [], []
            for tag, d in runs_of(w, arm):
                s = series(d)
                if s is None:
                    continue
                succ.append(1.0 if s["first"] is not None else 0.0)
                if s["first"] is not None:
                    ts.append(s["t_arr"])
                err.append(s["dist"][-1])
            out[(w, arm)] = dict(succ=np.mean(succ) if succ else np.nan,
                                 t=np.mean(ts) if ts else np.nan,
                                 err=np.mean(err) if err else np.nan,
                                 n=len(succ))
    return out


def fig_summary(spec, out):
    st = _stats(spec)
    names = list(spec["tasks"])
    xs = np.arange(len(names))
    width = 0.38
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.2), constrained_layout=True)
    for ax, key, title, fmt in (
            (axes[0], "succ", "success rate (<= 0.5 m)", "{:.0%}"),
            (axes[1], "t", "mean first-arrival time [s]", "{:.0f}"),
            (axes[2], "err", "mean final distance [m]", "{:.2f}")):
        a = [st[(w, "a3d")][key] for w in names]
        b = [st[(w, "a3de")][key] for w in names]
        ax.bar(xs - width / 2, a, width, color=C_A3D, label="A3D")
        ax.bar(xs + width / 2, b, width, color=C_SEED[0], label="A3D-E")
        top = np.nanmax(np.array(a + b, dtype=float))
        top = 1.0 if not np.isfinite(top) or top <= 0 else top
        for i, v in enumerate(a + b):
            if not np.isfinite(v):
                continue
            xp = (i - width / 2) if i < len(a) else (i - len(a) + width / 2)
            ax.annotate(fmt.format(v), (xp, max(v, 0.0) + top * 0.03),
                        ha="center", va="bottom", fontsize=7)
        ax.set_xticks(xs)
        ax.set_xticklabels([w.replace("obst_", "") for w in names], rotation=20, fontsize=8)
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=0.2, axis="y")
        ax.legend(fontsize=8)
    axes[0].set_ylim(0, 1.15)
    fig.suptitle("Outdoor obstacle suite: 6 worlds x 2 tasks x 4 repeats per arm",
                 fontsize=11)
    fig.savefig(out, dpi=140)
    plt.close(fig)


def fig_tasks(spec, out):
    st = _stats(spec)
    names = list(spec["tasks"])
    fig, ax = plt.subplots(figsize=(9, 3.6), constrained_layout=True)
    xs = np.arange(len(names))
    width = 0.38
    a = [st[(w, "a3d")]["succ"] for w in names]
    b = [st[(w, "a3de")]["succ"] for w in names]
    ax.bar(xs - width / 2, a, width, color=C_A3D, label="A3D")
    ax.bar(xs + width / 2, b, width, color=C_SEED[0], label="A3D-E")
    ax.set_ylim(0, 1.15)
    ax.set_xticks(xs)
    ax.set_xticklabels([w.replace("obst_", "") for w in names], rotation=20, fontsize=8)
    ax.set_ylabel("success rate")
    ax.set_title("Success rate per world (2 tasks x 4 repeats each)", fontsize=10)
    ax.grid(alpha=0.2, axis="y")
    ax.legend(fontsize=8)
    fig.savefig(out, dpi=140)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(HERE, "paper"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    spec = worlds()
    if not spec["tasks"]:
        print("no obstacle_tasks.json", file=sys.stderr)
        return 1
    fig_paths(spec, os.path.join(args.out, "fig8_obst_paths.png"))
    fig_summary(spec, os.path.join(args.out, "fig9_obst_summary.png"))
    fig_tasks(spec, os.path.join(args.out, "fig10_obst_tasks.png"))
    print("figures in", args.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
