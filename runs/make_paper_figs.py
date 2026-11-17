#!/usr/bin/env python3
"""Thesis-ready figures for one ablation round.

    python3 runs/make_paper_figs.py [--prefix v15] [--out runs/paper]

Reads runs/<map>/<arm>[_tag]/ (run.csv, escape.csv, debug/snapshot_*.pkl) and
writes:

  fig1_paths.png     2x2 plan view: every run on its map, A3D vs A3D-E seeds
  fig2_summary.png   success rate / first-arrival time / final error per map
  fig3_escape.png    state Gantt per run (NAVIGATE / SCAN / ESCAPE L1-L2 / ...)
  fig4_distance.png  2x2 distance-to-goal curves
  fig5_tfsh.png      TFSH + chosen path: A3D stuck vs A3D-E just before escaping
"""
import argparse
import csv
import glob
import math
import os
import pickle
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

from make_figs import TERRAIN, WORLD_PNG, load_csv, f  # noqa: E402

MAPS = ["valley", "concave", "slalom", "trap"]
GOAL = {"valley": 32.0, "concave": 26.0, "slalom": 28.0, "trap": 22.0}
TOL = 0.5
C_A3D = "#212121"
C_SEED = ["#1b9e77", "#d95f02", "#7570b3"]
STATE_C = {
    "WARMUP": "#bdbdbd", "SCAN": "#4fc3f7", "NAVIGATE": "#a5d6a7",
    "LOW_FORCE": "#ffe082", "STALLED": "#ef9a9a", "FAILED": "#6a1b9a",
    "ARRIVED": "#1565c0",
}
ESC_C = {1: "#fb8c00", 2: "#e53935", 0: "#bdbdbd"}


# --------------------------------------------------------------------- helpers
def discover(prefix):
    """{map: {arm: [(seed_tag, run_dir)]}}"""
    out = {m: {"a3d": [], "a3de": []} for m in MAPS}
    for m in MAPS:
        for d in sorted(glob.glob(os.path.join(HERE, m, "*"))):
            if not os.path.isfile(os.path.join(d, "run.csv")):
                continue
            base = os.path.basename(d)
            if prefix and prefix not in base:
                continue
            if base.startswith("a3de"):
                arm = "a3de"
            elif base.startswith("a3d"):
                arm = "a3d"
            else:
                arm = None
            if arm:
                out[m][arm].append((base, d))
    return out


def run_series(d):
    rows = load_csv(os.path.join(d, "run.csv"))
    if len(rows) < 2:
        return None
    t = np.array([f(r["t"]) for r in rows])
    x = np.array([f(r["x"]) for r in rows])
    y = np.array([f(r["y"]) for r in rows])
    dist = np.array([f(r["dist"]) for r in rows])
    st = [r.get("state", "") for r in rows]
    return dict(t=t - t[0], x=x, y=y, dist=dist, st=st, rows=rows,
                path=float(sum(min(math.hypot(x[k] - x[k - 1], y[k] - y[k - 1]), 2.0)
                                for k in range(1, len(x)))),
                first=next((k for k, v in enumerate(dist) if v <= TOL), None))


def escape_spans(d):
    """[(t0, t1, level)] for every contiguous escape interval."""
    rows = load_csv(os.path.join(d, "escape.csv"))
    spans, cur = [], None
    for r in rows:
        t = f(r.get("t"))
        lv = int(f(r.get("level"), 0) or 0)
        mode = (r.get("mode") or "").strip()
        if mode == "ABORT":
            lv = 0
        if lv > 0:
            if cur is None or cur[2] != lv:
                if cur:
                    spans.append((cur[0], cur[1], cur[2]))
                cur = [t, t, lv]
            else:
                cur[1] = t
        elif cur is not None:
            spans.append((cur[0], cur[1], cur[2]))
            cur = None
    if cur:
        spans.append((cur[0], cur[1], cur[2]))
    return spans


def terrain(world):
    name = WORLD_PNG.get(world)
    if not name:
        return None
    p = os.path.join(ROOT, "src", "ugv_gazebo", "worlds", name)
    if not os.path.exists(p):
        return None
    return np.asarray(Image.open(p).convert("L")).astype(float) / 255.0 * 4.0


def _label(tag, arm):
    if arm == "a3d":
        return "A3D"
    if "_s" in tag:
        return f"A3D-E s{tag.split('_s')[-1]}"
    return "A3D-E " + tag.replace("a3de_", "")


# ----------------------------------------------------------------------- fig1
def fig_paths(data, out):
    fig, axes = plt.subplots(2, 2, figsize=(13, 11), constrained_layout=True)
    for ax, m in zip(axes.ravel(), MAPS):
        hm = terrain(m)
        if hm is not None:
            ax.imshow(hm, extent=[-80, 80, -80, 80], origin="upper", cmap=TERRAIN,
                      vmin=float(np.nanmin(hm)),
                      vmax=max(float(np.nanmax(hm)), float(np.nanmin(hm)) + 1.0),
                      alpha=0.95)
        xs, ys = [], []
        for arm, color in (("a3d", C_A3D), ("a3de", None)):
            for k, (tag, d) in enumerate(data[m][arm]):
                s = run_series(d)
                if s is None:
                    continue
                c = color if color else C_SEED[k % len(C_SEED)]
                lab = _label(tag, arm)
                if s["first"] is not None:
                    lab += f" ({s['t'][s['first']]:.0f}s) \u2713"
                ax.plot(s["x"], s["y"], color=c, lw=1.3, alpha=0.9, label=lab)
                ax.plot(s["x"][-1], s["y"][-1], "X", color=c, ms=7)
                xs.append(s["x"]); ys.append(s["y"])
        if xs:
            ax.set_xlim(min(np.min(v) for v in xs) - 3, max(np.max(v) for v in xs) + 3)
            ax.set_ylim(min(np.min(v) for v in ys) - 3, max(np.max(v) for v in ys) + 3)
        g = GOAL[m]
        ax.plot(0, 0, "^", color="#2e7d32", ms=10, mec="k", zorder=5)
        ax.plot(g, 0, "*", color="#0d47a1", ms=17, mec="k", zorder=5)
        ax.add_patch(plt.Circle((g, 0), TOL, fill=False, color="#0d47a1", ls="--", lw=0.8))
        ax.set_aspect("equal")
        x0, x1 = ax.get_xlim(); y0, y1 = ax.get_ylim()
        if x1 > x0 and y1 > y0:
            ax.set_box_aspect((y1 - y0) / (x1 - x0))
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")
        ax.set_title(m, fontsize=10)
        ax.legend(loc="best", fontsize=7, framealpha=0.85)
        ax.grid(alpha=0.12)
    fig.suptitle("Plan view: A3D baseline vs A3D-E (✓ = entered the 0.5 m "
                 "tolerance)", fontsize=11)
    fig.savefig(out, dpi=140)
    plt.close(fig)


# ----------------------------------------------------------------------- fig2
def fig_summary(data, out):
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.0), constrained_layout=True)
    width = 0.36
    xs = np.arange(len(MAPS))
    succ, tarr, efin = [], [], []
    for m in MAPS:
        a3d = [run_series(d) for _, d in data[m]["a3d"]]
        a3de = [run_series(d) for _, d in data[m]["a3de"]]
        a3d = [s for s in a3d if s]
        a3de = [s for s in a3de if s]
        succ.append((np.mean([s["first"] is not None for s in a3d]) if a3d else np.nan,
                     np.mean([s["first"] is not None for s in a3de]) if a3de else np.nan))
        ta = ([s["t"][s["first"]] for s in a3d if s["first"] is not None],
              [s["t"][s["first"]] for s in a3de if s["first"] is not None])
        tarr.append((np.mean(ta[0]) if ta[0] else np.nan,
                     np.mean(ta[1]) if ta[1] else np.nan))
        efin.append((np.mean([s["dist"][-1] for s in a3d]) if a3d else np.nan,
                     np.mean([s["dist"][-1] for s in a3de]) if a3de else np.nan))

    for ax, vals, title, fmt in (
            (axes[0], succ, "success rate (<= 0.5 m)", "{:.0%}"),
            (axes[1], tarr, "first arrival time [s]", "{:.0f}"),
            (axes[2], efin, "final distance to goal [m]", "{:.2f}")):
        a = [v[0] for v in vals]
        b = [v[1] for v in vals]
        ax.bar(xs - width / 2, a, width, color=C_A3D, label="A3D")
        ax.bar(xs + width / 2, b, width, color=C_SEED[0], label="A3D-E (mean of seeds)")
        top = np.nanmax(np.array(a + b, dtype=float))
        top = 1.0 if not np.isfinite(top) or top <= 0 else top
        for i, v in enumerate(a + b):
            if not np.isfinite(v):
                continue
            xpos = (i - width / 2) if i < len(a) else (i - len(a) + width / 2)
            ax.annotate(fmt.format(v), (xpos, max(v, 0.0) + top * 0.03), ha="center",
                        va="bottom", fontsize=7)
        ax.set_xticks(xs); ax.set_xticklabels(MAPS)
        ax.set_title(title, fontsize=10)
        ax.grid(alpha=0.2, axis="y")
        ax.legend(fontsize=8)
    axes[0].set_ylim(0, 1.15)
    fig.savefig(out, dpi=140)
    plt.close(fig)


# ----------------------------------------------------------------------- fig3
def fig_escape(data, out):
    rows = []
    for m in MAPS:
        for arm in ("a3d", "a3de"):
            for tag, d in data[m][arm]:
                s = run_series(d)
                if s:
                    rows.append((m, arm, tag, d, s))
    if not rows:
        return
    fig, ax = plt.subplots(figsize=(13, 0.5 * len(rows) + 2.6), constrained_layout=True)
    for i, (m, arm, tag, d, s) in enumerate(rows):
        # base state band
        t, st = s["t"], s["st"]
        start = 0
        for k in range(1, len(st) + 1):
            if k == len(st) or st[k] != st[start]:
                ax.barh(i, t[k - 1] - t[start], left=t[start], height=0.62,
                        color=STATE_C.get(st[start], "#cccccc"), lw=0, alpha=0.55)
                start = k
        for (t0, t1, lv) in escape_spans(d):
            ax.barh(i, max(t1 - t0, 1.0), left=t0, height=0.90,
                    color=ESC_C.get(lv, "#fb8c00"), lw=0, alpha=0.95)
        ax.annotate(f"{s['dist'][0]:.0f}→{s['dist'][-1]:.1f} m", (s["t"][-1], i),
                    xytext=(4, 0), textcoords="offset points", va="center", fontsize=7)
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([f"{m}/{_label(tag, arm)}" for m, arm, tag, _, _ in rows], fontsize=7)
    ax.invert_yaxis()
    ax.set_xlabel("simulation time [s]")
    handles = [Patch(color=C_A3D, alpha=0.55, label="A3D states"),
               Patch(color=STATE_C["SCAN"], label="SCAN"),
               Patch(color=ESC_C[1], label="ESCAPE L1"),
               Patch(color=ESC_C[2], label="ESCAPE L2"),
               Patch(color=STATE_C["ARRIVED"], label="ARRIVED"),
               Patch(color=STATE_C["FAILED"], label="FAILED")]
    ax.legend(handles=handles, fontsize=7, ncol=6, loc="upper center",
              bbox_to_anchor=(0.5, -0.12))
    ax.set_title("State timeline (orange/red = escape levels)", fontsize=10)
    ax.grid(alpha=0.15, axis="x")
    fig.savefig(out, dpi=140)
    plt.close(fig)


# ----------------------------------------------------------------------- fig4
def fig_distance(data, out):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True, sharex=False)
    for ax, m in zip(axes.ravel(), MAPS):
        for arm in ("a3d", "a3de"):
            for k, (tag, d) in enumerate(data[m][arm]):
                s = run_series(d)
                if s is None:
                    continue
                c = C_A3D if arm == "a3d" else C_SEED[k % len(C_SEED)]
                ax.plot(s["t"], s["dist"], color=c, lw=1.2,
                        ls="-" if arm == "a3d" else "--",
                        label=_label(tag, arm))
        ax.axhline(TOL, color="#2e7d32", ls=":", lw=1.0, label="0.5 m")
        ax.set_title(m, fontsize=10)
        ax.set_xlabel("simulation time [s]")
        ax.set_ylabel("distance to goal [m]")
        ax.grid(alpha=0.2)
        ax.legend(fontsize=7)
    fig.savefig(out, dpi=140)
    plt.close(fig)


# ----------------------------------------------------------------------- fig5
def _tfsh_panel(ax, pkl_path):
    d = pickle.load(open(pkl_path, "rb"))
    ang = np.asarray(d.get("angles", []), dtype=float)
    h = np.asarray(d.get("h", []), dtype=float)
    if not len(ang):
        ax.set_axis_off()
        return
    ax.bar(ang, h, width=2 * math.pi / len(ang) * 0.9, color=plt.cm.viridis(h),
           edgecolor="k", linewidth=0.25)
    bp = int(d.get("best_path", -1))
    if 0 <= bp < len(ang):
        ax.annotate("", xy=(ang[bp], 1.0), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="-|>", color="#c62828", lw=1.8))
    gb = f(d.get("goal_bearing"))
    if gb == gb:
        ax.annotate("", xy=(gb, 0.9), xytext=(0, 0),
                    arrowprops=dict(arrowstyle="->", color="#1565c0", lw=1.2, ls="--"))
    e = d.get("escape") or {}
    ax.set_ylim(0, 1.1)
    ax.set_title(f"t={f(d.get('stamp')):.0f}s  {d.get('state')}  "
                 f"d={f(d.get('dist')):.1f}m  mode={e.get('mode', '-')}", fontsize=7.5)
    ax.tick_params(labelsize=5)


def fig_tfsh(data, out):
    rows = []
    for m in MAPS:
        a3d = data[m]["a3d"]
        a3de = data[m]["a3de"]
        # A3D: last snapshot of the first run; A3D-E: first ESCAPE snapshot
        p_a3d = None
        if a3d:
            snaps = sorted(glob.glob(os.path.join(a3d[0][1], "debug", "snapshot_*.pkl")))
            if snaps:
                p_a3d = snaps[-1]
        p_a3de = None
        for tag, d in a3de:
            for sp in sorted(glob.glob(os.path.join(d, "debug", "snapshot_*.pkl"))):
                try:
                    x = pickle.load(open(sp, "rb"))
                except Exception:
                    continue
                e = x.get("escape") or {}
                if e.get("mode") == "ESCAPE":
                    p_a3de = sp
                    break
            if p_a3de:
                break
        rows.append((m, p_a3d, p_a3de))
    if not any(r[1] or r[2] for r in rows):
        return
    fig, axes = plt.subplots(len(rows), 2, figsize=(8.6, 2.9 * len(rows)),
                             constrained_layout=True,
                             subplot_kw={"projection": "polar"})
    for i, (m, pa, pb) in enumerate(rows):
        for j, (path, name) in enumerate(((pa, "A3D"), (pb, "A3D-E @ ESCAPE"))):
            ax = axes[i][j]
            if path:
                _tfsh_panel(ax, path)
                ax.set_title(f"{m} · {name} · " + ax.get_title(), fontsize=7.5)
            else:
                ax.set_axis_off()
                ax.text(0.5, 0.5, "no escape\n(A3D-E arrived directly)",
                        transform=ax.transAxes, ha="center", va="center",
                        fontsize=8, color="#616161")
    fig.suptitle("TFSH h_i (bars, colour) and the selected path (red arrow) — "
                 "blue dashed = goal bearing", fontsize=9)
    fig.savefig(out, dpi=140)
    plt.close(fig)


# ----------------------------------------------------------------------- fig6
def fig_path3d(data, out):
    """3D terrain + the best A3D-E trajectory per map (paper figure)."""
    from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

    picks = []
    for m in MAPS:
        best = None
        for tag, d in data[m]["a3de"]:
            s = run_series(d)
            if s and s["first"] is not None:
                if best is None or s["first"] < best[2]["first"]:
                    best = (tag, d, s)
        if best is None and data[m]["a3d"]:
            tag, d = data[m]["a3d"][0]
            s = run_series(d)
            if s:
                best = (tag, d, s)
        if best:
            picks.append((m, best))
    if not picks:
        return
    cols = 2
    rows_n = int(math.ceil(len(picks) / cols))
    fig = plt.figure(figsize=(12, 5.4 * rows_n), constrained_layout=True)
    for k, (m, (tag, d, s)) in enumerate(picks):
        ax = fig.add_subplot(rows_n, cols, k + 1, projection="3d")
        hm = terrain(m)
        if hm is not None:
            n = 96
            step = max(1, hm.shape[0] // n)
            z = hm[::step, ::step]
            xs = np.linspace(-80, 80, z.shape[1])
            ys = np.linspace(80, -80, z.shape[0])
            X, Y = np.meshgrid(xs, ys)
            ax.plot_surface(X, Y, z, cmap=TERRAIN, linewidth=0, antialiased=True,
                            alpha=0.9, rstride=1, cstride=1)
            # put the path on the surface
            zi = []
            for xx, yy in zip(s["x"], s["y"]):
                ci = int(round((xx / 160 + 0.5) * (hm.shape[1] - 1)))
                ri = int(round((0.5 - yy / 160) * (hm.shape[0] - 1)))
                ci = max(0, min(hm.shape[1] - 1, ci)); ri = max(0, min(hm.shape[0] - 1, ri))
                zi.append(hm[ri, ci] + 0.35)
            ax.plot(s["x"], s["y"], zi, color="#c62828", lw=2.0, zorder=5)
        def _hz(xx, yy):
            if hm is None:
                return 0.35
            ci = max(0, min(hm.shape[1] - 1, int(round((xx / 160 + 0.5) * (hm.shape[1] - 1)))))
            ri = max(0, min(hm.shape[0] - 1, int(round((0.5 - yy / 160) * (hm.shape[0] - 1)))))
            return float(hm[ri, ci]) + 0.35

        g = GOAL[m]
        ax.scatter([0], [0], [_hz(0, 0)], marker="^", color="#2e7d32", s=70, depthshade=False)
        ax.scatter([g], [0], [_hz(g, 0)], marker="*", color="#0d47a1", s=150,
                   depthshade=False)
        ax.set_xlim(min(s["x"].min(), 0) - 2, max(s["x"].max(), g) + 2)
        ax.set_ylim(min(s["y"].min(), -4) - 2, max(s["y"].max(), 4) + 2)
        ax.set_zlim(0, 4.2)
        ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_zlabel("z [m]")
        arr = (f"arrived {s['t'][s['first']]:.0f}s" if s["first"] is not None
               else "failed")
        ax.set_title(f"{m} · {_label(tag, 'a3de' if tag.startswith('a3de') else 'a3d')}"
                     f" · {arr}", fontsize=9)
        ax.view_init(elev=32, azim=-62)
    fig.suptitle("3D trajectories on the terrain (red = path, triangle = start, "
                 "star = goal)", fontsize=11)
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prefix", default="v15")
    ap.add_argument("--out", default=os.path.join(HERE, "paper"))
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    data = discover(args.prefix)
    n = sum(len(v["a3d"]) + len(v["a3de"]) for v in data.values())
    print(f"{n} runs with prefix '{args.prefix}'")
    if n == 0:
        return 1
    fig_paths(data, os.path.join(args.out, "fig1_paths.png"))
    fig_summary(data, os.path.join(args.out, "fig2_summary.png"))
    fig_escape(data, os.path.join(args.out, "fig3_escape.png"))
    fig_distance(data, os.path.join(args.out, "fig4_distance.png"))
    fig_tfsh(data, os.path.join(args.out, "fig5_tfsh.png"))
    fig_path3d(data, os.path.join(args.out, "fig6_path3d.png"))
    print(f"figures in {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
