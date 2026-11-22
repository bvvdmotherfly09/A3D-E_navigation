#!/usr/bin/env python3
"""Per-run figures for the round-2 ablation.

    python3 runs/make_figs.py runs/concave/a3de [heightmap.png]

Writes <run>/figs/:
  timeline.png    distance / v_ratio / commanded speed vs sim time, state bands,
                  ESCAPE and ABORT markers taken from escape.csv
  traj.png        plan view on the height map: path, start, goal, ESCAPE anchor,
                  sampled virtual points, final pose
  snapshots.png   mid-run local views (fused cloud, sector TFSH, chosen path,
                  virtual point) sampled from debug/snapshot_*.pkl
  sectors.png     last snapshot: polar TFSH + N x M TFSI heat map
"""
import csv
import glob
import json
import math
import os
import pickle
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.colors import LinearSegmentedColormap

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
WORLD_PNG = {
    "valley": "heightmap_valley.png",
    "concave": "heightmap_concave.png",
    "slalom": "heightmap_slalom.png",
    "trap": "heightmap_trap.png",
}
OBSTACLE_JSON = os.path.join(HERE, "obstacle_tasks.json")
OBST_RECT = "#6d4c41"

TERRAIN = LinearSegmentedColormap.from_list(
    "terrain", ["#20232a", "#2c4a52", "#4f7a4a", "#a8a870", "#d9c9a3", "#f2ece0"])
STATE_COLORS = {
    "WARMUP": "#9aa0a6", "SPINUP": "#9aa0a6", "NAVIGATE": "#2f7d32",
    "LOW_FORCE": "#f9a825", "STALLED": "#c62828", "FAILED": "#6a1b9a",
    "ARRIVED": "#1565c0",
}


def load_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def f(x, d=float("nan")):
    try:
        return float(x)
    except (TypeError, ValueError):
        return d


def run_meta(run_dir):
    kv = {}
    p = os.path.join(run_dir, "meta.txt")
    if os.path.exists(p):
        for line in open(p):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                kv[k] = v
    return kv


def escape_events(run_dir):
    rows = load_csv(os.path.join(run_dir, "escape.csv"))
    out = []
    prev = None
    for r in rows:
        m = (r.get("mode") or "").strip()
        if m != prev:
            out.append((f(r.get("t")), m, (r.get("reason") or "").strip()))
            prev = m
    return out


def level_events(run_dir):
    """(t, level) whenever the nested escape level changes (V1.3)."""
    rows = load_csv(os.path.join(run_dir, "escape.csv"))
    out, prev = [], None
    for r in rows:
        try:
            lv = int(r.get("level") or 0)
        except (TypeError, ValueError):
            lv = 0
        if lv != prev:
            if lv > 0:
                out.append((f(r.get("t")), lv))
            prev = lv
    return out


# ---------------------------------------------------------------- timeline
def fig_timeline(run_dir, rows, out):
    if not rows:
        return
    t = np.array([f(r["t"]) for r in rows])
    d = np.array([f(r["dist"]) for r in rows])
    vr = np.array([f(r.get("v_ratio")) for r in rows])
    v = np.array([f(r.get("v")) for r in rows])
    st = [r.get("state", "") for r in rows]
    t0 = t[0]
    t = t - t0

    fig, ax = plt.subplots(4, 1, figsize=(10, 9.0), sharex=True,
                           constrained_layout=True)
    # state bands
    for a in ax:
        start = 0
        for k in range(1, len(st) + 1):
            if k == len(st) or st[k] != st[start]:
                a.axvspan(t[start], t[k - 1], color=STATE_COLORS.get(st[start], "#cccccc"),
                          alpha=0.18, lw=0)
                start = k

    ax[0].plot(t, d, "k", lw=1.2)
    ax[0].axhline(0.5, color="#2f7d32", ls="--", lw=0.8, label="goal tolerance 0.5 m")
    first = next((k for k in range(len(d)) if d[k] <= 0.5), None)
    if first is not None:
        ax[0].plot([t[first]], [d[first]], "o", color="#2f7d32", ms=6)
        ax[0].annotate(f"first arrival {t[first]:.1f}s / {d[first]:.3f}m",
                       (t[first], d[first]), textcoords="offset points",
                       xytext=(8, 18), fontsize=8, color="#2f7d32")
    ax[0].set_ylabel("distance to goal [m]")
    ax[0].legend(loc="upper right", fontsize=8)

    ax[1].plot(t, vr, color="#1565c0", lw=1.1, label="v_ratio (h of best path)")
    ax[1].axhline(0.05, color="#c62828", ls=":", lw=0.9, label="D1 threshold 0.05")
    ax[1].axhline(0.005, color="#8d6e63", ls=":", lw=0.9, label="deadlock 0.005")
    ax[1].set_ylabel("v_ratio")
    ax[1].set_ylim(-0.02, 1.02)
    ax[1].legend(loc="upper right", fontsize=8)

    ax[2].plot(t, v, color="#ef6c00", lw=1.1, label="requested speed v_cmd [m/s]")
    ax[2].set_ylabel("v [m/s]")
    ax[2].legend(loc="upper right", fontsize=8)

    for (te, mode, reason) in escape_events(run_dir):
        if te != te:      # nan
            continue
        for a in ax:
            a.axvline(te, color="#6a1b9a" if mode != "ABORT" else "#c62828", lw=1.0, ls="--")
        ax[0].annotate(mode, (te, ax[0].get_ylim()[1] * 0.92), fontsize=8,
                       color="#6a1b9a", rotation=90, va="top")

    # virtual-point approach (from the mid-run snapshots)
    vp_pts = []
    for snap in sorted(glob.glob(os.path.join(run_dir, "debug", "snapshot_*.pkl"))):
        try:
            d0 = pickle.load(open(snap, "rb"))
        except Exception:
            continue
        e = d0.get("escape") or {}
        vp = e.get("virtual_point")
        if vp and e.get("mode") == "ESCAPE":
            pose = np.asarray(d0.get("pose", [0, 0, 0, 0]), dtype=float)
            ddx, ddy = vp[0] - pose[0], vp[1] - pose[1]
            r = math.hypot(ddx, ddy)
            b = (math.atan2(ddy, ddx) - pose[3] + math.pi) % (2 * math.pi) - math.pi
            vp_pts.append((f(d0.get("stamp")) - t0, r, math.degrees(b)))
    if vp_pts:
        vt, vr_, vb = zip(*vp_pts)
        ax[3].plot(vt, vr_, "o-", color="#d81b60", lw=1.4, ms=5,
                   label="distance to virtual point [m]")
        ax[3].axhline(0.8, color="#2f7d32", ls="--", lw=0.9, label="vp_arrive 0.8 m")
        ax[3].set_ylabel("d(virtual point) [m]")
        ax2b = ax[3].twinx()
        ax2b.plot(vt, vb, "x", color="#5e35b1", ms=5, label="bearing error [deg]")
        ax2b.set_ylabel("bearing err [deg]", color="#5e35b1")
        ax2b.tick_params(axis="y", colors="#5e35b1")
        ax[3].legend(loc="upper right", fontsize=8)
    else:
        ax[3].plot(t, d, color="#d81b60", lw=1.0)
        ax[3].set_ylabel("d(virtual point) [m]")
        ax[3].text(0.02, 0.8, "no ESCAPE virtual point in this run",
                   transform=ax[3].transAxes, fontsize=8, color="#616161")
    ax[3].set_xlabel("simulation time [s]")

    for (tl, lv) in level_events(run_dir):
        if tl != tl:
            continue
        for a in ax:
            a.axvline(tl, color="#00838f", lw=0.9, ls=":")
        ax[0].annotate(f"L{lv}", (tl, ax[0].get_ylim()[1] * 0.80), fontsize=7,
                       color="#00838f")

    handles = [plt.Rectangle((0, 0), 1, 1, color=c, alpha=0.35) for c in
               (STATE_COLORS["NAVIGATE"], STATE_COLORS["STALLED"],
                STATE_COLORS["FAILED"], STATE_COLORS["ARRIVED"])]
    ax[2].legend(handles + ax[2].get_legend_handles_labels()[0],
                 ["NAVIGATE", "STALLED", "FAILED", "ARRIVED"] +
                 ax[2].get_legend_handles_labels()[1],
                 loc="lower right", fontsize=7, ncol=2)
    ax[0].set_title(f"{os.path.basename(os.path.dirname(run_dir))}/"
                    f"{os.path.basename(run_dir)}  (sim {t[-1]:.0f}s, final "
                    f"{d[-1]:.2f} m, {st[-1]})", fontsize=10)
    fig.savefig(out, dpi=130)
    plt.close(fig)


# -------------------------------------------------------------------- traj
def terrain(run_dir):
    world = run_dir.rstrip("/").split(os.sep)[-2]
    name = WORLD_PNG.get(world)
    if name is None:
        return None
    p = os.path.join(ROOT, "src", "ugv_gazebo", "worlds", name)
    if not os.path.exists(p):
        return None
    from PIL import Image
    a = np.asarray(Image.open(p).convert("L")).astype(float) / 255.0 * 4.0
    return a


def obstacles_of(world):
    """Static obstacles of a generated obstacle world (runs/obstacle_tasks.json)."""
    try:
        with open(OBSTACLE_JSON) as fh:
            spec = json.load(fh).get("note", {}).get(world, {})
    except (OSError, ValueError):
        return []
    return spec.get("items", [])


def draw_obstacles(ax, items):
    from matplotlib.patches import Circle, Rectangle
    for it in items:
        if not it:
            continue
        if it[0] == "box":
            _, x, y, z, sx, sy, sz, yaw = it
            ax.add_patch(Rectangle((x - sx / 2, y - sy / 2), sx, sy,
                                   color=OBST_RECT, alpha=0.9, zorder=2))
        elif it[0] == "cylinder":
            _, x, y, z, r, h = it
            ax.add_patch(Circle((x, y), r, color=OBST_RECT, alpha=0.9, zorder=2))


def fig_traj(run_dir, rows, out):
    if not rows:
        return
    x = np.array([f(r["x"]) for r in rows])
    y = np.array([f(r["y"]) for r in rows])
    t = np.array([f(r["t"]) for r in rows])
    d = np.array([f(r["dist"]) for r in rows])

    fig, ax = plt.subplots(figsize=(11.0, 6.2), constrained_layout=True)
    hm = terrain(run_dir)
    if hm is not None:
        ax.imshow(hm, extent=[-80, 80, -80, 80], origin="upper",
                  cmap=TERRAIN, vmin=float(np.nanmin(hm)),
                  vmax=max(float(np.nanmax(hm)), float(np.nanmin(hm)) + 1.0),
                  alpha=0.95)
        ax.contour(np.linspace(-80, 80, hm.shape[1]),
                   np.linspace(80, -80, hm.shape[0]), hm,
                   levels=np.linspace(float(np.nanmin(hm)) + 0.2,
                                      float(np.nanmax(hm)) - 0.2, 7),
                   colors="k", linewidths=0.25, alpha=0.30)
    world = run_dir.rstrip("/").split(os.sep)[-2]
    items = obstacles_of(world)
    if items:
        draw_obstacles(ax, items)
    x0, x1 = min(x.min(), 0), max(x.max(), 0)
    y0, y1 = min(y.min(), 0), max(y.max(), 0)
    ax.set_xlim(x0 - 3, x1 + 3)
    ymid = 0.5 * (y0 + y1)
    half = max(6.0, 0.5 * (y1 - y0) + 3.0)
    ax.set_ylim(ymid - half, ymid + half)

    sc = ax.scatter(x, y, c=t - t[0], s=5, cmap="plasma", zorder=3)
    plt.colorbar(sc, ax=ax, label="sim time [s]", shrink=0.75)

    goal = (f(rows[0].get("h0"), 0), 0)  # placeholder, replaced below
    gp = os.path.join(run_dir, "run.csv")
    with open(gp) as fh:
        first = next(csv.DictReader(fh))
    # goal is not in the CSV; recover it from a snapshot
    snaps = sorted(glob.glob(os.path.join(run_dir, "debug", "snapshot_*.pkl")))
    gx, gy = None, None
    vps, anchors = [], []
    for sp in snaps:
        try:
            d0 = pickle.load(open(sp, "rb"))
        except Exception:
            continue
        g = d0.get("goal")
        if g is not None:
            gx, gy = float(g[0]), float(g[1])
        e = d0.get("escape") or {}
        if e.get("virtual_point"):
            vps.append(tuple(e["virtual_point"]))
        if e.get("anchor"):
            anchors.append(tuple(e["anchor"]))

    ax.plot(x[0], y[0], "^", color="#2f7d32", ms=11, label="start", zorder=4)
    ax.plot(x[-1], y[-1], "X", color="#c62828", ms=12, label="end", zorder=4)
    if gx is not None:
        ax.plot(gx, gy, "*", color="#1565c0", ms=18, label="goal", zorder=4)
        ax.add_patch(plt.Circle((gx, gy), 0.5, fill=False, color="#1565c0", ls="--", lw=0.9))
    for a in anchors[:1]:
        ax.plot(a[0], a[1], "o", mfc="none", mec="#6a1b9a", ms=13,
                label="ESCAPE anchor", zorder=4)
    if vps:
        vx = [p[0] for p in vps]
        vy = [p[1] for p in vps]
        ax.plot(vx, vy, "D", color="#d81b60", ms=8, label="virtual points", zorder=5)
        for k, p in enumerate(vps):
            ax.annotate(f"V{k + 1}", p, textcoords="offset points", xytext=(5, 5),
                        fontsize=7, color="#d81b60")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_aspect("equal")
    ax.grid(alpha=0.15)
    st = rows[-1].get("state")
    ax.set_title(f"path (top view): {len(rows)} samples, {d[-1]:.2f} m to goal, {st}",
                 fontsize=10)
    ax.legend(loc="upper right", fontsize=7, framealpha=0.8)
    fig.savefig(out, dpi=130)
    plt.close(fig)


# --------------------------------------------------------------- snapshots
def fig_snapshots(run_dir, out, n=6):
    snaps = sorted(glob.glob(os.path.join(run_dir, "debug", "snapshot_*.pkl")))
    if not snaps:
        return
    if len(snaps) > n:
        idx = np.linspace(0, len(snaps) - 1, n).astype(int)
        snaps = [snaps[i] for i in idx]
    cols = 3 if len(snaps) > 4 else 2
    rows_n = int(math.ceil(len(snaps) / cols))
    fig, axes = plt.subplots(rows_n, cols, figsize=(4.4 * cols, 4.2 * rows_n),
                             constrained_layout=True, squeeze=False)
    for k, sp in enumerate(snaps):
        ax = axes[k // cols][k % cols]
        try:
            d = pickle.load(open(sp, "rb"))
        except Exception:
            ax.set_axis_off()
            continue
        cloud = np.asarray(d.get("cloud", []), dtype=float)
        if cloud.size:
            ax.scatter(cloud[:, 0], cloud[:, 1], s=0.6, c="#9e9e9e", alpha=0.5, lw=0)
        p = d.get("params", {}).get("a3d", {})
        rmin, rmax = p.get("r_min", 1.0), p.get("r_max", 6.0)
        ang = np.asarray(d.get("angles", []), dtype=float)
        h = np.asarray(d.get("h", []), dtype=float)
        for i, (a, hi) in enumerate(zip(ang, h)):
            if hi <= 0.01:
                continue
            ax.plot([rmin * math.cos(a), rmax * math.cos(a)],
                    [rmin * math.sin(a), rmax * math.sin(a)],
                    color=plt.cm.viridis(hi), lw=2.2, alpha=0.9, solid_capstyle="butt")
        bp = int(d.get("best_path", -1))
        if 0 <= bp < len(ang):
            a = ang[bp]
            ax.plot([0, rmax * math.cos(a)], [0, rmax * math.sin(a)],
                    color="#c62828", lw=1.2, ls="--")
            ax.annotate("best", (rmax * math.cos(a), rmax * math.sin(a)), fontsize=7,
                        color="#c62828")
        ax.add_patch(plt.Circle((0, 0), rmin, fill=False, color="#607d8b", lw=0.6, ls=":"))
        ax.add_patch(plt.Circle((0, 0), rmax, fill=False, color="#607d8b", lw=0.6))
        gb = f(d.get("goal_bearing"))
        if gb == gb:
            ax.annotate("", xy=(rmax * math.cos(gb), rmax * math.sin(gb)), xytext=(0, 0),
                        arrowprops=dict(arrowstyle="->", color="#1565c0", lw=1.4))
        e = d.get("escape") or {}
        vp = e.get("virtual_point")
        pose = np.asarray(d.get("pose", [0, 0, 0, 0]), dtype=float)
        if vp:
            dx, dy = vp[0] - pose[0], vp[1] - pose[1]
            c, s = math.cos(-pose[3]), math.sin(-pose[3])
            ax.plot(c * dx - s * dy, s * dx + c * dy, "D", color="#d81b60", ms=9)
        ax.plot(0, 0, "o", color="#212121", ms=5)
        ax.plot([0, 0.5], [0, 0], color="#212121", lw=1.2)
        lim = rmax + 1.0
        ax.set_xlim(-lim, lim)
        ax.set_ylim(-lim, lim)
        ax.set_aspect("equal")
        ax.grid(alpha=0.1)
        ax.set_xlabel("x_body [m]", fontsize=7)
        ax.set_ylabel("y_body [m]", fontsize=7)
        ax.tick_params(labelsize=6)
        ax.set_title(f"t={f(d.get('stamp')) - 0.0:.0f}s  {d.get('state')}  "
                     f"dist={f(d.get('dist')):.1f}m  vR={f(d.get('v_ratio')):.2f}\n"
                     f"h_max={np.nanmax(h) if len(h) else 0:.2f}  "
                     f"mode={e.get('mode', '-')}"
                     + (f" L{e['level']}" if e.get('level') else ""), fontsize=7.5)
    for k in range(len(snaps), rows_n * cols):
        axes[k // cols][k % cols].set_axis_off()
    fig.suptitle(f"mid-run snapshots: {os.path.basename(os.path.dirname(run_dir))}/"
                 f"{os.path.basename(run_dir)} (sector colour = TFSH h, red dashed = chosen path)",
                 fontsize=9)
    fig.savefig(out, dpi=120)
    plt.close(fig)


# ---------------------------------------------------------------- sectors
def fig_sectors(run_dir, out):
    snaps = sorted(glob.glob(os.path.join(run_dir, "debug", "snapshot_*.pkl")))
    if not snaps:
        return
    d = pickle.load(open(snaps[-1], "rb"))
    ang = np.asarray(d.get("angles", []), dtype=float)
    h = np.asarray(d.get("h", []), dtype=float)
    ti = np.asarray(d.get("ti", []), dtype=float)
    cnt = np.asarray(d.get("counts", []), dtype=float)
    if not len(ang):
        return
    fig = plt.figure(figsize=(10, 4.2), constrained_layout=True)
    ax1 = fig.add_subplot(1, 2, 1, projection="polar")
    ax1.bar(ang, h, width=2 * math.pi / len(ang) * 0.9, color=plt.cm.viridis(h),
            edgecolor="k", linewidth=0.3)
    ax1.set_title(f"TFSH h_i (last snapshot, t={f(d.get('stamp')):.0f}s)\n"
                  f"selected i={d.get('best_path')} theta={math.degrees(f(d.get('theta'))):+.0f} deg",
                  fontsize=9)
    ax1.set_ylim(0, 1.05)

    ax2 = fig.add_subplot(1, 2, 2)
    im = ax2.imshow(ti.T, origin="lower", aspect="auto", cmap="inferno",
                    extent=[-0.5, len(ang) - 0.5, 0.5, ti.shape[1] + 0.5])
    plt.colorbar(im, ax=ax2, label="TFSI per cell")
    ax2.set_xlabel("sector i")
    ax2.set_ylabel("radial cell k (1 m each)")
    bad = np.argwhere(np.asarray(d.get("first_bad", [])) < ti.shape[1])
    ax2.set_title("TFSI heat map (black x = first non-traversable cell)", fontsize=9)
    for i, k in bad:
        ax2.plot(i, k + 1, "x", color="w", ms=4)
    fig.savefig(out, dpi=130)
    plt.close(fig)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    run_dir = sys.argv[1].rstrip("/")
    fig_dir = os.path.join(run_dir, "figs")
    os.makedirs(fig_dir, exist_ok=True)
    rows = load_csv(os.path.join(run_dir, "run.csv"))
    if not rows:
        print(f"{run_dir}: no run.csv")
        return 1
    fig_timeline(run_dir, rows, os.path.join(fig_dir, "timeline.png"))
    fig_traj(run_dir, rows, os.path.join(fig_dir, "traj.png"))
    fig_snapshots(run_dir, os.path.join(fig_dir, "snapshots.png"))
    fig_sectors(run_dir, os.path.join(fig_dir, "sectors.png"))
    print(f"{run_dir}: figures in {fig_dir}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
