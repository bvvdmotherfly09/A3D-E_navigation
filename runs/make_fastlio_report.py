#!/usr/bin/env python3
"""FAST-LIO A3D-E run report: 3D trajectory, key frames, summary.

    python3 runs/make_fastlio_report.py \
        --run runs/fastlio_eval/obst_boulder/a3de \
        --run runs/fastlio_eval/obst_corridor/a3de \
        --out runs/fastlio_eval/figures

Writes per run:
  traj3d_<name>.png     3D path (terrain/obstacles), start/goal, escape anchors
  keyframes_<name>.png  3 x 3D local map + sector TFSH + chosen heading
  tfsf_<name>.png       (if run_debug exists) radial TFSF heatmap of a key frame
and one summary.png with all top-down trajectories.
"""
from __future__ import annotations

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
from matplotlib.colors import Normalize
from mpl_toolkits.mplot3d.art3d import Line3DCollection, Poly3DCollection
from PIL import Image

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)
from gen_obstacle_worlds import OBSTACLES  # noqa: E402

OBST_COLOR = "#6d4c41"
TERRAIN_PNG = {
    "a3d_course": "heightmap_a3d.png",
    "a3d_rolling": "heightmap_rolling.png",
    "a3d_valley": "heightmap_valley.png",
    "a3d_slalom": "heightmap_slalom.png",
    "a3d_concave": "heightmap_concave.png",
    "a3d_trap": "heightmap_trap.png",
}


# --------------------------------------------------------------------------- #
def fnum(v, default=float("nan")):
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def load_csv(path):
    if not os.path.exists(path):
        return []
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_snapshots(run_dir):
    out = []
    for p in sorted(glob.glob(os.path.join(run_dir, "debug", "snapshot_*.pkl"))):
        try:
            with open(p, "rb") as fh:
                out.append(pickle.load(fh))
        except Exception:
            pass
    return out


def meta(run_dir):
    kv = {}
    p = os.path.join(run_dir, "meta.txt")
    if os.path.exists(p):
        for line in open(p):
            if "=" in line:
                k, v = line.strip().split("=", 1)
                kv[k] = v
    return kv


def truth_series(run_dir):
    rows = load_csv(os.path.join(run_dir, "truth.csv"))
    if not rows:
        return None
    rows = [r for r in rows if r.get("src") == "true"]
    if not rows:
        return None
    rows.sort(key=lambda r: fnum(r["stamp"], 0.0))
    return dict(t=np.array([fnum(r["stamp"]) for r in rows]),
                x=np.array([fnum(r["x"]) for r in rows]),
                y=np.array([fnum(r["y"]) for r in rows]),
                yaw=np.array([fnum(r["yaw"]) for r in rows]))


def pose_errors(d, tr):
    """Nearest-in-time LIO vs truth position error."""
    if tr is None or len(tr["t"]) == 0:
        return None
    errs = []
    for i in range(len(d["t"])):
        j = int(np.argmin(np.abs(tr["t"] - d["t"][i])))
        if abs(tr["t"][j] - d["t"][i]) > 0.15:
            continue
        errs.append(math.hypot(d["x"][i] - tr["x"][j],
                               d["y"][i] - tr["y"][j]))
    if not errs:
        return None
    return float(np.mean(errs)), float(np.max(errs)), len(errs)


def world_name(run_dir, m):
    w = m.get("world", "")
    return os.path.splitext(os.path.basename(w))[0] if w else ""


def trajectory(run_dir):
    rows = load_csv(os.path.join(run_dir, "run.csv"))
    if not rows:
        return None
    x = np.array([fnum(r["x"]) for r in rows])
    y = np.array([fnum(r["y"]) for r in rows])
    t = np.array([fnum(r["t"]) for r in rows])
    z = np.array([fnum(r.get("z", 0.0), 0.0) for r in rows])
    st = [r.get("state", "") for r in rows]
    dist = np.array([fnum(r["dist"]) for r in rows])
    return dict(rows=rows, x=x, y=y, z=z, t=t, state=st, dist=dist)


def terrain_height(name, x, y):
    png = TERRAIN_PNG.get(name)
    if not png:
        return np.zeros_like(np.asarray(x, dtype=float))
    p = os.path.join(ROOT, "src", "ugv_gazebo", "worlds", png)
    if not os.path.exists(p):
        return np.zeros_like(np.asarray(x, dtype=float))
    img = np.asarray(Image.open(p).convert("L"), dtype=float)
    n = img.shape[0]
    x = np.asarray(x, dtype=float)
    y = np.asarray(y, dtype=float)
    col = np.clip(np.rint((x / 160.0 + 0.5) * (n - 1)).astype(int), 0, n - 1)
    row = np.clip(np.rint((0.5 - y / 160.0) * (n - 1)).astype(int), 0, n - 1)
    return img[row, col] / 255.0 * 4.0


# --------------------------------------------------------------------------- #
def draw_obstacles(ax, name):
    spec = OBSTACLES.get(name)
    if not spec:
        return
    for item in spec["items"]:
        if item[0] == "box":
            _, cx, cy, cz, sx, sy, sz, yaw = item
            # 8 corners in the box frame
            c, s = math.cos(yaw), math.sin(yaw)
            dx, dy, dz = sx / 2, sy / 2, sz / 2
            base = np.array([[-dx, -dy, -dz], [dx, -dy, -dz], [dx, dy, -dz],
                             [-dx, dy, -dz], [-dx, -dy, dz], [dx, -dy, dz],
                             [dx, dy, dz], [-dx, dy, dz]])
            pts = np.empty_like(base)
            pts[:, 0] = c * base[:, 0] - s * base[:, 1] + cx
            pts[:, 1] = s * base[:, 0] + c * base[:, 1] + cy
            pts[:, 2] = base[:, 2] + cz
            faces = [[0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6],
                     [3, 0, 4, 7], [4, 5, 6, 7], [0, 3, 2, 1]]
            poly = Poly3DCollection([pts[i] for i in faces], alpha=0.55,
                                    facecolor=OBST_COLOR, edgecolor="#3e2723",
                                    linewidth=0.4)
            ax.add_collection3d(poly)
        elif item[0] == "cylinder":
            _, cx, cy, cz, r, h = item
            th = np.linspace(0, 2 * np.pi, 28)
            zz = np.linspace(cz - h / 2, cz + h / 2, 2)
            th, zz = np.meshgrid(th, zz)
            ax.plot_surface(cx + r * np.cos(th), cy + r * np.sin(th), zz,
                            color=OBST_COLOR, alpha=0.55, linewidth=0,
                            antialiased=True, shade=True)
            ax.plot(cx + r * np.cos(th[0]), cy + r * np.sin(th[0]),
                    [cz + h / 2] * th.shape[1], color="#3e2723", lw=0.6)


def draw_terrain(ax, name, xmin, xmax, ymin, ymax):
    if name not in TERRAIN_PNG:
        return
    gx = np.linspace(xmin, xmax, 60)
    gy = np.linspace(ymin, ymax, 60)
    GX, GY = np.meshgrid(gx, gy)
    GZ = terrain_height(name, GX, GY)
    ax.plot_surface(GX, GY, GZ, cmap="gist_earth", alpha=0.55,
                    linewidth=0, antialiased=True, vmin=0, vmax=4, shade=True)


# --------------------------------------------------------------------------- #
def fig_traj3d(run_dir, out, title=None):
    d = trajectory(run_dir)
    if d is None:
        return
    m = meta(run_dir)
    name = world_name(run_dir, m)
    x, y, z, t = d["x"], d["y"], d["z"], d["t"]
    ground = terrain_height(name, x, y)
    zz = ground + 0.10 + 0.02

    fig = plt.figure(figsize=(11, 8))
    ax = fig.add_subplot(111, projection="3d")
    draw_terrain(ax, name, x.min() - 4, x.max() + 4, y.min() - 4, y.max() + 4)
    draw_obstacles(ax, name)

    pts = np.column_stack([x, y, zz]).reshape(-1, 1, 3)
    segs = np.concatenate([pts[:-1], pts[1:]], axis=1)
    lc = Line3DCollection(segs, cmap="plasma", linewidth=2.6)
    lc.set_array(t[:-1])
    ax.add_collection3d(lc)

    snaps = load_snapshots(run_dir)
    goal = next((s.get("goal") for s in snaps if "goal" in s), None)
    tr = truth_series(run_dir)
    final_true = float("nan")
    if tr is not None:
        zt = terrain_height(name, tr["x"], tr["y"]) + 0.08
        ax.plot(tr["x"], tr["y"], zt, "k--", lw=1.3, alpha=0.9,
                label="ground truth")
        if goal is not None:
            final_true = float(math.hypot(goal[0] - tr["x"][-1],
                                          goal[1] - tr["y"][-1]))
    ax.scatter([x[0]], [y[0]], [zz[0]], marker="^", s=110, c="#2f7d32",
               depthshade=False, label="start")
    ax.scatter([x[-1]], [y[-1]], [zz[-1]], marker="X", s=130, c="#c62828",
               depthshade=False, label="end")

    # goal + escape points from snapshots
    if goal is not None:
        gz = float(terrain_height(name, [goal[0]], [goal[1]])[0]) + 0.15
        ax.scatter([goal[0]], [goal[1]], [gz], marker="*", s=230, c="#1565c0",
                   depthshade=False, label="goal")
    anchors = [s["escape"]["anchor"] for s in snaps
               if "escape" in s and s["escape"].get("anchor")]
    vps = [s["escape"]["virtual_point"] for s in snaps
           if "escape" in s and s["escape"].get("virtual_point")]
    if anchors:
        ax.scatter([a[0] for a in anchors], [a[1] for a in anchors],
                   [0.25] * len(anchors), marker="s", s=70, c="#6a1b9a",
                   depthshade=False, label="ESCAPE anchor")
    if vps:
        ax.scatter([v[0] for v in vps], [v[1] for v in vps],
                   [0.3] * len(vps), marker="D", s=55, c="#d81b60",
                   depthshade=False, label="virtual point")

    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_zlabel("z [m]")
    ax.view_init(elev=32, azim=-62)
    ax.set_box_aspect((max(x.max() - x.min(), 6),
                       max(y.max() - y.min(), 6), 4))
    path_len = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
    final = d["dist"][-1] if len(d["dist"]) else float("nan")
    st = d["state"][-1] if d["state"] else ""
    ttl = title or f"{name} / {m.get('arm', '')}"
    extra = "" if not np.isfinite(final_true) else f", true {final_true:.2f} m"
    ax.set_title(f"{ttl}\npath {path_len:.2f} m, final {final:.2f} m{extra}, "
                 f"{st}, t={t[-1]-t[0]:.1f} s", fontsize=11)
    ax.legend(loc="upper left", fontsize=8)
    fig.tight_layout()
    fig.savefig(out, dpi=180)
    plt.close(fig)


# --------------------------------------------------------------------------- #
def fig_keyframes(run_dir, out, n=3):
    snaps = load_snapshots(run_dir)
    if not snaps:
        return
    # prefer snapshots that include an escape, then spread over the run
    idxs = []
    if len(snaps) <= n:
        idxs = list(range(len(snaps)))
    else:
        esc = [i for i, s in enumerate(snaps)
               if s.get("escape", {}).get("mode") == "ESCAPE"]
        picks = [0, len(snaps) // 2, len(snaps) - 1]
        for i in esc[:1] + esc[len(esc) // 2:len(esc) // 2 + 1]:
            picks.append(i)
        seen = []
        for i in picks:
            if i not in seen and 0 <= i < len(snaps):
                seen.append(i)
        idxs = seen[:n]
    m = meta(run_dir)
    name = world_name(run_dir, m)

    fig = plt.figure(figsize=(6.2 * len(idxs), 5.6))
    for k, i in enumerate(idxs):
        s = snaps[i]
        ax = fig.add_subplot(1, len(idxs), k + 1, projection="3d")
        cloud = s.get("cloud", np.empty((0, 3)))
        if len(cloud):
            c = cloud
            # grey cloud (by height) so the TFSH colours (h) stay readable
            ax.scatter(c[:, 0], c[:, 1], c[:, 2], c=c[:, 2], cmap="Blues",
                       vmin=-0.3, vmax=1.5, s=9.0, alpha=0.85,
                       linewidths=0, depthshade=False)
        h = s.get("h", np.zeros(0))
        angles = s.get("angles", np.zeros(0))
        if len(h) and len(angles) == len(h):
            cmap = plt.get_cmap("RdYlGn")
            for a, hv in zip(angles, h):
                ax.plot([0.6 * math.cos(a), 6.0 * math.cos(a)],
                        [0.6 * math.sin(a), 6.0 * math.sin(a)],
                        [0.02, 0.02], color=cmap(float(np.clip(hv, 0, 1))),
                        lw=1.6, alpha=0.9)
        th = float(s.get("theta", 0.0))
        ax.plot([0, 5.5 * math.cos(th)], [0, 5.5 * math.sin(th)], [0.06, 0.06],
                color="#d50000", lw=3.0, label="chosen")
        ax.scatter([0], [0], [0.15], c="#111111", s=45, marker="o",
                   depthshade=False)
        ax.set_xlim(-6.5, 6.5)
        ax.set_ylim(-6.5, 6.5)
        ax.set_zlim(-0.4, 1.4)
        ax.set_box_aspect((2, 2, 0.45))
        ax.view_init(elev=28, azim=-60)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        pose = s.get("pose", [0, 0, 0, 0])
        st = s.get("state", "")
        esc = s.get("escape", {}).get("mode", "")
        ax.set_title(f"#{i}  t={float(s.get('stamp', 0)):.1f} s  "
                     f"d={float(s.get('dist', 0)):.1f} m  {st}"
                     + (f" / {esc}" if esc else ""), fontsize=9)
    fig.suptitle(f"{name}: local map + sector TFSH + chosen path", fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=180)
    plt.close(fig)


# --------------------------------------------------------------------------- #
def fig_tfsf(run_dir, out, n=3):
    """Polar TFSH / TFSF of the key frames (clearer than the 3D rays)."""
    snaps = load_snapshots(run_dir)
    if not snaps:
        return
    idxs = [0, len(snaps) // 2, len(snaps) - 1] if len(snaps) > n else list(range(len(snaps)))
    esc = [i for i, s in enumerate(snaps)
           if s.get("escape", {}).get("mode") == "ESCAPE"]
    idxs = (idxs + esc[:1])[:n]
    m = meta(run_dir)
    name = world_name(run_dir, m)
    fig = plt.figure(figsize=(5.0 * len(idxs), 4.8))
    cmap = plt.get_cmap("RdYlGn")
    for k, i in enumerate(idxs):
        s = snaps[i]
        ax = fig.add_subplot(1, len(idxs), k + 1, projection="polar")
        h = np.asarray(s.get("h", []), dtype=float)
        ang = np.asarray(s.get("angles", []), dtype=float)
        if len(h) and len(ang) == len(h):
            ax.bar(ang, h, width=1.9 * np.pi / len(h),
                   color=[cmap(float(np.clip(v, 0, 1))) for v in h],
                   alpha=0.85, edgecolor="none", label="TFSH h_i")
            att = np.asarray(s.get("attraction", []), dtype=float)
            if len(att) == len(ang) and np.isfinite(att).any():
                a = att / max(np.nanmax(att), 1e-9)
                ax.plot(ang, a, color="k", lw=1.2, label="TFSF (norm.)")
        gb = float(s.get("goal_bearing", 0.0))
        ax.plot([gb, gb], [0, 1.05], color="#1565c0", ls="--", lw=1.4,
                label="goal bearing")
        th = float(s.get("theta", 0.0))
        ax.plot([th, th], [0, 1.05], color="#d50000", lw=3.0, label="chosen")
        ax.set_ylim(0, 1.05)
        ax.set_theta_zero_location("E")
        ax.set_theta_direction(1)
        ax.set_rticks([0.25, 0.5, 0.75, 1.0])
        ax.tick_params(labelsize=7)
        ax.set_title(f"#{i} t={float(s.get('stamp', 0)):.0f}s "
                     f"d={float(s.get('dist', 0)):.1f}m {s.get('state', '')}",
                     fontsize=9, pad=14)
        if k == 0:
            ax.legend(loc="lower left", bbox_to_anchor=(-0.15, -0.12), fontsize=7)
    fig.suptitle(f"{name}: A3D TFSH (24 sectors) + TFSF and chosen heading",
                 fontsize=12)
    fig.tight_layout()
    fig.savefig(out, dpi=180)
    plt.close(fig)


# --------------------------------------------------------------------------- #
def fig_summary(runs, out):
    fig, axes = plt.subplots(1, len(runs), figsize=(5.4 * len(runs), 5.0))
    if len(runs) == 1:
        axes = [axes]
    for ax, run_dir in zip(axes, runs):
        d = trajectory(run_dir)
        if d is None:
            ax.set_axis_off()
            continue
        m = meta(run_dir)
        name = world_name(run_dir, m)
        ax.plot(d["x"], d["y"], color="#1565c0", lw=2.0, label="LIO")
        tr = truth_series(run_dir)
        if tr is not None:
            ax.plot(tr["x"], tr["y"], "k--", lw=1.2, label="truth")
        ax.scatter([d["x"][0]], [d["y"][0]], marker="^", s=80, c="#2f7d32")
        ax.scatter([d["x"][-1]], [d["y"][-1]], marker="X", s=90, c="#c62828")
        draw_obstacles_2d(ax, name)
        snaps = load_snapshots(run_dir)
        goal = next((s.get("goal") for s in snaps if "goal" in s), None)
        if goal is not None:
            ax.scatter([goal[0]], [goal[1]], marker="*", s=180, c="#1565c0")
        ax.set_aspect("equal", adjustable="datalim")
        ax.grid(alpha=0.25)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        st = d["state"][-1] if d["state"] else ""
        extra = ""
        if tr is not None and len(tr["t"]):
            # goal from the snapshot, else the task default
            g = goal if goal is not None else (12.0, 0.0)
            ft = math.hypot(g[0] - tr["x"][-1], g[1] - tr["y"][-1])
            extra = f", true {ft:.2f} m"
        ax.set_title(f"{name}\nfinal {d['dist'][-1]:.2f} m{extra}, {st}",
                     fontsize=10)
    fig.tight_layout()
    fig.savefig(out, dpi=180)
    plt.close(fig)


def draw_obstacles_2d(ax, name):
    spec = OBSTACLES.get(name)
    if not spec:
        return
    from matplotlib.patches import Circle, Rectangle
    for item in spec["items"]:
        if item[0] == "box":
            _, cx, cy, cz, sx, sy, sz, yaw = item
            ax.add_patch(Rectangle((cx - sx / 2, cy - sy / 2), sx, sy,
                                   angle=math.degrees(yaw), color=OBST_COLOR,
                                   alpha=0.75))
        else:
            _, cx, cy, cz, r, h = item
            ax.add_patch(Circle((cx, cy), r, color=OBST_COLOR, alpha=0.75))


# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", action="append", required=True)
    ap.add_argument("--out", required=True)
    ap.add_argument("--nkeys", type=int, default=3)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)
    for run_dir in args.run:
        base = os.path.join(ROOT, "runs", "fastlio_eval")
        if os.path.commonpath([os.path.abspath(run_dir), base]) == base:
            name = os.path.relpath(run_dir, base)
        else:  # e.g. runs/latest_eval/<map>/<arm>
            name = (os.path.basename(os.path.dirname(run_dir.rstrip('/')))
                    + "/" + os.path.basename(run_dir.rstrip('/')))
        tag = name.replace("/", "_")
        fig_traj3d(run_dir, os.path.join(args.out, f"traj3d_{tag}.png"))
        fig_keyframes(run_dir, os.path.join(args.out, f"keyframes_{tag}.png"),
                      n=args.nkeys)
        fig_tfsf(run_dir, os.path.join(args.out, f"tfsf_{tag}.png"),
                 n=args.nkeys)
        print("wrote", tag)
    fig_summary(args.run, os.path.join(args.out, "summary.png"))
    lines = ["# FAST-LIO A3D-E runs", "",
             "| run | state | final LIO [m] | final truth [m] | ATE mean [m] | ATE max [m] | sim time [s] |",
             "| --- | --- | ---: | ---: | ---: | ---: | ---: |"]
    for run_dir in args.run:
        d = trajectory(run_dir)
        if d is None:
            continue
        m = meta(run_dir)
        name = os.path.relpath(run_dir, os.path.join(ROOT, "runs"))
        tr = truth_series(run_dir)
        err = pose_errors(d, tr)
        goal = None
        for sn in load_snapshots(run_dir):
            if "goal" in sn:
                goal = sn["goal"]
                break
        ft = float("nan")
        if tr is not None and goal is not None:
            ft = math.hypot(goal[0] - tr["x"][-1], goal[1] - tr["y"][-1])
        lines.append(
            f"| {name} | {d['state'][-1] if d['state'] else ''} | "
            f"{d['dist'][-1]:.2f} | {ft:.2f} | "
            f"{err[0]:.2f} | {err[1]:.2f} | {d['t'][-1]-d['t'][0]:.1f} |"
            if err else
            f"| {name} | {d['state'][-1] if d['state'] else ''} | "
            f"{d['dist'][-1]:.2f} | {ft:.2f} | - | - | {d['t'][-1]-d['t'][0]:.1f} |")
    with open(os.path.join(args.out, "SUMMARY.md"), "w") as fh:
        fh.write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
