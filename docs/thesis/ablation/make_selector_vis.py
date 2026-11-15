#!/usr/bin/env python3
"""E2 four-group selector ablation figures on a3d_trap.sdf.

Groups: a3d (baseline), greedy, random, sa (A3D-E with rear_point=false).
Produces under figures/selector_trap/:
  tfsf_<run>.png        TFSH/TFSF heatmap + polar (via plot_debug)
  slam_<run>.png        single lidar frame vs fused SSLAM cloud
  cell_<run>.png        lambda*TI cell attraction
  virtual_<run>.png     h_i polar + real goal + virtual sector (escape runs)
  path3d_<run>.png      terrain + true-odometry trajectory
  comparison.png        four 2D trajectories + final-error table
"""
from pathlib import Path
import pickle

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

from a3d_nav.plot_debug import plot_tfsf

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data' / 'selector_trap'
FIG = HERE / 'figures' / 'selector_trap'
WORLDS = HERE.parents[2] / 'src' / 'ugv_gazebo' / 'worlds'
FIG.mkdir(parents=True, exist_ok=True)
GOAL = (22.0, 0.0)
HEIGHTMAP = 'heightmap_trap.png'
RUNS = ['a3d', 'greedy', 'random', 'sa', 'v12']


def load_snapshots(run):
    return sorted((DATA / run / 'debug').glob('snapshot_*.pkl'))


def pick_snapshot(run):
    snaps = load_snapshots(run)
    if not snaps:
        return None
    if run == 'a3d':
        return pickle.load(open(snaps[-1], 'rb'))
    for p in snaps:
        d = pickle.load(open(p, 'rb'))
        if (d.get('escape') or {}).get('mode') == 'ESCAPE':
            return d
    return pickle.load(open(snaps[-1], 'rb'))


def terrain():
    return np.array(Image.open(WORLDS / HEIGHTMAP)).astype(float) / 255 * 4


def path3d(run):
    csv = DATA / f'{run}.csv'
    if not csv.exists() or csv.stat().st_size < 100:
        return
    d = np.genfromtxt(csv, delimiter=',', names=True, dtype=None, encoding='utf-8')
    img = terrain()
    x0, x1, y0, y1 = -2.0, 24.0, -14.0, 14.0
    ix0 = int((x0 + 80) / 160 * (img.shape[1] - 1)); ix1 = int((x1 + 80) / 160 * (img.shape[1] - 1))
    iy0 = int((80 - y1) / 160 * (img.shape[0] - 1)); iy1 = int((80 - y0) / 160 * (img.shape[0] - 1))
    sub = img[iy0:iy1 + 1, ix0:ix1 + 1]; zz = sub[::2, ::2]
    xx = np.linspace(x0, x1, zz.shape[1]); yy = np.linspace(y1, y0, zz.shape[0])
    X, Y = np.meshgrid(xx, yy)
    fig = plt.figure(figsize=(10, 6), constrained_layout=True)
    ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    ax.plot_surface(X, Y, zz, cmap='terrain', vmin=0, vmax=4,
                    linewidth=0, alpha=.95, rstride=1, cstride=1)
    px = np.clip(((d['x'] + 80) / 160 * (img.shape[1] - 1)).astype(int), 0, img.shape[1] - 1)
    py = np.clip(((80 - d['y']) / 160 * (img.shape[0] - 1)).astype(int), 0, img.shape[0] - 1)
    pz = img[py, px] + .25
    ax.plot(d['x'], d['y'], pz, color='red', lw=2.2, label='trajectory', zorder=20)
    ax.scatter([d['x'][0]], [d['y'][0]], [pz[0]], c='lime', s=70, marker='o',
               edgecolors='k', label='start', zorder=21)
    ax.scatter([GOAL[0]], [GOAL[1]], [img[py[-1], px[-1]] + .35], c='yellow',
               s=160, marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(.4, 3.6)
    ax.set_box_aspect((1.8, 1.0, .45)); ax.view_init(elev=32, azim=-62)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'a3d_trap / {run} — path '
                 f'{np.hypot(np.diff(d["x"]), np.diff(d["y"])).sum():.1f} m, '
                 f'final {d["dist"][-1]:.2f} m ({d["state"][-1]})', fontsize=9)
    fig.savefig(FIG / f'path3d_{run}.png', dpi=180, bbox_inches='tight')
    plt.close(fig)


def cell_figure(d, run):
    ti = np.asarray(d['ti'])
    att = np.asarray(d['lam'])[:, None] * ti
    ap = np.degrees(np.asarray(d['angles']))
    p = d['params']['a3d']
    r0, cs = float(p['r_min']), float(p['cell_size'])
    fig, ax = plt.subplots(figsize=(7.2, 9), constrained_layout=True)
    im = ax.imshow(att, origin='lower', aspect='auto', cmap='viridis', vmin=0, vmax=2)
    ax.set_xticks(range(ti.shape[1]))
    ax.set_xticklabels([f'{r0 + (k + .5) * cs:.1f}' for k in range(ti.shape[1])])
    step = max(1, len(ap) // 12)
    ax.set_yticks(range(0, len(ap), step))
    ax.set_yticklabels([f'{i} ({ap[i]:.0f}°)' for i in range(0, len(ap), step)])
    ax.set_xlabel('radial cell centre [m]'); ax.set_ylabel('sector (angle)')
    ax.set_title(f'Cell attraction λ·TI — selector_trap / {run}\n'
                 f'pose=({d["pose"][0]:.1f},{d["pose"][1]:.1f})', fontsize=9)
    fig.colorbar(im, ax=ax, shrink=.8, label='λ·TI')
    fig.savefig(FIG / f'cell_{run}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def slam_figure(d, run):
    scan, cloud = np.asarray(d['scan']), np.asarray(d['cloud'])
    fig = plt.figure(figsize=(12, 5), constrained_layout=True)
    for k, (pts, title) in enumerate([(scan, 'single lidar frame'),
                                      (cloud, 'fused local map (SSLAM)')]):
        ax = fig.add_subplot(1, 2, k + 1, projection='3d')
        idx = np.linspace(0, len(pts) - 1, min(4500, len(pts))).astype(int)
        q = pts[idx]
        sc = ax.scatter(q[:, 0], q[:, 1], q[:, 2], c=q[:, 2], s=2,
                        cmap='viridis', linewidths=0)
        ax.scatter([0], [0], [0], c='red', s=30, marker='^')
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
        ax.set_title(f'{title}\n{len(pts)} points', fontsize=9)
        ax.view_init(elev=28, azim=-58); ax.set_box_aspect((1, 1, .35))
    cb = fig.colorbar(sc, ax=fig.axes, shrink=.65); cb.set_label('z [m]')
    fig.suptitle(f'Local SSLAM — selector_trap / {run} '
                 f'(pose {d["pose"][0]:.1f},{d["pose"][1]:.1f})', fontsize=11)
    fig.savefig(FIG / f'slam_{run}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def virtual_figure(d, run):
    esc = d.get('escape') or {}
    if not esc:
        return
    h, angles = np.asarray(d['h']), np.asarray(d['angles'])
    real = int(esc.get('real_goal_sector', -1))
    virt = int(esc.get('virtual_sector', -1))
    best = int(d['best_path'])
    fig = plt.figure(figsize=(7.4, 7.6), constrained_layout=True)
    ax = fig.add_subplot(111, projection='polar')
    ax.bar(angles, np.maximum(h, 0), width=2 * np.pi / len(angles) * .92,
           color=plt.cm.viridis(np.clip(h, 0, 1)), edgecolor='k', linewidth=.3, alpha=.9)
    ax.set_ylim(0, 1.05)
    if real >= 0:
        ax.arrow(angles[real], 0, 0, .98, color='red', lw=2.2,
                 head_width=.08, alpha=.9, zorder=10)
        ax.text(angles[real], 1.02, 'goal', color='red', fontsize=8,
                ha='center', va='bottom')
    if virt >= 0:
        ax.arrow(angles[virt], 0, 0, .62, color='magenta', lw=2.8,
                 head_width=.10, alpha=.95, zorder=11)
        ax.text(angles[virt] + .1, .66, 'virtual', color='magenta', fontsize=8)
    if best >= 0:
        ax.plot([angles[best]], [.12], marker='o', ms=7, color='cyan',
                markeredgecolor='k', zorder=12)
    ax.set_title(f'selector_trap / {run}: {esc.get("mode", "")}\n'
                 f't={d["stamp"]:.1f}s, {esc.get("reason", "")}', fontsize=9)
    ax.set_theta_zero_location('E'); ax.set_theta_direction(1)
    fig.suptitle(f'A3D-E virtual sector — {run} '
                 '(h_i bars; red=goal, magenta=virtual, cyan=selected path)', fontsize=9)
    fig.savefig(FIG / f'virtual_{run}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def comparison():
    img = terrain()
    fig, ax = plt.subplots(figsize=(9, 6.5), constrained_layout=True)
    ax.imshow(img, extent=(-80, 80, -80, 80), origin='upper', cmap='terrain', vmin=0, vmax=4)
    colors = {'a3d': 'black', 'greedy': 'C0', 'random': 'C1', 'sa': 'C2', 'v12': 'C3'}
    rows = []
    for run in RUNS:
        csv = DATA / f'{run}.csv'
        if not csv.exists() or csv.stat().st_size < 100:
            continue
        d = np.genfromtxt(csv, delimiter=',', names=True, dtype=None, encoding='utf-8')
        ax.plot(d['x'], d['y'], color=colors.get(run, 'C3'), lw=1.4, label=run)
        plen = np.hypot(np.diff(d['x']), np.diff(d['y'])).sum()
        rows.append((run, plen, float(d['dist'][-1]), str(d['state'][-1]),
                     float(d['t'][-1])))
    ax.scatter([0], [0], c='lime', s=60, marker='o', edgecolors='k', zorder=8)
    ax.scatter([GOAL[0]], [GOAL[1]], c='yellow', s=180, marker='*',
               edgecolors='k', zorder=8)
    ax.set_xlim(-2, 24); ax.set_ylim(-14, 14); ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title('E2 selector ablation + V1.2 point chain on a3d_trap.sdf')
    ax.legend(fontsize=8); ax.grid(alpha=.3)
    txt = 'run        path[m]  final[m]  state     t[s]\n'
    for r in rows:
        txt += f'{r[0]:10s} {r[1]:7.1f}  {r[2]:7.2f}  {r[3]:9s} {r[4]:6.1f}\n'
    fig.text(0.02, 0.02, txt, family='monospace', fontsize=7.5, va='bottom')
    fig.savefig(FIG / 'comparison.png', dpi=170, bbox_inches='tight')
    plt.close(fig)
    print(txt)


def main():
    for run in RUNS:
        d = pick_snapshot(run)
        if d is not None:
            plot_tfsf(d, str(FIG / f'tfsf_{run}.png'))
            cell_figure(d, run)
            slam_figure(d, run)
            virtual_figure(d, run)
        path3d(run)
    comparison()
    print('saved to', FIG)


if __name__ == '__main__':
    main()
