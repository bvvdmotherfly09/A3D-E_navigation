#!/usr/bin/env python3
"""Paper figures for the true-odometry concave bypass attempt.

Produces, under figures/bypass/:
  cell_a3d.png / cell_a3de.png          lambda*TI sector x cell heatmap
  slam_a3d.png / slam_a3de.png          single lidar frame vs fused SSLAM cloud
  virtual_target_a3de.png               h_i polar, real goal vs escape virtual sector
  path3d_a3d.png / path3d_a3de.png      terrain + true-odometry trajectory

The data comes from data/concave_26_bypass (spawn_z=2.75, /odom_true,
stability envelope 20/12/10, A3D-E rear-hemisphere escape).
"""
from pathlib import Path
import pickle

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data' / 'concave_26_bypass'
FIG = HERE / 'figures' / 'bypass'
WORLDS = HERE.parents[2] / 'src' / 'ugv_gazebo' / 'worlds'
FIG.mkdir(parents=True, exist_ok=True)


def load(path):
    with open(path, 'rb') as f:
        return pickle.load(f)


def cell_figure(d, name):
    ti = np.asarray(d['ti'])
    lam = np.asarray(d['lam'])
    att = lam[:, None] * ti
    ap = np.degrees(np.asarray(d['angles']))
    m = ti.shape[1]
    p = d['params']['a3d']
    r0, cs = float(p['r_min']), float(p['cell_size'])
    fig, ax = plt.subplots(figsize=(7.2, 9), constrained_layout=True)
    im = ax.imshow(att, origin='lower', aspect='auto', cmap='viridis', vmin=0, vmax=2)
    ax.set_xticks(range(m))
    ax.set_xticklabels([f'{r0 + (k + .5) * cs:.1f}' for k in range(m)])
    step = max(1, len(ap) // 12)
    ax.set_yticks(range(0, len(ap), step))
    ax.set_yticklabels([f'{i} ({ap[i]:.0f}°)' for i in range(0, len(ap), step)])
    ax.set_xlabel('radial cell centre [m]')
    ax.set_ylabel('sector (angle)')
    ax.set_title(f'Cell attraction λ·TI — concave_26_bypass / {name}\n'
                 f'h mean={np.mean(d["h"]):.2f}, pose=({d["pose"][0]:.1f}, '
                 f'{d["pose"][1]:.1f})', fontsize=9)
    fig.colorbar(im, ax=ax, shrink=.8, label='λ·TI')
    fig.savefig(FIG / f'cell_{name}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def slam_figure(d, name):
    scan = np.asarray(d['scan'])
    cloud = np.asarray(d['cloud'])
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
        ax.view_init(elev=28, azim=-58)
        ax.set_box_aspect((1, 1, .35))
    cb = fig.colorbar(sc, ax=fig.axes, shrink=.65)
    cb.set_label('z [m]')
    fig.suptitle(f'Local SSLAM cloud — concave_26_bypass / {name} '
                 f'(pose ({d["pose"][0]:.1f}, {d["pose"][1]:.1f}))', fontsize=11)
    fig.savefig(FIG / f'slam_{name}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def virtual_target_figure(snaps):
    """Polar h_i with the real goal sector and the escape virtual sector."""
    fig = plt.figure(figsize=(12, 5.6), constrained_layout=True)
    for k, d in enumerate(snaps):
        esc = d.get('escape') or {}
        h = np.asarray(d['h'])
        angles = np.asarray(d['angles'])
        real = int(esc.get('real_goal_sector', d['i_goal']))
        virt = int(esc.get('virtual_sector', -1))
        best = int(d['best_path'])
        ax = fig.add_subplot(1, len(snaps), k + 1, projection='polar')
        colors = plt.cm.viridis(np.clip(h, 0, 1))
        ax.bar(angles, np.maximum(h, 0.0), width=2 * np.pi / len(angles) * 0.92,
               color=colors, edgecolor='k', linewidth=0.3, alpha=0.9)
        ax.set_ylim(0, 1.05)
        ax.set_title(f't={d["stamp"]:.1f}s  {esc.get("mode", "")}\n'
                     f'pose=({d["pose"][0]:.1f}, {d["pose"][1]:.1f})  '
                     f'{esc.get("reason", "")}', fontsize=8)
        if real >= 0:
            ax.arrow(angles[real], 0.0, 0, 0.98, color='red', lw=2.2,
                     head_width=0.08, alpha=0.9, zorder=10)
            ax.text(angles[real], 1.02, 'goal', color='red', fontsize=8,
                    ha='center', va='bottom')
        if virt >= 0:
            ax.arrow(angles[virt], 0.0, 0, 0.55, color='magenta', lw=3.0,
                     head_width=0.10, alpha=0.95, zorder=11)
            ax.text(angles[virt] + 0.12, 0.60, 'virtual', color='magenta',
                    fontsize=8, ha='center')
        if best >= 0:
            ax.plot([angles[best]], [0.12], marker='o', ms=7, color='cyan',
                    markeredgecolor='k', zorder=12)
        ax.set_theta_zero_location('E')
        ax.set_theta_direction(1)
        ax.set_rlabel_position(22.5)
    fig.suptitle('A3D-E virtual target: rear hemisphere first, then replanning '
                 '(h_i bars; red=real goal, magenta=virtual, cyan=selected path)',
                 fontsize=10)
    fig.savefig(FIG / 'virtual_target_a3de.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def path3d_figure(csv_path, name, goal=(26.0, 0.0)):
    d = np.genfromtxt(csv_path, delimiter=',', names=True)
    img = np.array(Image.open(WORLDS / 'heightmap_concave.png')).astype(float) / 255 * 4
    x0, x1, y0, y1 = -2.0, goal[0] + 3.0, -14.0, 14.0
    ix0 = int((x0 + 80) / 160 * (img.shape[1] - 1))
    ix1 = int((x1 + 80) / 160 * (img.shape[1] - 1))
    iy0 = int((80 - y1) / 160 * (img.shape[0] - 1))
    iy1 = int((80 - y0) / 160 * (img.shape[0] - 1))
    sub = img[iy0:iy1 + 1, ix0:ix1 + 1]
    step = 2
    zz = sub[::step, ::step]
    xx = np.linspace(x0, x1, zz.shape[1])
    yy = np.linspace(y1, y0, zz.shape[0])
    X, Y = np.meshgrid(xx, yy)
    fig = plt.figure(figsize=(10, 6), constrained_layout=True)
    ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    ax.plot_surface(X, Y, zz, cmap='terrain', vmin=0, vmax=4,
                    linewidth=0, alpha=0.95, rstride=1, cstride=1)
    px = np.clip(((d['x'] + 80) / 160 * (img.shape[1] - 1)).astype(int), 0,
                 img.shape[1] - 1)
    py = np.clip(((80 - d['y']) / 160 * (img.shape[0] - 1)).astype(int), 0,
                 img.shape[0] - 1)
    pz = img[py, px] + 0.25
    ax.plot(d['x'], d['y'], pz, color='red', lw=2.2, label='trajectory', zorder=20)
    ax.scatter([d['x'][0]], [d['y'][0]], [pz[0]], c='lime', s=70, marker='o',
               edgecolors='k', label='start', zorder=21)
    ax.scatter([goal[0]], [goal[1]], [img[py[-1], px[-1]] + 0.35], c='yellow',
               s=160, marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(0.4, 3.6)
    ax.set_box_aspect((1.8, 1.0, 0.45))
    ax.view_init(elev=32, azim=-62)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'concave_26_bypass / {name} — path '
                 f'{np.hypot(np.diff(d["x"]), np.diff(d["y"])).sum():.1f} m, '
                 f'final {d["dist"][-1]:.2f} m', fontsize=9)
    fig.savefig(FIG / f'path3d_{name}.png', dpi=180, bbox_inches='tight')
    plt.close(fig)


def main():
    a3d_snaps = sorted((DATA / 'debug' / 'a3d').glob('snapshot_*.pkl'))
    a3de_snaps = sorted((DATA / 'debug' / 'a3de').glob('snapshot_*.pkl'))
    a3d = load(a3d_snaps[-1])
    a3de_escape = [load(p) for p in a3de_snaps
                   if (load(p).get('escape') or {}).get('mode') == 'ESCAPE']
    a3de = a3de_escape[0]
    cell_figure(a3d, 'a3d')
    cell_figure(a3de, 'a3de')
    slam_figure(a3d, 'a3d')
    slam_figure(a3de, 'a3de')
    virtual_target_figure(a3de_escape[:2] if len(a3de_escape) >= 2 else a3de_escape)
    path3d_figure(DATA / 'a3d.csv', 'a3d')
    path3d_figure(DATA / 'a3de.csv', 'a3de')
    print('saved to', FIG)


if __name__ == '__main__':
    main()
