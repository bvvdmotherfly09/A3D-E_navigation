#!/usr/bin/env python3
"""Figures for the V1.2 concave success (side-selected tangential chain).

Writes to figures/progress2/: phase_a3de.png, path3d_a3de.png, cell_a3de.png,
slam_a3de.png, virtual_point_a3de.png.  The A3D baseline TFSH/SSLAM/CELL
figures are copied from figures/point (same 20/12/10 + distance-window run).
"""
from pathlib import Path
import pickle

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data' / 'concave_26_progress2'
FIG = HERE / 'figures' / 'progress2'
WORLDS = HERE.parents[2] / 'src' / 'ugv_gazebo' / 'worlds'
FIG.mkdir(parents=True, exist_ok=True)
G = (26.0, 0.0)
CHAIN = np.array([[8.85, -10.05], [10.65, -13.95], [12.90, -16.65]])


def load_snapshot():
    snaps = sorted((DATA / 'a3de' / 'debug').glob('snapshot_*.pkl'))
    esc = [p for p in snaps
           if (pickle.load(open(p, 'rb')).get('escape') or {}).get('mode') == 'ESCAPE']
    return pickle.load(open(esc[0] if esc else snaps[-1], 'rb'))


def cell_figure(d):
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
    ax.set_title(f'Cell attraction λ·TI — concave_26_progress2 / a3de\n'
                 f'pose=({d["pose"][0]:.1f},{d["pose"][1]:.1f}), ESCAPE', fontsize=9)
    fig.colorbar(im, ax=ax, shrink=.8, label='λ·TI')
    fig.savefig(FIG / 'cell_a3de.png', dpi=170, bbox_inches='tight'); plt.close(fig)


def slam_figure(d):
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
    fig.suptitle(f'Local SSLAM cloud — concave_26_progress2 / a3de '
                 f'(pose {d["pose"][0]:.1f},{d["pose"][1]:.1f})', fontsize=11)
    fig.savefig(FIG / 'slam_a3de.png', dpi=170, bbox_inches='tight'); plt.close(fig)


def virtual_figure(d):
    esc = d.get('escape') or {}
    h, angles = np.asarray(d['h']), np.asarray(d['angles'])
    real = int(esc.get('real_goal_sector', d['i_goal']))
    virt = int(esc.get('virtual_sector', -1))
    best = int(d['best_path'])
    vp = esc.get('virtual_point')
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
        ax.arrow(angles[virt], 0, 0, .60, color='magenta', lw=2.6,
                 head_width=.10, alpha=.95, zorder=11)
    if vp is not None:
        dx = float(vp[0]) - float(d['pose'][0]); dy = float(vp[1]) - float(d['pose'][1])
        r = float(np.hypot(dx, dy)); beta = float(np.arctan2(dy, dx) - float(d['pose'][3]))
        ax.plot([beta], [.78], marker='X', ms=12, color='magenta',
                markeredgecolor='white', zorder=14)
        ax.annotate(f'VP ({vp[0]:.1f}, {vp[1]:.1f})\n{r:.1f} m', xy=(beta, .78),
                    xytext=(beta, .98), fontsize=8, color='magenta', ha='center',
                    arrowprops=dict(arrowstyle='->', color='magenta', lw=1.0))
    if best >= 0:
        ax.plot([angles[best]], [.12], marker='o', ms=7, color='cyan',
                markeredgecolor='k', zorder=12)
    ax.set_title(f't={d["stamp"]:.1f}s ESCAPE (side-selected tangential chain)\n'
                 f'pose=({d["pose"][0]:.1f},{d["pose"][1]:.1f})', fontsize=9)
    ax.set_theta_zero_location('E'); ax.set_theta_direction(1)
    fig.suptitle('A3D-E virtual point — concave_26_progress2 '
                 '(h_i bars; red=goal, magenta=point/virtual, cyan=path)', fontsize=9)
    fig.savefig(FIG / 'virtual_point_a3de.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def phase_path_figure():
    d = np.genfromtxt(DATA / 'a3de.csv', delimiter=',', names=True)
    ph = np.degrees(np.unwrap(np.arctan2(d['y'] - G[1], d['x'] - G[0])))
    plen = np.hypot(np.diff(d['x']), np.diff(d['y'])).sum()
    fig, axs = plt.subplots(2, 1, figsize=(10, 7.4), constrained_layout=True)
    ax = axs[0]
    ax.plot(d['t'], ph, color='C0', lw=1.3, label='phase around G (unwrapped)')
    ax.axhline(180, color='k', ls='--', lw=.8)
    ax.axhline(180 + 30, color='magenta', ls=':', lw=1.0, label='phase_stop=30°')
    ax.axvspan(67, 323, color='orange', alpha=.08, label='ESCAPE: 2 side points')
    ax.set_ylabel('phase [deg]'); ax.set_xlabel('t [s]')
    ax.set_title('A3D-E side-selected tangential chain, goal-free exit — concave_26_progress2')
    ax.legend(fontsize=8); ax.grid(alpha=.3)
    ax = axs[1]
    ax.plot(d['x'], d['y'], color='red', lw=1.2, label='trajectory')
    ax.scatter(CHAIN[:, 0], CHAIN[:, 1], marker='X', s=110, c='magenta',
               edgecolors='k', zorder=6, label='chain points')
    ax.scatter([0], [0], c='lime', s=55, marker='o', edgecolors='k',
               label='start', zorder=7)
    ax.scatter([G[0]], [G[1]], c='yellow', s=170, marker='*', edgecolors='k',
               label='goal', zorder=7)
    ax.set_aspect('equal'); ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title(f'true-odometry XY path — final {d["dist"][-1]:.2f} m, ARRIVED')
    ax.legend(fontsize=8); ax.grid(alpha=.3)
    fig.savefig(FIG / 'phase_a3de.png', dpi=170, bbox_inches='tight'); plt.close(fig)

    img = np.array(Image.open(WORLDS / 'heightmap_concave.png')).astype(float) / 255 * 4
    x0, x1, y0, y1 = -2.0, 29.0, -21.0, 14.0
    ix0 = int((x0 + 80) / 160 * (img.shape[1] - 1)); ix1 = int((x1 + 80) / 160 * (img.shape[1] - 1))
    iy0 = int((80 - y1) / 160 * (img.shape[0] - 1)); iy1 = int((80 - y0) / 160 * (img.shape[0] - 1))
    sub = img[iy0:iy1 + 1, ix0:ix1 + 1]; zz = sub[::2, ::2]
    xx = np.linspace(x0, x1, zz.shape[1]); yy = np.linspace(y1, y0, zz.shape[0])
    X, Y = np.meshgrid(xx, yy)
    fig = plt.figure(figsize=(10, 6.4), constrained_layout=True)
    ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    ax.plot_surface(X, Y, zz, cmap='terrain', vmin=0, vmax=4,
                    linewidth=0, alpha=.95, rstride=1, cstride=1)
    px = np.clip(((d['x'] + 80) / 160 * (img.shape[1] - 1)).astype(int), 0, img.shape[1] - 1)
    py = np.clip(((80 - d['y']) / 160 * (img.shape[0] - 1)).astype(int), 0, img.shape[0] - 1)
    pz = img[py, px] + .25
    ax.plot(d['x'], d['y'], pz, color='red', lw=2.4, label='trajectory', zorder=20)
    ca = np.array([8.85, -10.95]); cb = np.array([13.95, -19.65])
    for p_ in (ca, cb):
        ix = int((p_[0] + 80) / 160 * (img.shape[1] - 1)); iy = int((80 - p_[1]) / 160 * (img.shape[0] - 1))
        ax.scatter([p_[0]], [p_[1]], [img[iy, ix] + .35], marker='X', s=90,
                   c='magenta', edgecolors='k', zorder=22)
    ax.scatter([d['x'][0]], [d['y'][0]], [pz[0]], c='lime', s=70, marker='o',
               edgecolors='k', label='start', zorder=21)
    ax.scatter([G[0]], [G[1]], [img[py[-1], px[-1]] + .35], c='yellow', s=160,
               marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(.4, 3.6)
    ax.set_box_aspect((1.8, 1.4, .45)); ax.view_init(elev=34, azim=-62)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'concave_26_progress2 / a3de — path {plen:.1f} m, '
                 f'final {d["dist"][-1]:.2f} m, ARRIVED', fontsize=9)
    fig.savefig(FIG / 'path3d_a3de.png', dpi=180, bbox_inches='tight'); plt.close(fig)


def main():
    d = load_snapshot()
    cell_figure(d)
    slam_figure(d)
    virtual_figure(d)
    phase_path_figure()
    print('saved to', FIG)


if __name__ == '__main__':
    main()
