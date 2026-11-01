#!/usr/bin/env python3
"""Plot an A3D run logged by a3d_node.

    ros2 run a3d_nav plot_a3d_run --csv ~/.ros/a3d_run.csv \
        --heightmap <share>/ugv_gazebo/worlds/heightmap.png --out a3d_run.png
"""

import argparse
import os

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def load(csv_path):
    data = np.genfromtxt(csv_path, delimiter=',', names=True)
    return data


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--csv', default=os.path.expanduser('~/.ros/a3d_run.csv'))
    ap.add_argument('--heightmap', default='')
    ap.add_argument('--out', default='a3d_run.png')
    ap.add_argument('--goal', type=float, nargs=2, default=None)
    ap.add_argument('--height-range', type=float, default=4.0,
                    help='vertical range of the heightmap [m]')
    args = ap.parse_args()

    d = load(args.csv)
    t = d['t'] - d['t'][0]
    h_cols = [c for c in d.dtype.names if c.startswith('h') and c[1:].isdigit()]
    H = np.stack([d[c] for c in h_cols], axis=1)
    n = H.shape[1]
    angles = np.arange(n) * 2 * np.pi / n

    fig = plt.figure(figsize=(14, 10))

    # ---- trajectory over terrain -------------------------------------------
    ax = fig.add_subplot(2, 2, 1)
    if args.heightmap and os.path.exists(args.heightmap):
        img = plt.imread(args.heightmap)
        if img.ndim == 3:
            img = img[..., 0]
        img = img * args.height_range
        ax.imshow(img, extent=[-80, 80, -80, 80], origin='upper', cmap='terrain',
                  vmin=0.0, vmax=args.height_range)
    ax.plot(d['x'], d['y'], color='k', lw=0.8, alpha=0.6)
    sc = ax.scatter(d['x'], d['y'], c=t, cmap='viridis', s=8)
    ax.plot(d['x'][0], d['y'][0], 'o', color='lime', markersize=8, label='start')
    gf = args.goal if args.goal else (d['x'][-1], d['y'][-1])
    ax.plot(gf[0], gf[1], '*', color='red', markersize=16, label='goal')
    ax.set_aspect('equal')
    goal_x = args.goal[0] if args.goal else max(d['x'])
    goal_y = args.goal[1] if args.goal else max(d['y'])
    ax.set_xlim(min(d['x'].min(), goal_x) - 4, max(d['x'].max(), goal_x) + 4)
    ax.set_ylim(min(d['y'].min(), goal_y) - 4, max(d['y'].max(), goal_y) + 4)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('trajectory (color = time)')
    ax.legend(loc='best', fontsize=8)
    fig.colorbar(sc, ax=ax, shrink=0.8, label='t [s]')

    # ---- speed -------------------------------------------------------------
    ax = fig.add_subplot(2, 2, 2)
    ax.plot(t, d['v'], label='V_A3D [m/s]')
    ax.plot(t, d['v_ratio'], label='v_R')
    ax.plot(t, np.abs(np.degrees(d['theta'])) / 180.0, '--', label='|theta_R|/180')
    ax.set_xlabel('t [s]')
    ax.set_ylim(0, 1.05)
    ax.grid(alpha=0.3)
    ax.legend(loc='best', fontsize=8)
    ax.set_title('driving parameters')

    # ---- TFSH snapshots -----------------------------------------------------
    ax = fig.add_subplot(2, 2, 3)
    k = np.linspace(0, len(t) - 1, 4).astype(int)
    for idx, color in zip(k, ['C0', 'C1', 'C2', 'C3']):
        ax.plot(angles, H[idx], color=color, marker='o', ms=2,
                label=f't={t[idx]:.1f}s')
    ax.set_xlabel('sector angle [rad]')
    ax.set_ylabel('h_i')
    ax.set_ylim(0, 1.05)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=7)
    ax.set_title('TFSH (free-space histogram)')

    # ---- polar --------------------------------------------------------------
    gp = fig.add_subplot(2, 2, 4, projection='polar')
    for idx, color in zip(k, ['C0', 'C1', 'C2', 'C3']):
        gp.plot(angles, H[idx], color=color, lw=1.2, label=f't={t[idx]:.1f}s')
    gp.set_ylim(0, 1.05)
    gp.set_title('TFSH polar view')
    gp.legend(loc='lower right', fontsize=7, bbox_to_anchor=(1.1, -0.1))

    fig.tight_layout()
    fig.savefig(args.out, dpi=130)
    print(f'saved {args.out}')
    print(f'samples={len(t)} duration={t[-1]:.1f}s distance={np.sum(np.hypot(np.diff(d["x"]), np.diff(d["y"]))):.1f}m '
          f'final_goal_dist={d["dist"][-1]:.2f}m')


if __name__ == '__main__':
    main()
