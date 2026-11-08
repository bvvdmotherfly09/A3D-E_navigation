#!/usr/bin/env python3
"""Mid-run polar/SLAM/cell and 3-D path figures for the four latest runs."""
import csv
import json
import pickle
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

HERE = Path(__file__).resolve().parent
FIG = HERE / 'figures'
FIG.mkdir(exist_ok=True)
RUNS = {
    'course': dict(goal=(22.0, 0.0), title='Main course (22 m)'),
    'rolling': dict(goal=(26.0, 0.0), title='Rolling hills (26 m)'),
    'valley': dict(goal=(32.0, 0.0), title='Valley corridor (32 m)'),
    'slalom': dict(goal=(28.0, 0.0), title='Slalom hills (28 m)'),
}


def load_csv(name):
    d = np.genfromtxt(HERE / name / f'{name}.csv', delimiter=',', names=True)
    return {k: np.asarray(d[k]) for k in d.dtype.names}


def terrain(name):
    fname = 'heightmap_a3d.png' if name == 'course' else f'heightmap_{name}.png'
    return np.array(Image.open(HERE.parent.parent.parent / 'src' / 'ugv_gazebo' /
                              'worlds' / fname)).astype(float) / 255.0 * 4.0


def downsample(p, n=5000):
    if len(p) <= n:
        return p
    idx = np.linspace(0, len(p) - 1, n).astype(int)
    return p[idx]


def cell_figure(name, snap):
    ti = np.asarray(snap['ti'])
    lam = np.asarray(snap['lam'])
    att = lam[:, None] * ti
    angles = np.degrees(np.asarray(snap['angles']))
    r0 = float(snap['params']['a3d']['r_min'])
    cs = float(snap['params']['a3d']['cell_size'])
    m = ti.shape[1]
    fig, ax = plt.subplots(figsize=(7.2, 9.0), constrained_layout=True)
    im = ax.imshow(att, origin='lower', aspect='auto', cmap='viridis',
                   vmin=0.0, vmax=2.0)
    ax.set_xticks(range(m))
    ax.set_xticklabels([f'{r0 + (k + 0.5) * cs:.1f}' for k in range(m)])
    ax.set_xlabel('radial cell centre [m]')
    step = max(1, len(angles) // 12)
    ax.set_yticks(range(0, len(angles), step))
    ax.set_yticklabels([f'{i} ({angles[i]:.0f}°)' for i in range(0, len(angles), step)])
    ax.set_ylabel('sector (angle)')
    for y in range(len(angles) + 1):
        ax.axhline(y - 0.5, color='w', lw=0.25, alpha=0.5)
    ax.set_title(f'Cell attraction $\\lambda_i\\cdot TI(i,k)$ — {name}\n'
                 f'$\\lambda_\\mathrm{{goal}}$={lam[int(snap["i_goal"])]:.2f}, '
                 f'h mean={np.mean(snap["h"]):.2f}, '
                 f'cells>0={int((att > 1e-6).sum())}/{att.size}', fontsize=9)
    cb = fig.colorbar(im, ax=ax, shrink=0.8)
    cb.set_label('$\\lambda_i \\cdot TI$')
    fig.savefig(FIG / f'cell_{name}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def slam_figure(name, snap):
    scan = np.asarray(snap['scan'])
    cloud = np.asarray(snap['cloud'])
    fig = plt.figure(figsize=(12, 5.2), constrained_layout=True)
    for k, (pts, title) in enumerate([(scan, 'single lidar frame'),
                                      (cloud, 'fused local map (SLAM)')]):
        ax = fig.add_subplot(1, 2, k + 1, projection='3d')
        p = downsample(pts, 4500)
        sc = ax.scatter(p[:, 0], p[:, 1], p[:, 2], c=p[:, 2], s=2.0,
                        cmap='viridis', linewidths=0, vmin=-0.3, vmax=0.4)
        ax.scatter([0], [0], [0], c='red', s=30, marker='^')
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_zlabel('z [m]')
        ax.set_title(f'{title}\n{len(pts)} points', fontsize=9)
        ax.view_init(elev=28, azim=-58)
        ax.set_box_aspect((1, 1, 0.35))
    cb = fig.colorbar(sc, ax=fig.axes, shrink=0.65)
    cb.set_label('z in body frame [m]')
    fig.suptitle(f'Local SLAM point cloud at mid-run — {name}', fontsize=11)
    fig.savefig(FIG / f'slam_{name}.png', dpi=170, bbox_inches='tight')
    plt.close(fig)


def path3d(name, d):
    img = terrain(name)
    goal = RUNS[name]['goal']
    x, y, t = d['x'], d['y'], d['t'] - d['t'][0]
    # crop the heightmap to the navigation area (avoids the huge empty plane)
    x0, x1 = -1.0, goal[0] + 3.0
    y0, y1 = -12.0, 12.0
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
    fig = plt.figure(figsize=(10, 6.0), constrained_layout=True)
    ax = fig.add_subplot(111, projection='3d', computed_zorder=False)
    ax.plot_surface(X, Y, zz, cmap='terrain', vmin=0, vmax=4,
                    linewidth=0, antialiased=True, alpha=0.95,
                    rstride=1, cstride=1)
    px = np.clip(((x + 80) / 160 * (img.shape[1] - 1)).astype(int), 0, img.shape[1] - 1)
    py = np.clip(((80 - y) / 160 * (img.shape[0] - 1)).astype(int), 0, img.shape[0] - 1)
    pz = img[py, px] + 0.25
    ax.plot(x, y, pz, color='red', lw=2.6, label='trajectory', zorder=20)
    ax.scatter([x[0]], [y[0]], [pz[0]], c='lime', s=90, marker='o', edgecolors='k', label='start', zorder=21)
    ax.scatter([goal[0]], [goal[1]], [img[py[-1], px[-1]] + 0.35],
               c='yellow', s=180, marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1)
    ax.set_ylim(y0, y1)
    ax.set_zlim(0.4, 3.6)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_zlabel('z [m]')
    ax.set_box_aspect((1.8, 1.0, 0.45))
    ax.view_init(elev=32, azim=-62)
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'{RUNS[name]["title"]} — path {np.hypot(np.diff(x), np.diff(y)).sum():.1f} m, '
                 f'{t[-1]:.0f} s, final {d["dist"][-1]:.2f} m', fontsize=9)
    fig.savefig(FIG / f'path3d_{name}.png', dpi=180, bbox_inches='tight')
    plt.close(fig)


def comparison(all_d):
    fig, axes = plt.subplots(2, 2, figsize=(13, 8.5), constrained_layout=True)
    for ax, (name, d) in zip(axes.ravel(), all_d.items()):
        img = terrain(name)
        t = d['t'] - d['t'][0]
        ax.imshow(img, extent=[-80, 80, -80, 80], origin='upper', cmap='terrain',
                  vmin=0, vmax=4, interpolation='bilinear')
        sc = ax.scatter(d['x'], d['y'], c=t, cmap='viridis', s=2.5, linewidths=0)
        ax.plot([d['x'][0]], [d['y'][0]], 'o', color='lime', ms=6, mec='k')
        ax.plot([RUNS[name]['goal'][0]], [RUNS[name]['goal'][1]], '*', color='red',
                ms=12, mec='k')
        ax.set_xlim(-1.5, RUNS[name]['goal'][0] + 3)
        ax.set_ylim(-12, 12)
        ax.set_aspect('equal')
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_title(f'{RUNS[name]["title"]}\npath {np.hypot(np.diff(d["x"]), np.diff(d["y"])).sum():.1f} m, '
                     f'final {d["dist"][-1]:.2f} m', fontsize=9)
        cb = fig.colorbar(sc, ax=ax, shrink=0.75)
        cb.set_label('time [s]')
    fig.suptitle('Latest configuration: four scenarios (N=24, r_max=6 m, sigmoid λ, V direct)', fontsize=11)
    fig.savefig(FIG / 'comparison_latest.png', dpi=180, bbox_inches='tight')
    plt.close(fig)


def main():
    summary = []
    all_d = {}
    for name, meta in RUNS.items():
        d = load_csv(name)
        all_d[name] = d
        with open(HERE / name / 'snapshot_01.pkl', 'rb') as f:
            snap = pickle.load(f)
        cell_figure(name, snap)
        slam_figure(name, snap)
        path3d(name, d)
        path = float(np.hypot(np.diff(d['x']), np.diff(d['y'])).sum())
        duration = float(d['t'][-1] - d['t'][0])
        hcols = [k for k in d if k.startswith('h')]
        hmean = float(np.nanmean(np.stack([d[k] for k in hcols], axis=1)))
        summary.append({
            'scenario': name,
            'goal_x': meta['goal'][0],
            'path_length_m': round(path, 2),
            'duration_s': round(duration, 1),
            'final_error_m': round(float(d['dist'][-1]), 3),
            'arrived_0_5m': bool(d['dist'][-1] <= 0.5),
            'mean_speed_m_s': round(path / max(duration, 1e-6), 3),
            'h_mean': round(hmean, 3),
            'startup_spin': name == 'course',
            'control_mode': 'direct',
        })
    comparison(all_d)
    with open(HERE / 'summary.json', 'w') as f:
        json.dump(summary, f, indent=2)
    with open(HERE / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for row in summary:
        print(row)


if __name__ == '__main__':
    main()
