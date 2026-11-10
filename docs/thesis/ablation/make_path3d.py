#!/usr/bin/env python3
"""Render a 3D terrain + trajectory image for every ablation CSV."""
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
WORLDS = ROOT / 'src' / 'ugv_gazebo' / 'worlds'
spec = __import__('json').loads((HERE / 'tasks.json').read_text())
tasks = {t['id']: t for t in spec['tasks']}


def render(csv_path: Path, task: dict) -> Path:
    d = np.genfromtxt(csv_path, delimiter=',', names=True)
    img = np.array(Image.open(WORLDS / task['heightmap'])).astype(float) / 255.0 * 4.0
    goal = task['goal']
    x0, x1 = -2.0, goal[0] + 3.0
    y0, y1 = -14.0, 14.0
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
    px = np.clip(((d['x'] + 80) / 160 * (img.shape[1] - 1)).astype(int), 0, img.shape[1] - 1)
    py = np.clip(((80 - d['y']) / 160 * (img.shape[0] - 1)).astype(int), 0, img.shape[0] - 1)
    pz = img[py, px] + 0.25
    ax.plot(d['x'], d['y'], pz, color='red', lw=2.2, label='trajectory', zorder=20)
    ax.scatter([d['x'][0]], [d['y'][0]], [pz[0]], c='lime', s=70,
               marker='o', edgecolors='k', label='start', zorder=21)
    ax.scatter([goal[0]], [goal[1]], [img[py[-1], px[-1]] + 0.35],
               c='yellow', s=160, marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(0.4, 3.6)
    ax.set_box_aspect((1.8, 1.0, 0.45))
    ax.view_init(elev=32, azim=-62)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f"{task['id']} / {csv_path.stem} — "
                 f"path {np.hypot(np.diff(d['x']), np.diff(d['y'])).sum():.1f} m, "
                 f"final {d['dist'][-1]:.2f} m", fontsize=9)
    out = HERE / 'figures' / f"path3d_{task['id']}_{csv_path.stem}.png"
    out.parent.mkdir(exist_ok=True)
    fig.savefig(out, dpi=180, bbox_inches='tight')
    plt.close(fig)
    return out


for csv_path in sorted((HERE / 'data').glob('*/*.csv')):
    task = tasks.get(csv_path.parent.name)
    if not task or csv_path.stat().st_size < 100 or csv_path.name in ('escape.csv',):
        continue
    print(render(csv_path, task))
