#!/usr/bin/env python3
"""Build the thesis comparison figures and summary from the three runs."""
import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parent
RUNS = {
    'rolling': dict(goal=(28.0, 0.0), title='Rolling hills (28 m)'),
    'valley': dict(goal=(32.0, 0.0), title='Valley corridor (32 m)'),
    'slalom': dict(goal=(28.0, 0.0), title='Slalom hills (28 m)'),
}


def load(name):
    p = ROOT / 'data' / name / f'{name}.csv'
    d = np.genfromtxt(p, delimiter=',', names=True)
    out = {k: np.asarray(d[k]) for k in d.dtype.names}
    return out


def terrain(name):
    img = np.array(Image.open(ROOT.parent.parent / 'src' / 'ugv_gazebo' / 'worlds' /
                              f'heightmap_{name}.png')).astype(float) / 255.0 * 4.0
    return img


def main():
    plt.rcParams.update({'font.size': 9})
    fig, axes = plt.subplots(1, 3, figsize=(17, 5.4), constrained_layout=True)
    fig3, axes3 = plt.subplots(1, 3, figsize=(17, 5.0), constrained_layout=True,
                             subplot_kw={'projection': '3d'})
    summary = []
    for ax, ax3, (name, meta) in zip(axes, axes3, RUNS.items()):
        d = load(name)
        img = terrain(name)
        x, y, t = d['x'], d['y'], d['t'] - d['t'][0]
        dist = np.hypot(np.diff(x), np.diff(y)).sum()
        final = float(d['dist'][-1])
        dur = float(t[-1])
        v = np.asarray(d['v'])
        vr = np.asarray(d['v_ratio'])
        hcols = [k for k in d if k.startswith('h')]
        hmean = float(np.nanmean(np.stack([d[k] for k in hcols], axis=1)))

        ax.imshow(img, extent=[-80, 80, -80, 80], origin='upper', cmap='terrain',
                  vmin=0.0, vmax=4.0, interpolation='bilinear')
        sc = ax.scatter(x, y, c=t, cmap='viridis', s=3, linewidths=0, zorder=3)
        ax.plot([x[0]], [y[0]], 'o', color='lime', ms=7, mec='k', zorder=4)
        ax.plot([meta['goal'][0]], [meta['goal'][1]], '*', color='red', ms=13,
                mec='k', zorder=4)
        ax.set_xlim(-1.5, meta['goal'][0] + 3.0)
        ax.set_ylim(-12, 12)
        ax.set_aspect('equal')
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_title(f"{meta['title']}\npath {dist:.1f} m, {dur:.0f} s, "
                     f"final {final:.2f} m", fontsize=9)
        ax.grid(alpha=0.15)
        cb = fig.colorbar(sc, ax=ax, shrink=0.75)
        cb.set_label('time [s]')

        # 3-D surface with the path
        step = 4
        zz = img[::step, ::step]
        xx = np.linspace(-80, 80, zz.shape[1])
        yy = np.linspace(80, -80, zz.shape[0])
        X, Y = np.meshgrid(xx, yy)
        ax3.plot_surface(X, Y, zz, cmap='terrain', vmin=0, vmax=4, linewidth=0,
                         antialiased=True, alpha=0.9, rstride=2, cstride=2)
        # sample terrain at the path
        px = np.clip(((x + 80) / 160 * (img.shape[1] - 1)).astype(int), 0, img.shape[1] - 1)
        py = np.clip(((80 - y) / 160 * (img.shape[0] - 1)).astype(int), 0, img.shape[0] - 1)
        pz = img[py, px] + 0.08
        ax3.plot(x, y, pz, color='red', lw=1.2, zorder=10)
        ax3.plot([meta['goal'][0]], [meta['goal'][1]],
                 [img[py[-1], px[-1]] + 0.2], '*', color='yellow', ms=10)
        ax3.set_xlim(-1, meta['goal'][0] + 2)
        ax3.set_ylim(-12, 12)
        ax3.set_zlim(0, 4)
        ax3.set_xlabel('x [m]')
        ax3.set_ylabel('y [m]')
        ax3.set_zlabel('z [m]')
        ax3.view_init(elev=28, azim=-58)
        ax3.set_title(meta['title'], fontsize=9)

        summary.append({
            'terrain': name,
            'goal_x': meta['goal'][0],
            'path_length_m': round(float(dist), 2),
            'duration_s': round(dur, 1),
            'final_goal_error_m': round(final, 3),
            'arrived_0_5m': bool(final <= 0.5),
            'mean_speed_m_s': round(float(dist / max(dur, 1e-6)), 3),
            'v_min_m_s': round(float(v.min()), 3),
            'v_max_m_s': round(float(v.max()), 3),
            'v_ratio_min': round(float(vr.min()), 3),
            'v_ratio_mean': round(float(vr.mean()), 3),
            'h_mean': round(hmean, 3),
        })

    fig.savefig(ROOT / 'figures' / 'comparison.png', dpi=180, bbox_inches='tight')
    fig3.savefig(ROOT / 'figures' / 'terrain_3d.png', dpi=180, bbox_inches='tight')
    plt.close(fig)
    plt.close(fig3)

    with open(ROOT / 'summary.json', 'w') as f:
        json.dump(summary, f, indent=2)
    with open(ROOT / 'summary.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)
    for row in summary:
        print(row)


if __name__ == '__main__':
    main()
