#!/usr/bin/env python3
"""E2 trap-type figures: concave_32, slalom_28, occlusion_22 (A3D vs A3D-E).

For each scenario writes under figures/e2/<id>/:
  tfsf_a3d.png / tfsf_a3de.png
  slam_a3d.png / slam_a3de.png
  cell_a3d.png / cell_a3de.png
  virtual_a3de.png                  (only when the A3D-E escaped)
  path3d_a3d.png / path3d_a3de.png  (heightmap scenarios; 2D for occlusion)
  comparison.png                    two 2D trajectories + result table
"""
from pathlib import Path
import pickle

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np
from PIL import Image

from a3d_nav.plot_debug import plot_tfsf

HERE = Path(__file__).resolve().parent
DATA = HERE / 'data' / 'e2'
FIG = HERE / 'figures' / 'e2'
WORLDS = HERE.parents[2] / 'src' / 'ugv_gazebo' / 'worlds'
RUNS = ['a3d', 'a3de']
SCEN = [
    dict(id='concave_32', hm='heightmap_concave.png', goal=(32.0, 0.0),
         xlim=(-2.0, 35.0), ylim=(-14.0, 14.0)),
    dict(id='slalom_28', hm='heightmap_slalom.png', goal=(28.0, 0.0),
         xlim=(-2.0, 31.0), ylim=(-12.0, 12.0)),
    dict(id='valley_32', hm='heightmap_valley.png', goal=(32.0, 0.0),
         xlim=(-2.0, 35.0), ylim=(-12.0, 12.0)),
    dict(id='occlusion_22', hm=None, goal=(22.0, 0.0),
         xlim=(-2.0, 24.0), ylim=(-8.0, 8.0),
         boxes=[(7.0, 1.4, 0.4, 2.6, 0.15), (12.0, -2.0, 1.5, 3.0, 0.0)]),
]


def load_pick(sc, run):
    snaps = sorted((DATA / sc['id'] / run / 'debug').glob('snapshot_*.pkl'))
    if not snaps:
        return None
    if run == 'a3d':
        return pickle.load(open(snaps[-1], 'rb'))
    for p in snaps:
        d = pickle.load(open(p, 'rb'))
        if (d.get('escape') or {}).get('mode') == 'ESCAPE':
            return d
    return pickle.load(open(snaps[-1], 'rb'))


def cell_figure(d, out, title):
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
    ax.set_title(f'Cell attraction λ·TI — {title}\n'
                 f'pose=({d["pose"][0]:.1f},{d["pose"][1]:.1f})', fontsize=9)
    fig.colorbar(im, ax=ax, shrink=.8, label='λ·TI')
    fig.savefig(out, dpi=170, bbox_inches='tight')
    plt.close(fig)


def slam_figure(d, out, title):
    scan, cloud = np.asarray(d['scan']), np.asarray(d['cloud'])
    fig = plt.figure(figsize=(12, 5), constrained_layout=True)
    for k, (pts, lab) in enumerate([(scan, 'single lidar frame'),
                                    (cloud, 'fused local map (SSLAM)')]):
        ax = fig.add_subplot(1, 2, k + 1, projection='3d')
        idx = np.linspace(0, len(pts) - 1, min(4500, len(pts))).astype(int)
        q = pts[idx]
        sc = ax.scatter(q[:, 0], q[:, 1], q[:, 2], c=q[:, 2], s=2,
                        cmap='viridis', linewidths=0)
        ax.scatter([0], [0], [0], c='red', s=30, marker='^')
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
        ax.set_title(f'{lab}\n{len(pts)} points', fontsize=9)
        ax.view_init(elev=28, azim=-58); ax.set_box_aspect((1, 1, .35))
    cb = fig.colorbar(sc, ax=fig.axes, shrink=.65); cb.set_label('z [m]')
    fig.suptitle(f'Local SSLAM — {title} (pose {d["pose"][0]:.1f},{d["pose"][1]:.1f})',
                 fontsize=11)
    fig.savefig(out, dpi=170, bbox_inches='tight')
    plt.close(fig)


def virtual_figure(d, out, title):
    esc = d.get('escape') or {}
    if not esc or not esc.get('virtual_point'):
        return False
    h, angles = np.asarray(d['h']), np.asarray(d['angles'])
    real = int(esc.get('real_goal_sector', -1))
    virt = int(esc.get('virtual_sector', -1))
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
        ax.arrow(angles[virt], 0, 0, .62, color='magenta', lw=2.8,
                 head_width=.10, alpha=.95, zorder=11)
    dx = float(vp[0]) - float(d['pose'][0]); dy = float(vp[1]) - float(d['pose'][1])
    r = float(np.hypot(dx, dy)); beta = float(np.arctan2(dy, dx) - float(d['pose'][3]))
    ax.plot([beta], [.78], marker='X', ms=12, color='magenta',
            markeredgecolor='white', zorder=14)
    ax.annotate(f'VP ({vp[0]:.1f}, {vp[1]:.1f})\n{r:.1f} m', xy=(beta, .78),
                xytext=(beta, .98), fontsize=8, color='magenta', ha='center',
                arrowprops=dict(arrowstyle='->', color='magenta', lw=1.0))
    if int(d['best_path']) >= 0:
        ax.plot([angles[int(d['best_path'])]], [.12], marker='o', ms=7,
                color='cyan', markeredgecolor='k', zorder=12)
    ax.set_title(f'{title}: {esc.get("mode", "")}\nt={d["stamp"]:.1f}s', fontsize=9)
    ax.set_theta_zero_location('E'); ax.set_theta_direction(1)
    fig.suptitle(f'A3D-E virtual point — {title} '
                 '(h_i bars; red=goal, magenta=point, cyan=path)', fontsize=9)
    fig.savefig(out, dpi=170, bbox_inches='tight')
    plt.close(fig)
    return True


def terrain_image(sc):
    if sc['hm'] is None:
        return None
    return np.array(Image.open(WORLDS / sc['hm'])).astype(float) / 255 * 4


def draw_boxes(ax, sc):
    for x, y, w, h, yaw in sc.get('boxes', []):
        ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, angle=np.degrees(yaw),
                               rotation_point='center', facecolor='0.45',
                               edgecolor='k', alpha=.8, zorder=4))


def path3d(sc, run):
    csv = DATA / sc['id'] / f'{run}.csv'
    img = terrain_image(sc)
    if img is None or not csv.exists() or csv.stat().st_size < 100:
        return
    d = np.genfromtxt(csv, delimiter=',', names=True, dtype=None, encoding='utf-8')
    x0, x1 = sc['xlim']; y0, y1 = sc['ylim']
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
    ax.scatter([sc['goal'][0]], [sc['goal'][1]], [img[py[-1], px[-1]] + .35],
               c='yellow', s=160, marker='*', edgecolors='k', label='goal', zorder=21)
    ax.set_xlim(x0, x1); ax.set_ylim(y0, y1); ax.set_zlim(.4, 3.6)
    ax.set_box_aspect((1.8, 1.0, .45)); ax.view_init(elev=32, azim=-62)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_zlabel('z [m]')
    ax.legend(loc='upper right', fontsize=8)
    ax.set_title(f'{sc["id"]} / {run} — path '
                 f'{np.hypot(np.diff(d["x"]), np.diff(d["y"])).sum():.1f} m, '
                 f'final {d["dist"][-1]:.2f} m ({d["state"][-1]})', fontsize=9)
    fig.savefig(FIG / sc['id'] / f'path3d_{run}.png', dpi=180, bbox_inches='tight')
    plt.close(fig)


def comparison(sc, results):
    fig, ax = plt.subplots(figsize=(9, 6.3), constrained_layout=True)
    img = terrain_image(sc)
    if img is not None:
        ax.imshow(img, extent=(-80, 80, -80, 80), origin='upper',
                  cmap='terrain', vmin=0, vmax=4)
    else:
        ax.set_facecolor('#e8f0e0')
    draw_boxes(ax, sc)
    colors = {'a3d': 'black', 'a3de': 'C3'}
    for run in RUNS:
        csv = DATA / sc['id'] / f'{run}.csv'
        if not csv.exists() or csv.stat().st_size < 100:
            continue
        d = np.genfromtxt(csv, delimiter=',', names=True, dtype=None, encoding='utf-8')
        ax.plot(d['x'], d['y'], color=colors[run], lw=1.4, label=run)
    ax.scatter([0], [0], c='lime', s=60, marker='o', edgecolors='k', zorder=8)
    ax.scatter([sc['goal'][0]], [sc['goal'][1]], c='yellow', s=180, marker='*',
               edgecolors='k', zorder=8)
    ax.set_xlim(*sc['xlim']); ax.set_ylim(*sc['ylim']); ax.set_aspect('equal')
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
    ax.set_title(f'E2 {sc["id"]}: A3D vs A3D-E V1.2')
    ax.legend(fontsize=8); ax.grid(alpha=.3)
    txt = 'run    path[m]  final[m]  state     t[s]\n'
    for r in results:
        txt += f'{r[0]:6s} {r[1]:7.1f}  {r[2]:7.2f}  {r[3]:9s} {r[4]:6.1f}\n'
    fig.text(0.02, 0.02, txt, family='monospace', fontsize=8, va='bottom')
    fig.savefig(FIG / sc['id'] / 'comparison.png', dpi=170, bbox_inches='tight')
    plt.close(fig)
    print(txt)


def main():
    for sc in SCEN:
        out = FIG / sc['id']
        out.mkdir(parents=True, exist_ok=True)
        results = []
        for run in RUNS:
            csv = DATA / sc['id'] / f'{run}.csv'
            if csv.exists() and csv.stat().st_size >= 100:
                d = np.genfromtxt(csv, delimiter=',', names=True, dtype=None,
                                  encoding='utf-8')
                results.append((run,
                                float(np.hypot(np.diff(d['x']), np.diff(d['y'])).sum()),
                                float(d['dist'][-1]), str(d['state'][-1]),
                                float(d['t'][-1])))
            d = load_pick(sc, run)
            if d is None:
                continue
            title = f'{sc["id"]} / {run}'
            plot_tfsf(d, str(out / f'tfsf_{run}.png'))
            cell_figure(d, out / f'cell_{run}.png', title)
            slam_figure(d, out / f'slam_{run}.png', title)
            virtual_figure(d, out / f'virtual_{run}.png', title)
            path3d(sc, run)
        comparison(sc, results)


if __name__ == '__main__':
    main()
