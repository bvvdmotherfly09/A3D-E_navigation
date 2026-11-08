#!/usr/bin/env python3
"""Publication-quality figures from an A3D debug snapshot.

    ros2 run a3d_nav plot_a3d_debug --snapshot dump/snapshot_01.pkl \
        --out-prefix docs/a3d --which all

Produces:
  <prefix>_dbscan.png : polar scatter before/after DBSCAN occlusion filtering
  <prefix>_tfsf.png   : radial (sector x cell) attractive-field heatmap with
                        cell boundaries + 1D TFSH/VFH histogram
  <prefix>_svd.png    : three terrain cells: points + SVD-fitted planes

The snapshot is produced by a3d_node when `debug_dir` is set.
"""

import argparse
import math
import os
import pickle

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

from a3d_nav.a3d_core import A3DParams, evaluate
from matplotlib import cm


# --------------------------------------------------------------------------- #
def load_snapshot(path: str) -> dict:
    with open(path, 'rb') as f:
        return pickle.load(f)


# --------------------------------------------------------------------------- #
def plot_dbscan(d: dict, out: str) -> None:
    secs = d['sector_debug']
    fig = plt.figure(figsize=(13, 6))
    ax0 = fig.add_subplot(1, 2, 1, projection='polar')
    ax1 = fig.add_subplot(1, 2, 2, projection='polar')
    cmap = plt.get_cmap('tab20')

    n_before = sum(s['n_before'] for s in secs)
    n_after = sum(s['n_after'] for s in secs)
    gap_sectors = []

    for s in secs:
        alpha = s['angle']
        if s['n_before'] == 0:
            continue
        # local (lateral, radial) -> polar angle measured from the sector axis
        th = alpha + np.arctan2(s['lateral'], s['radial'])
        r = s['radial']
        labels = s['labels']
        keep = s['keep']
        base = cmap((s['sector'] % 20) / 19.0)
        col = np.tile(np.array(base), (len(labels), 1))
        ax0.scatter(th, r, c=col, s=14, alpha=0.85, linewidths=0)
        dropped = ~keep
        if dropped.any():
            ax0.scatter(th[dropped], r[dropped], facecolors='none', edgecolors='red',
                        s=22, linewidths=0.8)
        ax1.scatter(th[keep], r[keep], c=col[keep], s=14, alpha=0.85, linewidths=0)
        if s['gap_found']:
            gap_sectors.append(s)

    for ax, title, cnt in [(ax0, 'before DBSCAN  (red = dropped)', n_before),
                           (ax1, 'after DBSCAN occlusion filter', n_after)]:
        ax.set_theta_zero_location('E')
        ax.set_theta_direction(1)
        ax.set_rlim(0, d['params']['a3d']['r_max'] + 0.5)
        ax.set_rticks([2, 4, 6])
        ax.set_title(f'{title}\n{cnt} points', fontsize=10)
        ax.grid(alpha=0.35)
        ax.tick_params(labelsize=7)

    # annotate the strongest gap
    if gap_sectors:
        s = max(gap_sectors, key=lambda q: q['n_before'] - q['n_after'])
        cs = sorted(s['clusters'], key=lambda c: c['r_min'])
        gaps = [(cs[i + 1]['r_min'] - cs[i]['r_max']) for i in range(len(cs) - 1)]
        gmax = max(gaps) if gaps else 0.0
        ax1.annotate(f"sector {s['sector']} ({math.degrees(s['angle']):.0f}°):\n"
                     f"gap {gmax:.1f} m, {s['n_before'] - s['n_after']} pts dropped",
                     xy=(s['angle'], s['radial'].max() * 0.8),
                     xytext=(s['angle'] + 0.6, d['params']['a3d']['r_max'] + 0.2),
                     fontsize=8, color='red',
                     arrowprops=dict(arrowstyle='->', color='red', lw=0.8))

    fig.suptitle('DBSCAN occlusion filtering on the fused local map '
                 f"(eps={d['params']['a3d']['dbscan_eps']} m, "
                 f"min_samples={d['params']['a3d']['dbscan_min_samples']}, "
                 f"gap>{d['params']['a3d']['gap_threshold']} m)",
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(out, dpi=140, bbox_inches='tight')
    plt.close(fig)
    print(f'saved {out}')


# --------------------------------------------------------------------------- #
def plot_tfsf(d: dict, out: str) -> None:
    ti = np.asarray(d['ti'])              # (N, M)
    h = np.asarray(d['h'])
    lam = np.asarray(d['lam'])
    angles = np.asarray(d['angles'])
    n, m = ti.shape
    p = d['params']['a3d']
    width = 2 * np.pi / n
    weights = lam[:, None] * ti           # attraction density per cell
    vmax = max(float(weights.max()), 1e-6)

    fig = plt.figure(figsize=(15, 6.5))
    ax = fig.add_subplot(1, 2, 1, projection='polar')
    ax.set_theta_zero_location('E')
    ax.set_theta_direction(1)

    for i in range(n):
        for k in range(m):
            r0 = p['r_min'] + k * p['cell_size']
            ax.bar(angles[i], p['cell_size'] * 0.96, width=width * 0.96,
                   bottom=r0, color=cm.viridis(weights[i, k] / vmax),
                   edgecolor='black', linewidth=0.45, alpha=0.95)
    # sector boundaries (radial lines) and cell arcs
    for i in range(n):
        a = angles[i] - width / 2
        ax.plot([a, a], [p['r_min'], p['r_max']], color='0.25', lw=0.5, ls=':')
    for k in range(m + 1):
        rr = p['r_min'] + k * p['cell_size']
        th = np.linspace(0, 2 * np.pi, 361)
        ax.plot(th, np.full_like(th, rr), color='0.35', lw=0.35, ls=':')

    # force and goal directions
    if np.linalg.norm(d['force']) > 1e-9:
        ax.annotate('', xy=(d['theta'], p['r_max'] * 0.92), xytext=(0, 0),
                    arrowprops=dict(arrowstyle='-|>', color='magenta', lw=2.2))
    ax.annotate('', xy=(d['goal_bearing'], p['r_max'] * 0.92), xytext=(0, 0),
                arrowprops=dict(arrowstyle='-|>', color='lime', lw=1.4,
                                linestyle='--'))
    ax.set_rlim(0, p['r_max'] + 0.4)
    ax.set_rticks([2, 4, 6])
    ax.set_title(f"radial attractive-field heatmap  λ_i·TI(i,k)\n"
                 f"θ_R={math.degrees(d['theta']):+.1f}°, "
                 f"v_R={d['v_ratio']:.2f}, i_goal={d['i_goal']}", fontsize=10)
    ax.tick_params(labelsize=7)

    sm = cm.ScalarMappable(cmap=cm.viridis,
                           norm=plt.Normalize(vmin=0, vmax=vmax))
    sm.set_array([])
    cb = fig.colorbar(sm, ax=ax, shrink=0.75, pad=0.08)
    cb.set_label('λ_i · TI  (attraction per cell)')

    # 1D TFSH / VFH histogram
    axh = fig.add_subplot(1, 2, 2)
    th = np.concatenate([angles, [2 * np.pi]])
    hh = np.concatenate([h, [h[0]]])
    ll = np.concatenate([lam, [lam[0]]])
    axh.step(th, hh, where='mid', color='tab:blue', lw=1.8, label='h_i (TFSH)')
    axl = axh.twinx()
    axl.step(th, ll, where='mid', color='tab:orange', lw=1.2, ls='--',
             label='λ_i (steering)')
    axl.set_ylim(0, max(1.05, float(lam.max()) * 1.08))
    axl.set_ylabel('λ_i', color='tab:orange')
    axl.tick_params(axis='y', colors='tab:orange')
    axh.plot(angles[d['i_goal']], h[d['i_goal']], 'o', color='green', ms=7,
             label='i_goal')
    axh.axvline(d['theta'], color='magenta', lw=1.2, ls=':',
                label=f'θ_R={math.degrees(d["theta"]):+.0f}°')
    axh.set_xlim(0, 2 * np.pi)
    axh.set_ylim(0, 1.05)
    axh.set_xticks(np.linspace(0, 2 * np.pi, 9))
    axh.set_xticklabels([f'{int(math.degrees(x))}°' for x in np.linspace(0, 2 * np.pi, 9)],
                        fontsize=8)
    axh.set_xlabel('sector direction [deg]')
    axh.set_ylabel('coefficient')
    axh.grid(alpha=0.3)
    lines1, labels1 = axh.get_legend_handles_labels()
    lines2, labels2 = axl.get_legend_handles_labels()
    axh.legend(lines1 + lines2, labels1 + labels2, fontsize=8, loc='best')
    axh.set_title('TFSH / VFH histogram and steering factor', fontsize=10)

    fig.suptitle('A3D attractive field: sector × radial-cell discretisation '
                 f"(N={n}, M={m}, r={p['r_min']:.1f}–{p['r_max']:.1f} m)",
                 fontsize=11, y=1.02)
    fig.tight_layout()
    fig.savefig(out, dpi=140, bbox_inches='tight')
    plt.close(fig)
    print(f'saved {out}')


# --------------------------------------------------------------------------- #
def _plane_patch(points: np.ndarray, normal: np.ndarray):
    c = points.mean(axis=0)
    _, _, vt = np.linalg.svd(points - c, full_matrices=False)
    u, v = vt[0], vt[1]
    a = (points - c) @ u
    b = (points - c) @ v
    au, bu = np.linspace(a.min(), a.max(), 6), np.linspace(b.min(), b.max(), 6)
    A, B = np.meshgrid(au, bu)
    P = c[None, None, :] + A[..., None] * u[None, None, :] + B[..., None] * v[None, None, :]
    return P, c, u, v


def _pick_cells(d: dict):
    cells = list(d['cell_debug'].values())
    if not cells:
        return []
    valid = [c for c in cells if not c.get('blocked', False)]
    flat = min(valid or cells, key=lambda c: abs(c['pitch']) + 0.5 * abs(c['roll']))
    slope = max([c for c in valid if 0.12 < c['pitch'] < 0.55] or valid or cells,
                key=lambda c: c['count'])
    blocked = max([c for c in cells if c.get('blocked', False)] or
                  [c for c in cells if c['pitch'] > 0.55] or cells,
                  key=lambda c: c['count'])
    picked, seen = [], set()
    for c in (flat, slope, blocked):
        key = (c['sector'], c['cell'])
        if key not in seen:
            seen.add(key)
            picked.append(c)
    return picked


def plot_svd(d: dict, out: str, cell_source: str = 'scan') -> None:
    if cell_source == 'scan':
        # single-frame cells show the raw terrain geometry (the fused map cells
        # are already averaged/registered and better used for the field plots)
        p = A3DParams(**d['params']['a3d'])
        res = evaluate(np.asarray(d['scan']), p, d['goal_bearing'], collect_debug=True)
        d = dict(d)
        d['cell_debug'] = res.cell_debug
    picked = _pick_cells(d)
    if not picked:
        print('no cell debug data in snapshot')
        return
    fig = plt.figure(figsize=(15, 5.2))
    for idx, c in enumerate(picked):
        ax = fig.add_subplot(1, len(picked), idx + 1, projection='3d')
        pts = np.asarray(c['points'])
        n = np.asarray(c['normal'])
        P, ctr, u, v = _plane_patch(pts, n)
        ax.plot_surface(P[..., 0], P[..., 1], P[..., 2], alpha=0.45,
                        color='tab:cyan', edgecolor='none')
        ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], c=pts[:, 2], cmap='viridis',
                   s=12, depthshade=False)
        ax.quiver(ctr[0], ctr[1], ctr[2], n[0] * 0.20, n[1] * 0.20, n[2] * 0.20,
                  color='red', arrow_length_ratio=0.25, lw=1.6)
        ax.set_xlabel('lateral [m]', fontsize=8)
        ax.set_ylabel('radial [m]', fontsize=8)
        ax.set_zlabel('z [m]', fontsize=8)
        ax.tick_params(labelsize=7)
        tag = 'blocked' if c.get('blocked', False) else 'traversable'
        ax.set_title(f"cell (sector {c['sector']}, k={c['cell']}) — {tag}\n"
                     f"pitch={math.degrees(c['pitch']):.1f}°, "
                     f"roll={math.degrees(c['roll']):.1f}°, "
                     f"TI={c['ti']:.2f}, n={c['count']}", fontsize=9)
        try:
            ax.set_box_aspect((1.0, 1.0, 0.35))
        except Exception:
            pass

    fig.suptitle('Terrain cells: raw points (colour = z), SVD-fitted plane, '
                 'normal vector', fontsize=11, y=0.99)
    fig.subplots_adjust(top=0.80)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out, dpi=140, bbox_inches='tight')
    plt.close(fig)
    print(f'saved {out}')


# --------------------------------------------------------------------------- #
def plot_map_compare(d: dict, out: str) -> None:
    scan = np.asarray(d['scan'])
    cloud = np.asarray(d['cloud'])
    rmax = d['params']['a3d']['r_max']
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.6))
    for ax, pts, title in [(axes[0], scan, 'single lidar frame'),
                           (axes[1], cloud, 'fused local map (IMU + odometry + height ICP)')]:
        sc = ax.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], s=3, cmap='viridis',
                        vmin=-1.0, vmax=3.5, linewidths=0)
        ax.set_aspect('equal')
        ax.set_xlim(-1.5, rmax + 1.0)
        ax.set_ylim(-(rmax + 1.0) * 0.75, (rmax + 1.0) * 0.75)
        for rr in (2, 4, 6, 8):
            ax.add_patch(plt.Circle((0, 0), rr, fill=False, color='0.6', lw=0.5, ls=':'))
        ax.plot([0], [0], 'o', color='red', ms=5)
        ax.set_xlabel('x [m]')
        ax.set_ylabel('y [m]')
        ax.set_title(f'{title}\n{len(pts)} points', fontsize=9)
        ax.grid(alpha=0.2)
    cb = fig.colorbar(sc, ax=axes, shrink=0.8)
    cb.set_label('z in body frame [m]')
    fig.suptitle('Multi-frame fusion: the fused map fills the lidar blind zone '
                 'and densifies the terrain', fontsize=11)
    fig.savefig(out, dpi=140, bbox_inches='tight')
    plt.close(fig)
    print(f'saved {out}')


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--snapshot', required=True)
    ap.add_argument('--out-prefix', default='a3d_debug')
    ap.add_argument('--which', default='all',
                    choices=['all', 'dbscan', 'tfsf', 'svd', 'map'])
    ap.add_argument('--cell-source', default='scan', choices=['scan', 'map'])
    args = ap.parse_args()

    d = load_snapshot(args.snapshot)
    prefix = args.out_prefix
    os.makedirs(os.path.dirname(os.path.abspath(prefix)) or '.', exist_ok=True)
    if args.which in ('all', 'dbscan'):
        plot_dbscan(d, prefix + '_dbscan.png')
    if args.which in ('all', 'tfsf'):
        plot_tfsf(d, prefix + '_tfsf.png')
    if args.which in ('all', 'svd'):
        plot_svd(d, prefix + '_svd.png', args.cell_source)
    if args.which in ('all', 'map'):
        plot_map_compare(d, prefix + '_map.png')


if __name__ == '__main__':
    main()
