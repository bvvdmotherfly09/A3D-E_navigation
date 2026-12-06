#!/usr/bin/env python3
"""Key-frame figures: M1 (15 m 3D), M2 (2.5D ground), A3D output/status, terrain.

Usage:
  python3 runs/plot_keyframe.py --run runs/keyframe/concave/a3de_kf \
      --out-prefix docs/keyframe --which all

It auto-selects one "approach" key-frame and one "trap/escape" key-frame from
the run's m1m2/*.npz dumps and debug/snapshot_*.pkl, then writes:
  <prefix>_3d_env.png     terrain + truth trajectory + M1 + M2 + robot
  <prefix>_a3d.png        M2 top view / sectors, TFSH, TFSI, status
  <prefix>_m1m2.png       M1 vs M2 close-up + cross-section
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os

import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.lines import Line2D
from matplotlib.patches import Polygon

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'Noto Sans CJK TC',
                                   'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

WORLD_SIZE = 160.0
WORLD_HEIGHT = 4.0
TAG = ''


# --------------------------------------------------------------------------- #
# data
# --------------------------------------------------------------------------- #
class Terrain:
    def __init__(self, path: str) -> None:
        img = np.asarray(Image.open(path).convert('L')).astype(float)
        self.img = img / 255.0 * WORLD_HEIGHT
        self.n = self.img.shape[0]
        self.z0 = float(self.height(0.0, 0.0))

    def height(self, x, y):
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        c = (x / WORLD_SIZE + 0.5) * (self.n - 1)
        r = (0.5 - y / WORLD_SIZE) * (self.n - 1)
        ci = np.clip(np.rint(c).astype(int), 0, self.n - 1)
        ri = np.clip(np.rint(r).astype(int), 0, self.n - 1)
        return self.img[ri, ci]

    def rel(self, x, y):
        return self.height(x, y) - self.z0


def load_keyframe(path: str) -> dict:
    z = np.load(path, allow_pickle=False)
    stats = {}
    try:
        stats = json.loads(str(z['stats'].item()))
    except Exception:
        pass
    return {
        'path': path,
        'm1': np.asarray(z['m1'], dtype=float),
        'm2': np.asarray(z['m2'], dtype=float),
        'pose': np.asarray(z['pose'], dtype=float),
        'stamp': float(z['stamp']),
        'stats': stats,
    }


def load_snapshot(path: str) -> dict:
    import pickle
    with open(path, 'rb') as f:
        return pickle.load(f)


def load_truth(path: str):
    ts, xs, ys = [], [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get('src') != 'true':
                continue
            try:
                ts.append(float(r['stamp']))
                xs.append(float(r['x']))
                ys.append(float(r['y']))
            except (KeyError, ValueError):
                pass
    return np.asarray(ts), np.asarray(xs), np.asarray(ys)


def align_z(kf, terrain) -> float:
    """Shift the LIO-frame z onto the heightmap for display.

    The map z has a slow gauge/drift; the 2.5D surface is what matters.  Use
    the median M2-vs-heightmap difference within 8 m, and ignore an insane
    value (LIO z collapse) instead of shifting the whole scene.
    """
    m2 = kf['m2']
    if len(m2) < 100:
        return 0.0
    pose = kf['pose']
    near = np.hypot(m2[:, 0] - pose[0], m2[:, 1] - pose[1]) < 8.0
    if int(near.sum()) < 50:
        return 0.0
    dz = float(np.median(m2[near, 2] - terrain.rel(m2[near, 0], m2[near, 1])))
    return -dz if abs(dz) < 5.0 else 0.0


def load_lio(path: str):
    ts, xs, ys = [], [], []
    with open(path) as f:
        for r in csv.DictReader(f):
            if r.get('src') != 'lio':
                continue
            try:
                ts.append(float(r['stamp']))
                xs.append(float(r['x']))
                ys.append(float(r['y']))
            except (KeyError, ValueError):
                pass
    return np.asarray(ts), np.asarray(xs), np.asarray(ys)


def _nearest(items, stamp, key='stamp'):
    if not items:
        return None
    return min(items, key=lambda d: abs(float(d[key]) - float(stamp)))


def choose_pairs(run_dir: str, tmin: float = 70.0, tmax: float = 190.0):
    kfs = [load_keyframe(p) for p in sorted(glob.glob(
        os.path.join(run_dir, 'm1m2', 'keyframe_*.npz')))]
    snaps = [load_snapshot(p) for p in sorted(glob.glob(
        os.path.join(run_dir, 'debug', 'snapshot_*.pkl')))]
    if not kfs or not snaps:
        raise SystemExit(f'need keyframes and snapshots under {run_dir}')
    for s in snaps:
        s['_h_pos'] = int(np.sum(np.asarray(s['h']) > 0.01))
        s['_escape'] = (s.get('escape') or {}).get('mode', 'NAVIGATE')
    # trap: prefer an ESCAPE snapshot, then the fewest positive sectors,
    # then the closest to t=130 s.
    trap_snaps = [s for s in snaps
                  if tmin <= float(s['stamp']) <= tmax]
    if not trap_snaps:
        trap_snaps = snaps
    trap = max(trap_snaps, key=lambda s: (
        10 * (s['_escape'] == 'ESCAPE')
        + 5 * (s['_h_pos'] == 0)
        - abs(float(s['stamp']) - 0.5 * (tmin + tmax)) * 0.02))
    # approach: a healthy NAVIGATE snapshot before the trap.
    cand = [s for s in snaps
            if s['_escape'] == 'NAVIGATE' and s['_h_pos'] >= 8
            and 40.0 <= float(s['stamp']) <= 110.0]
    approach = max(cand, key=lambda s: s['_h_pos']) if cand else _nearest(
        snaps, 85.0)
    return {
        'approach': (_nearest(kfs, approach['stamp']), approach),
        'trap': (_nearest(kfs, trap['stamp']), trap),
        'all_kfs': kfs,
        'all_snaps': snaps,
    }


# --------------------------------------------------------------------------- #
# 3D environment
# --------------------------------------------------------------------------- #
def plot_3d_env(kf, snap, terrain, truth, out, lio=None):
    dz = align_z(kf, terrain)
    m1, m2 = kf['m1'].copy(), kf['m2'].copy()
    m1[:, 2] += dz
    m2[:, 2] += dz
    pose = kf['pose'].copy()
    pose[2] += dz
    fig = plt.figure(figsize=(12, 9))
    ax = fig.add_subplot(111, projection='3d')

    xs = np.linspace(-2.0, 30.0, 129)
    ys = np.linspace(-15.0, 15.0, 121)
    X, Y = np.meshgrid(xs, ys)
    Z = terrain.rel(X, Y)
    ax.plot_surface(X, Y, Z, cmap='terrain', alpha=0.55, linewidth=0,
                    antialiased=True, rstride=2, cstride=2, zorder=1)

    tt, tx, ty = truth
    keep = (tx >= -2) & (tx <= 30) & (ty >= -15) & (ty <= 15)
    if keep.any():
        ax.plot(tx[keep], ty[keep], terrain.rel(tx[keep], ty[keep]) + 0.10,
                color='tab:orange', lw=1.8, label='真值轨迹', zorder=5)

    lim = (np.hypot(m1[:, 0] - pose[0], m1[:, 1] - pose[1]) < 16)
    ax.scatter(m1[lim, 0], m1[lim, 1], m1[lim, 2], c='0.2', s=0.15,
               alpha=0.06, depthshade=False, label='M1：15 m 3D 点云', zorder=2)
    sc = ax.scatter(m2[:, 0], m2[:, 1], m2[:, 2], c=m2[:, 2], cmap='viridis',
                    s=3.0, alpha=1.0, depthshade=False,
                    label='M2：2.5D 地面', zorder=10)
    fig.colorbar(sc, ax=ax, shrink=0.55, pad=0.08, label='M2 z（已对齐）[m]')

    ax.quiver(pose[0], pose[1], pose[2] + 0.15,
              math.cos(pose[3]), math.sin(pose[3]), 0.0,
              length=2.0, color='red', lw=4.0, arrow_length_ratio=0.25)
    ax.scatter([pose[0]], [pose[1]], [pose[2] + 0.20], c='red', s=90,
               marker='o', edgecolors='white', linewidths=0.8,
               label='机器人', zorder=20)
    ax.text(pose[0], pose[1], pose[2] + 0.55, 'robot', color='red',
            fontsize=9, zorder=21)
    if truth is not None and len(truth[0]):
        jt = int(np.argmin(np.abs(truth[0] - float(kf['stamp']))))
        tx0, ty0 = float(truth[1][jt]), float(truth[2][jt])
        tz0 = float(terrain.rel(tx0, ty0)) + 0.15
        ax.scatter([tx0], [ty0], [tz0], c='black', s=90, marker='P',
                   label=f'真值@t ({tx0:.1f},{ty0:.1f})', zorder=25)
        ax.plot([pose[0], tx0], [pose[1], ty0], [pose[2] + 0.2, tz0],
                'k--', lw=1.1)
        ax.text(0.5 * (pose[0] + tx0), 0.5 * (pose[1] + ty0),
                pose[2] + 0.5,
                f'LIO-truth {math.hypot(pose[0]-tx0, pose[1]-ty0):.1f} m',
                color='black', fontsize=8)
    xmax = 30.0
    if lio is not None and len(lio[0]):
        jl = int(np.argmin(np.abs(lio[0] - float(snap['stamp']))))
        lx, ly = float(lio[1][jl]), float(lio[2][jl])
        xmax = max(xmax, lx + 2.0)
        ax.scatter([lx], [ly], [terrain.rel(lx, ly) + 0.2],
                   c='magenta', marker='X', s=140, edgecolors='k',
                   label='LIO raw', zorder=26)
        ax.plot([float(truth[1][jt]), lx], [float(truth[2][jt]), ly],
                [float(terrain.rel(truth[1][jt], truth[2][jt])) + 0.2,
                 terrain.rel(lx, ly) + 0.2], 'm--', lw=1.2)
        ax.text2D(
            0.02, 0.98,
            f"LIO raw   ({lx:.1f}, {ly:.1f})\n"
            f"A3D ENU   ({pose[0]:.1f}, {pose[1]:.1f})\n"
            f"truth     ({float(truth[1][jt]):.1f}, {float(truth[2][jt]):.1f})\n"
            f"raw-truth {math.hypot(lx - float(truth[1][jt]), ly - float(truth[2][jt])):.1f} m",
            transform=ax.transAxes, fontsize=10, va='top',
            bbox=dict(boxstyle='round', facecolor='white', alpha=0.85))
    gx, gy = float(snap['goal'][0]), float(snap['goal'][1])
    ax.scatter([gx], [gy], [terrain.rel(gx, gy) + 0.2], c='lime', s=220,
               marker='*', edgecolors='k', linewidths=0.5, label='目标')

    # escape virtual point / anchor if present
    esc = snap.get('escape') or {}
    vp = esc.get('virtual_point')
    if vp:
        ax.scatter([vp[0]], [vp[1]], [pose[2]], c='magenta', s=80,
                   marker='X', label='逃逸虚拟点')
    anc = esc.get('anchor')
    if anc:
        ax.scatter([anc[0]], [anc[1]], [pose[2]], c='orange', s=50,
                   marker='s', label='ESCAPE anchor')

    ax.set_xlim(0, xmax)
    ax.set_ylim(-15, 15)
    ax.set_zlim(-1.0, 5.0)
    ax.set_xlabel('x / East [m]')
    ax.set_ylabel('y / North [m]')
    ax.set_zlabel('z - z(0,0) [m]')
    ax.view_init(elev=32, azim=-65)
    ax.set_title(
        f"{TAG}关键帧 t={kf['stamp']:.1f}s  M1={len(m1)} 点  M2={len(m2)} 点  "
        f"状态={snap.get('state','?')}  ESCAPE={esc.get('mode','-')}",
        fontsize=13, pad=12)
    ax.legend(loc='lower left', fontsize=8, framealpha=0.9)
    fig.tight_layout()
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print('wrote', out)


# --------------------------------------------------------------------------- #
# A3D panels
# --------------------------------------------------------------------------- #
def _body_to_world(pts_body, pose):
    c, s = math.cos(pose[3]), math.sin(pose[3])
    out = np.empty_like(pts_body)
    out[:, 0] = c * pts_body[:, 0] - s * pts_body[:, 1] + pose[0]
    out[:, 1] = s * pts_body[:, 0] + c * pts_body[:, 1] + pose[1]
    if pts_body.shape[1] > 2:
        out[:, 2] = pts_body[:, 2]
    return out


def plot_a3d(kf, snap, terrain, out, truth=None, lio=None):
    pose = np.asarray(snap['pose'], dtype=float)
    angles = np.asarray(snap['angles'], dtype=float)
    h = np.asarray(snap['h'], dtype=float)
    cand = np.asarray(snap['candidates'], dtype=bool)
    best = int(snap['best_path'])
    theta = float(snap['theta'])
    v_ratio = float(snap['v_ratio'])
    gb = float(snap['goal_bearing'])
    esc = snap.get('escape') or {}
    m2 = kf['m2'].copy()
    dz = align_z(kf, terrain)
    m2[:, 2] += dz

    fig = plt.figure(figsize=(15, 11))
    fig.suptitle(
        f"{TAG}A3D 在 M2 上的关键帧  t={kf['stamp']:.1f}s "
        f"(snap {float(snap['stamp']):.1f}s)  "
        f"state={snap.get('state','?')}  escape={esc.get('mode','-')}  "
        f"reason={esc.get('reason','')}", fontsize=13)

    # ---- (1) top view: M2 + sectors + selected path -----------------------
    ax = fig.add_subplot(2, 2, 1)
    near = (np.hypot(m2[:, 0] - pose[0], m2[:, 1] - pose[1]) < 7.0)
    sc = ax.scatter(m2[near, 0], m2[near, 1], c=m2[near, 2], cmap='viridis',
                    s=5, alpha=0.55, label='M2')
    r0, r1, hw = 0.6, 6.0, 0.285
    for i, a in enumerate(angles):
        d = np.array([math.cos(a), math.sin(a)])
        p = np.array([-math.sin(a), math.cos(a)])
        if bool(cand[i]):
            poly_b = np.array([d * r0 + p * hw, d * r1 + p * hw,
                               d * r1 - p * hw, d * r0 - p * hw])
            poly_w = _body_to_world(poly_b, pose)
            ax.add_patch(Polygon(poly_w, closed=True, facecolor='tab:green',
                                 edgecolor='darkgreen', lw=0.5,
                                 alpha=0.10 + 0.18 * float(np.clip(h[i], 0, 1))))
        # centreline makes the SS-Map visible even where h is small
        seg_b = np.array([[d[0] * r0, d[1] * r0], [d[0] * r1, d[1] * r1]])
        seg_w = _body_to_world(seg_b, pose)
        ax.plot(seg_w[:, 0], seg_w[:, 1],
                color=('darkgreen' if cand[i] else '0.55'),
                lw=(1.2 if cand[i] else 0.4),
                alpha=(0.9 if cand[i] else 0.35))
        if bool(cand[i]):
            mid = _body_to_world(
                np.array([[d[0] * 5.0, d[1] * 5.0]]), pose)[0]
            ax.text(mid[0], mid[1], f'{i}\nh={h[i]:.2f}', fontsize=6,
                    color='darkgreen', ha='center', va='center')
    # selected path / force
    for vec, col, lab in [((math.cos(theta), math.sin(theta)), 'red',
                           'θ_R / best path'),
                          ((snap['force'][0], snap['force'][1]), 'tab:blue',
                           'F_R')]:
        if np.hypot(*vec) > 1e-6:
            d = np.array(vec) / (np.hypot(*vec) + 1e-9)
            p0 = np.array([pose[0], pose[1]])
            p1 = p0 + d * 3.0
            ax.annotate('', xy=p1, xytext=p0,
                        arrowprops=dict(arrowstyle='-|>', color=col, lw=2.4))
            ax.text(p1[0], p1[1], lab, color=col, fontsize=8)
    c, s = math.cos(pose[3]), math.sin(pose[3])
    ax.annotate('', xy=(pose[0] + 1.0 * c, pose[1] + 1.0 * s),
                xytext=(pose[0], pose[1]),
                arrowprops=dict(arrowstyle='-|>', color='red', lw=1.2, ls='--'))
    if truth is not None and len(truth[0]):
        jt = int(np.argmin(np.abs(truth[0] - float(kf['stamp']))))
        tx0, ty0 = float(truth[1][jt]), float(truth[2][jt])
        ax.scatter([tx0], [ty0], c='black', s=90, marker='P',
                   label=f'真值@t ({tx0:.1f},{ty0:.1f})', zorder=25)
        ax.plot([pose[0], tx0], [pose[1], ty0], 'k--', lw=1.1)
        ax.text(0.5 * (pose[0] + tx0), 0.5 * (pose[1] + ty0),
                f'LIO-truth {math.hypot(pose[0]-tx0, pose[1]-ty0):.1f} m',
                color='black', fontsize=8)
    gx, gy = float(snap['goal'][0]), float(snap['goal'][1])
    ax.scatter([gx], [gy], c='lime', s=180, marker='*', edgecolors='k',
               label='目标')
    vp = esc.get('virtual_point')
    if vp:
        ax.scatter([vp[0]], [vp[1]], c='magenta', s=120, marker='X',
                   label='虚拟点')
    anc = esc.get('anchor')
    if anc:
        ax.scatter([anc[0]], [anc[1]], c='orange', s=70, marker='s',
                   edgecolors='k', label='ESCAPE anchor')
    ax.scatter([pose[0]], [pose[1]], c='red', s=60, zorder=20)
    ax.text(pose[0] + 0.2, pose[1] + 0.2, 'robot', color='red', fontsize=8)
    ax.set_aspect('equal')
    ax.set_xlim(pose[0] - 6.5, pose[0] + 6.5)
    ax.set_ylim(pose[1] - 6.5, pose[1] + 6.5)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title('M2 + SS-Map 扇区（绿=候选，透明度=h）')
    ax.legend(loc='upper right', fontsize=8)
    plt.colorbar(sc, ax=ax, shrink=0.7, label='M2 z（已对齐）[m]')

    # ---- (2) TFSH polar ---------------------------------------------------
    axp = fig.add_subplot(2, 2, 2, projection='polar')
    colors = ['tab:green' if c else '0.65' for c in cand]
    axp.bar(angles, h, width=2 * math.pi / len(angles) * 0.92,
            color=colors, alpha=0.85, edgecolor='k', linewidth=0.3)
    axp.plot([gb, gb], [0, 1.05], 'g--', lw=1.5, label='目标方位')
    axp.plot([theta, theta], [0, 1.05], 'r-', lw=1.8, label='θ_R')
    if best >= 0:
        axp.plot([angles[best], angles[best]], [0, 1.05], 'r:', lw=1.0)
    axp.set_ylim(0, 1.05)
    axp.set_title(f'TFSH  h_i   (max={h.max():.2f}, mean={h.mean():.2f})',
                  pad=14)
    axp.legend(loc='lower left', fontsize=8, bbox_to_anchor=(-0.05, -0.12))

    # ---- (3) TFSI heatmap -------------------------------------------------
    axh = fig.add_subplot(2, 2, 3)
    ti = np.asarray(snap['ti'], dtype=float)
    counts = np.asarray(snap['counts'], dtype=float)
    im = axh.imshow(ti, aspect='auto', origin='lower', cmap='viridis',
                    vmin=0, vmax=1)
    sparse = counts < 4
    axh.imshow(np.where(sparse, 1.0, np.nan), aspect='auto', origin='lower',
               cmap='Greys', vmin=0, vmax=1, alpha=0.45)
    if best >= 0:
        axh.axhline(best, color='red', lw=1.2, ls='--')
        axh.text(0.1, best + 0.15, f'best={best}', color='red', fontsize=8)
    axh.set_xlabel('cell index (径向 1 m)')
    axh.set_ylabel('sector (15°)')
    axh.set_title('TFSI / cell（灰=点数不足）')
    plt.colorbar(im, ax=axh, shrink=0.8, label='TI')

    # ---- (4) status -------------------------------------------------------
    axt = fig.add_subplot(2, 2, 4)
    axt.axis('off')
    stats = kf['stats']
    j = 0
    if truth is not None and len(truth[0]):
        j = int(np.argmin(np.abs(truth[0] - float(kf['stamp']))))
    lines = [
        f"keyframe stamp   : {kf['stamp']:.2f} s",
        f"snapshot stamp   : {float(snap['stamp']):.2f} s",
        f"state            : {snap.get('state','?')}",
        f"escape mode      : {esc.get('mode','-')}",
        f"escape reason    : {esc.get('reason','')}",
        f"escape level     : {esc.get('level', 0)}   chain={esc.get('chain_count', 0)}",
        f"pose (x,y,yaw)   : ({pose[0]:.2f}, {pose[1]:.2f}, "
        f"{math.degrees(pose[3]):.1f}°)",
        (f"truth / err      : ({float(truth[1][j]):.2f}, "
         f"{float(truth[2][j]):.2f}) / "
         f"{math.hypot(pose[0]-float(truth[1][j]), pose[1]-float(truth[2][j])):.2f} m"
         if (truth is not None and len(truth[0])) else "truth / err      : n/a"),
        (f"LIO raw / err    : ({float(lio[1][int(np.argmin(np.abs(lio[0]-float(snap['stamp']))))]):.2f}, "
         f"{float(lio[2][int(np.argmin(np.abs(lio[0]-float(snap['stamp']))))]):.2f}) / "
         f"{math.hypot(pose[0]-float(lio[1][int(np.argmin(np.abs(lio[0]-float(snap['stamp']))))]), pose[1]-float(lio[2][int(np.argmin(np.abs(lio[0]-float(snap['stamp']))))])):.2f} m"
         if (lio is not None and len(lio[0])) else "LIO raw / err    : n/a"),
        f"goal / dist      : ({snap['goal'][0]:.1f}, {snap['goal'][1]:.1f}) / "
        f"{float(snap['dist']):.2f} m",
        f"theta_R / v_R    : {math.degrees(theta):.1f}° / {v_ratio:.3f}",
        f"best / i_goal    : {best} / {int(snap['i_goal'])}",
        f"h max / mean     : {h.max():.3f} / {h.mean():.3f}",
        f"candidates       : {int(cand.sum())} / {len(cand)}",
        f"virtual sector   : {esc.get('virtual_sector', -1)}",
        f"virtual point    : {esc.get('virtual_point')}",
        f"anchor           : {esc.get('anchor')}",
        f"phase0 / phase   : {math.degrees(esc.get('phase0', 0.0)):.1f}° / "
        f"{math.degrees(esc.get('phase', 0.0)):.1f}°",
        f"M1 / M2 points   : {len(kf['m1'])} / {len(kf['m2'])}",
        f"M2 build         : {stats.get('build_ms', 0):.1f} ms, "
        f"components {stats.get('components', '?')}/"
        f"{stats.get('kept_components', '?')}",
        f"wall cells       : {stats.get('wall_cells', '?')}",
        f"spikes / filled  : {stats.get('n_spikes', '?')} / "
        f"{stats.get('n_filled', '?')}",
    ]
    axt.text(0.0, 0.98, '\n'.join(lines), va='top', ha='left',
             family='monospace', fontsize=10.5)
    axt.set_title('A3D / A3D-E 状态与 M1/M2 统计', fontsize=11)

    fig.tight_layout(rect=(0, 0, 1, 0.96))
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print('wrote', out)


# --------------------------------------------------------------------------- #
# M1 vs M2 close-up + cross-section
# --------------------------------------------------------------------------- #
def plot_m1m2(kf, snap, terrain, out):
    dz = align_z(kf, terrain)
    m1, m2 = kf['m1'].copy(), kf['m2'].copy()
    m1[:, 2] += dz
    m2[:, 2] += dz
    pose = kf['pose'].copy()
    pose[2] += dz
    fig = plt.figure(figsize=(16, 5.2))

    # (a) M1 close-up
    ax = fig.add_subplot(1, 3, 1, projection='3d')
    near = np.hypot(m1[:, 0] - pose[0], m1[:, 1] - pose[1]) < 8
    sc = ax.scatter(m1[near, 0], m1[near, 1], m1[near, 2], c=m1[near, 2],
                    cmap='turbo', s=1.2, alpha=0.85, depthshade=False)
    ax.set_xlim(pose[0] - 6.5, pose[0] + 6.5)
    ax.set_ylim(pose[1] - 6.5, pose[1] + 6.5)
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_zlabel('z [m]')
    ax.view_init(elev=25, azim=-60)
    ax.scatter([pose[0]], [pose[1]], [pose[2] + 0.25], c='red', s=50)
    ax.quiver(pose[0], pose[1], pose[2] + 0.25,
              math.cos(pose[3]), math.sin(pose[3]), 0,
              length=1.2, color='red', lw=2.0)
    ax.set_title(f'M1：15 m 3D 点云（{len(m1)} 点）')
    fig.colorbar(sc, ax=ax, shrink=0.55, pad=0.1, label='z [m]')

    # (b) M2 close-up
    ax2 = fig.add_subplot(1, 3, 2, projection='3d')
    near2 = np.hypot(m2[:, 0] - pose[0], m2[:, 1] - pose[1]) < 8
    sc2 = ax2.scatter(m2[near2, 0], m2[near2, 1], m2[near2, 2],
                      c=m2[near2, 2], cmap='viridis', s=3.0, alpha=0.95,
                      depthshade=False)
    ax2.set_xlim(pose[0] - 8, pose[0] + 8)
    ax2.set_ylim(pose[1] - 8, pose[1] + 8)
    ax2.set_xlabel('x [m]')
    ax2.set_ylabel('y [m]')
    ax2.set_zlabel('z [m]')
    ax2.view_init(elev=25, azim=-60)
    ax2.scatter([pose[0]], [pose[1]], [pose[2] + 0.25], c='red', s=50)
    ax2.quiver(pose[0], pose[1], pose[2] + 0.25,
               math.cos(pose[3]), math.sin(pose[3]), 0,
               length=1.2, color='red', lw=2.0)
    ax2.set_title(f'M2：2.5D 地面（{len(m2)} 点）')
    fig.colorbar(sc2, ax=ax2, shrink=0.55, pad=0.1, label='z [m]')

    # (c) cross-section along the body heading
    axc = fig.add_subplot(1, 3, 3)
    yaw = pose[3]
    c, s = math.cos(yaw), math.sin(yaw)

    def body(pts):
        dx, dy = pts[:, 0] - pose[0], pts[:, 1] - pose[1]
        return c * dx + s * dy, -s * dx + c * dy

    bx1, by1 = body(m1)
    bx2, by2 = body(m2)
    k1 = (np.abs(by1) < 0.45) & (bx1 > -3) & (bx1 < 8)
    k2 = (np.abs(by2) < 0.45) & (bx2 > -3) & (bx2 < 8)
    axc.scatter(bx1[k1], m1[k1, 2], c='0.55', s=8, alpha=0.55,
                label='M1 点（含垂直结构）')
    axc.scatter(bx2[k2], m2[k2, 2], c='tab:green', s=14, alpha=0.9,
                label='M2 地面')
    xx = np.linspace(-3, 8, 120)
    wx = pose[0] + c * xx
    wy = pose[1] + s * xx
    axc.plot(xx, terrain.rel(wx, wy), 'k--', lw=1.2, label='heightmap 真值')
    axc.axvline(0, color='red', lw=1.0, ls=':')
    axc.set_xlabel('机体系前向 x [m]')
    axc.set_ylabel('z [m]')
    axc.set_title('沿车头方向的剖面：M1 vs M2 vs 真值')
    axc.legend(fontsize=8)
    axc.grid(alpha=0.3)

    fig.suptitle(f"{TAG}关键帧 t={kf['stamp']:.1f}s：M1 保留垂直结构，M2 是单值地面",
                 fontsize=13)
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out, dpi=150)
    plt.close(fig)
    print('wrote', out)


# --------------------------------------------------------------------------- #
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run', required=True)
    ap.add_argument('--out-prefix', default='docs/keyframe')
    ap.add_argument('--world', default='src/ugv_gazebo/worlds/heightmap_concave.png')
    ap.add_argument('--truth', default='')
    ap.add_argument('--which', default='all',
                    choices=['all', '3d', 'a3d', 'm1m2'])
    ap.add_argument('--tmin', type=float, default=70.0)
    ap.add_argument('--tmax', type=float, default=190.0)
    ap.add_argument('--skip-approach', action='store_true')
    ap.add_argument('--tag', default='')
    args = ap.parse_args()

    run = os.path.abspath(args.run)
    truth_path = args.truth or os.path.join(run, 'truth.csv')
    terrain = Terrain(args.world)
    truth = load_truth(truth_path) if os.path.exists(truth_path) else (
        np.array([]), np.array([]), np.array([]))
    lio = load_lio(truth_path) if os.path.exists(truth_path) else (
        np.array([]), np.array([]), np.array([]))
    pairs = choose_pairs(run, args.tmin, args.tmax)
    global TAG
    TAG = (args.tag + ' ') if args.tag else ''
    os.makedirs(os.path.dirname(os.path.abspath(args.out_prefix)) or '.',
                exist_ok=True)

    # The trap frame is the main figure; also emit the approach frame.
    names = ('trap',) if args.skip_approach else ('trap', 'approach')
    for name in names:
        kf, snap = pairs[name]
        if kf is None or snap is None:
            continue
        suffix = '' if name == 'trap' else '_approach'
        print(f"== {name}: keyframe t={kf['stamp']:.1f}, "
              f"snapshot t={float(snap['stamp']):.1f}, "
              f"M1={len(kf['m1'])}, M2={len(kf['m2'])}")
        if args.which in ('all', '3d'):
            plot_3d_env(kf, snap, terrain, truth,
                        f'{args.out_prefix}{suffix}_3d_env.png', lio)
        if args.which in ('all', 'a3d'):
            plot_a3d(kf, snap, terrain,
                     f'{args.out_prefix}{suffix}_a3d.png', truth, lio)
        if args.which in ('all', 'm1m2'):
            plot_m1m2(kf, snap, terrain,
                      f'{args.out_prefix}{suffix}_m1m2.png')


if __name__ == '__main__':
    main()
