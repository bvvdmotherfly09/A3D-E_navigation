#!/usr/bin/env python3
"""Make paper figures from runs/paper_compare.

Usage:
    python3 runs/compare/make_paper_figs.py [--root runs/paper_compare]
                                           [--out docs/paper]

Figures:
  fig_trajectories.png     planner vs truth, four worlds
  fig_lio_drift.png        FAST-LIO drift vs truth and A3D error, flat/concave
  fig_failure_timeline.png concave S2: LIO error, A3D error, map health
  fig_success_rates.png    planner success rate by world
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

plt.rcParams['font.family'] = 'sans-serif'
plt.rcParams['font.sans-serif'] = ['Noto Sans CJK JP', 'Noto Sans CJK TC',
                                   'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

C_S15 = '#1f5fa8'
C_S2 = '#d95f02'
C_LIO = '#c62828'
C_TRUTH = '#555555'
C_MAP = '#9e9e9e'
C_VALID = '#2e7d32'
C_HMAX = '#6a1b9a'


def read_csv(path: Path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def fnum(row, key, default=float('nan')):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return float(default)


def xy(rows):
    ts = np.array([fnum(r, 'stamp') for r in rows], dtype=float)
    xs = np.array([fnum(r, 'x') for r in rows], dtype=float)
    ys = np.array([fnum(r, 'y') for r in rows], dtype=float)
    ok = np.isfinite(ts) & np.isfinite(xs) & np.isfinite(ys)
    return ts[ok], xs[ok], ys[ok]


def load_run(path: Path):
    run = read_csv(path / 'run.csv')
    truth = [r for r in read_csv(path / 'truth.csv') if r.get('src') == 'true']
    lio = [r for r in read_csv(path / 'truth.csv') if r.get('src') == 'lio']
    if not run or not truth:
        return None
    return {
        'run': run,
        'truth': truth,
        'lio': lio,
        'rt': np.array([fnum(r, 't') for r in run], dtype=float),
        'rx': np.array([fnum(r, 'x') for r in run], dtype=float),
        'ry': np.array([fnum(r, 'y') for r in run], dtype=float),
        'ts': xy(truth)[0], 'tx': xy(truth)[1], 'ty': xy(truth)[2],
        'lt': xy(lio)[0] if lio else np.array([]),
        'lx': xy(lio)[1] if lio else np.array([]),
        'ly': xy(lio)[2] if lio else np.array([]),
    }


def interp_error(rt, rx, ry, ts, tx, ty):
    if rt.size == 0 or ts.size < 2:
        return np.array([])
    order = np.argsort(ts)
    ts, tx, ty = ts[order], tx[order], ty[order]
    ex = np.interp(rt, ts, tx)
    ey = np.interp(rt, ts, ty)
    return np.hypot(rx - ex, ry - ey)


def find_run(root: Path, world: str, source: str, tag: str) -> Path | None:
    prefix = 'v15' if source == 'localmap_v15' else 'v2'
    p = root / world / f'{prefix}_{tag}'
    return p if (p / 'run.csv').exists() and (p / 'meta.txt').exists() else None


def tag_for(world: str) -> str:
    return 'flat_s1' if world == 'flat' else 's1'


def plot_trajectories(root: Path, out: Path) -> None:
    worlds = [
        ('flat', '特征稀疏平地 / featureless flat'),
        ('obst_field', '散布岩石平地 / obstacle field'),
        ('a3d_course', '坡面绕行 / slope course'),
        ('concave', '凹形脊线 / concave ridge'),
    ]
    fig, axs = plt.subplots(2, 2, figsize=(11, 9.2), constrained_layout=True)
    for ax, (world, title) in zip(axs.flat, worlds):
        tag = tag_for(world)
        s15 = find_run(root, world, 'localmap_v15', tag)
        s2 = find_run(root, world, 'fastlio_m2', tag)
        base = load_run(s15 or s2)
        if not base:
            ax.set_visible(False)
            continue
        ax.plot(base['tx'], base['ty'], color=C_TRUTH, lw=1.0, ls='--',
                label='真值 / truth')
        if s15:
            d = load_run(s15)
            ax.plot(d['rx'], d['ry'], color=C_S15, lw=2.0, label='S15: odom+2.5D')
        if s2:
            d = load_run(s2)
            ax.plot(d['rx'], d['ry'], color=C_S2, lw=2.0, label='S2: FAST-LIO+M2')
        ax.scatter([base['tx'][0]], [base['ty'][0]], c='k', s=25, marker='o', zorder=5)
        ax.scatter([base['tx'][-1]], [base['ty'][-1]], c='k', s=45, marker='*', zorder=5)
        if world in ('a3d_course', 'concave'):
            ax.set_aspect('equal', adjustable='box')
        else:
            ax.set_aspect('auto')
            ax.set_ylim(-1.0, 1.0)
        ax.set_title(title, fontsize=11)
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7.5, loc='upper right')
    fig.suptitle('Planner trajectory under identical conditions (seed s1)', fontsize=13)
    fig.savefig(out / 'fig_trajectories.png', dpi=180)
    plt.close(fig)


def plot_lio_drift(root: Path, out: Path) -> None:
    cases = [('flat', 'flat_s1', '特征稀疏平地 / flat'),
             ('concave', 's1', '凹形脊线 / concave')]
    fig, axs = plt.subplots(2, 2, figsize=(11, 9.2), constrained_layout=True)
    for col, (world, tag, title) in enumerate(cases):
        s15 = find_run(root, world, 'localmap_v15', tag)
        s2 = find_run(root, world, 'fastlio_m2', tag)
        d15 = load_run(s15) if s15 else None
        d2 = load_run(s2) if s2 else None
        base = d15 or d2
        ax = axs[0, col]
        ax.plot(base['tx'], base['ty'], color=C_TRUTH, ls='--', lw=1.0,
                label='真值 / truth')
        if d15:
            ax.plot(d15['rx'], d15['ry'], color=C_S15, lw=1.8,
                    label='S15 A3D (odom)')
        if d2:
            ax.plot(d2['rx'], d2['ry'], color=C_S2, lw=1.8,
                    label='S2 A3D (ENU)')
            ax.plot(d2['lx'], d2['ly'], color=C_LIO, lw=1.2, alpha=0.9,
                    label='S2 raw LIO')
        if col == 0:
            ax.set_aspect('auto')
            ax.set_ylim(-1.0, 1.0)
            if d2:
                e_lio = interp_error(d2['lt'], d2['lx'], d2['ly'],
                                     d2['ts'], d2['tx'], d2['ty'])
                if e_lio.size:
                    ax.text(7, 0.55,
                            f"S2 raw LIO max drift {np.nanmax(e_lio):.1f} m\n"
                            "stays near the origin while truth goes 30 m",
                            fontsize=7.2, color=C_LIO, va='center',
                            bbox=dict(facecolor='white', alpha=0.85,
                                      edgecolor='none', pad=1.5))
        else:
            ax.set_aspect('equal', adjustable='box')
        ax.set_title(title, fontsize=11)
        ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]')
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7.2, loc='best')

        ax = axs[1, col]
        if d2:
            e_lio = interp_error(d2['lt'], d2['lx'], d2['ly'],
                                 d2['ts'], d2['tx'], d2['ty'])
            e_a3d = interp_error(d2['rt'], d2['rx'], d2['ry'],
                                 d2['ts'], d2['tx'], d2['ty'])
            ax.plot(d2['lt'], e_lio, color=C_LIO, lw=1.6, label='S2 raw LIO')
            ax.plot(d2['rt'], e_a3d, color=C_S2, lw=1.6, label='S2 A3D (ENU)')
        if d15:
            e15 = interp_error(d15['rt'], d15['rx'], d15['ry'],
                               d15['ts'], d15['tx'], d15['ty'])
            ax.plot(d15['rt'], e15, color=C_S15, lw=1.6, label='S15 A3D (odom)')
        ax.set_xlabel('sim time [s]'); ax.set_ylabel('position error [m]')
        ax.set_title(f'{title}: error vs truth', fontsize=10)
        ax.grid(alpha=0.25)
        ax.legend(fontsize=7.5)
        ax.set_ylim(bottom=0)
    fig.suptitle('FAST-LIO drift and planner error: raw SLAM vs odometry map',
                 fontsize=13)
    fig.savefig(out / 'fig_lio_drift.png', dpi=180)
    plt.close(fig)


def plot_failure_timeline(root: Path, out: Path) -> None:
    p = find_run(root, 'concave', 'fastlio_m2', 's1')
    if p is None:
        return
    d = load_run(p)
    h = np.array([[fnum(r, f'h{i}') for i in range(24)] for r in d['run']])
    valid = (h > 0).sum(axis=1)
    hmax = np.nanmax(h, axis=1)
    mp = np.array([fnum(r, 'map_points') for r in d['run']])
    e_lio = interp_error(d['lt'], d['lx'], d['ly'], d['ts'], d['tx'], d['ty'])
    e_a3d = interp_error(d['rt'], d['rx'], d['ry'], d['ts'], d['tx'], d['ty'])
    t0 = float(d['rt'][np.argmax(valid == 0)]) if np.any(valid == 0) else None

    fig, axs = plt.subplots(2, 1, figsize=(10, 6.6), sharex=True,
                            constrained_layout=True)
    ax = axs[0]
    ax.plot(d['lt'], e_lio, color=C_LIO, lw=1.6, label='FAST-LIO vs truth')
    ax.plot(d['rt'], e_a3d, color=C_S2, lw=1.6, label='A3D vs truth')
    if t0 is not None:
        ax.axvline(t0, color='k', ls=':', lw=1.0)
        ax.text(t0 + 2, ax.get_ylim()[1] * 0.85, f'first all-blocked\n{t0:.1f} s',
                fontsize=7.5, color='k')
    ax.set_ylabel('error [m]')
    ax.set_title('Concave S2 seed 1: SLAM drift, field collapse and map health',
                 fontsize=11)
    ax.grid(alpha=0.25)
    ax.legend(fontsize=8, loc='upper left')

    ax = axs[1]
    ax.plot(d['rt'], valid, color=C_VALID, lw=1.4,
            label='valid paths (# h>0)')
    ax.set_ylabel('valid paths / 24', color=C_VALID)
    ax.set_xlabel('sim time [s]')
    ax.set_ylim(-1, 25)
    ax.tick_params(axis='y', labelcolor=C_VALID)
    ax.grid(alpha=0.25)
    ax2 = ax.twinx()
    ax2.plot(d['rt'], mp, color=C_MAP, lw=1.2, label='map points')
    ax2.set_ylabel('map points', color=C_MAP)
    ax2.set_ylim(bottom=0)
    lines = ax.get_lines()[:1] + ax2.get_lines()
    ax.legend(lines, [l.get_label() for l in lines], fontsize=8, loc='upper right')
    if t0 is not None:
        ax.axvline(t0, color='k', ls=':', lw=1.0)
    t_end = float(d['rt'][-1]) if d['rt'].size else None
    if t_end is not None:
        ax.axvline(t_end, color='0.3', ls='--', lw=1.0)
        ax.text(t_end - 2, 23, f'end {t_end:.0f} s', ha='right', va='top',
                fontsize=7.5, color='0.3')
    fig.savefig(out / 'fig_failure_timeline.png', dpi=180)
    plt.close(fig)


def plot_success(root: Path, out: Path) -> None:
    metrics = Path('docs/paper/metrics.csv')
    if not metrics.exists():
        return
    rows = read_csv(metrics)
    worlds = ['flat', 'obst_field', 'a3d_course', 'obst_slalom3', 'concave',
              'trap']
    labels = ['flat', 'field', 'course', 'slalom', 'concave', 'trap']
    s15 = []; s2 = []; n15 = []; n2 = []
    for w in worlds:
        r15 = [r for r in rows if r['world'] == w and r['source'] == 'localmap_v15']
        r2 = [r for r in rows if r['world'] == w and r['source'] == 'fastlio_m2']
        n15.append(len(r15)); n2.append(len(r2))
        s15.append(100.0 * sum(int(r['planner_arrived']) for r in r15) / max(1, len(r15)))
        s2.append(100.0 * sum(int(r['planner_arrived']) for r in r2) / max(1, len(r2)))
    x = np.arange(len(worlds)); w = 0.36
    fig, ax = plt.subplots(figsize=(9.2, 4.4), constrained_layout=True)
    b1 = ax.bar(x - w / 2, s15, w, color=C_S15, label='S15: odom+2.5D')
    b2 = ax.bar(x + w / 2, s2, w, color=C_S2, label='S2: FAST-LIO+M2+ENU')
    for bars, ns in [(b1, n15), (b2, n2)]:
        for b, n in zip(bars, ns):
            h = b.get_height()
            ax.text(b.get_x() + b.get_width() / 2, max(2.0, h + 2.0),
                    f'n={n}', ha='center', fontsize=7.5,
                    color='white' if h > 12 else '0.2', rotation=0)
    ax.set_xticks(x); ax.set_xticklabels(labels)
    ax.set_ylim(0, 105)
    ax.set_ylabel('planner success [%]')
    ax.set_title('Planner success under identical conditions (1 m tolerance)',
                 fontsize=11)
    ax.grid(axis='y', alpha=0.25)
    ax.legend(fontsize=8, loc='lower left')
    fig.savefig(out / 'fig_success_rates.png', dpi=180)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='runs/paper_compare')
    ap.add_argument('--out', default='docs/paper')
    args = ap.parse_args()
    root = Path(args.root); out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    plot_trajectories(root, out)
    plot_lio_drift(root, out)
    plot_failure_timeline(root, out)
    plot_success(root, out)
    print(f'wrote figures to {out}')


if __name__ == '__main__':
    main()
