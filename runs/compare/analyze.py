#!/usr/bin/env python3
"""Summarize runs/compare/<world>/<source>_<tag> into a paired table.

Usage:
    python3 runs/compare/analyze.py [--root runs/compare] [--out runs/compare/summary.csv]

Metrics:
  planner_arrived : terminal state ARRIVED and final planner dist <= 1.0 m
  truth_arrived   : final truth distance to goal <= 1.0 m
  min_truth_dist  : minimum truth distance over the run
  a3d_truth_*     : planner pose vs interpolated truth
  path_m          : truth path length (jump-filtered)
  t_truth_1m      : first truth time within 1 m (sim seconds)
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path

import numpy as np


def read_csv(path: Path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def fnum(row, key, default=float('nan')):
    try:
        return float(row.get(key, default))
    except (TypeError, ValueError):
        return float(default)


def load_meta(path: Path) -> dict:
    out = {}
    if not path.exists():
        return out
    for line in path.read_text().splitlines():
        if '=' in line:
            k, v = line.split('=', 1)
            out[k.strip()] = v.strip()
    return out


def interp_truth(truth, t):
    if not truth:
        return None
    ts = np.array([fnum(r, 'stamp') for r in truth])
    xs = np.array([fnum(r, 'x') for r in truth])
    ys = np.array([fnum(r, 'y') for r in truth])
    ok = np.isfinite(ts) & np.isfinite(xs) & np.isfinite(ys)
    ts, xs, ys = ts[ok], xs[ok], ys[ok]
    if ts.size == 0:
        return None
    if ts.size == 1 or t <= ts[0]:
        return float(xs[0]), float(ys[0])
    if t >= ts[-1]:
        return float(xs[-1]), float(ys[-1])
    return float(np.interp(t, ts, xs)), float(np.interp(t, ts, ys))


def analyze_run(run_dir: Path) -> dict | None:
    run_path = run_dir / 'run.csv'
    truth_path = run_dir / 'truth.csv'
    if not run_path.exists() or not truth_path.exists():
        return None
    run = read_csv(run_path)
    truth_all = read_csv(truth_path)
    truth = [r for r in truth_all if r.get('src') == 'true']
    if not run or not truth:
        return None
    meta = load_meta(run_dir / 'meta.txt')
    gx = float(meta.get('goal_x', 0.0))
    gy = float(meta.get('goal_y', 0.0))

    ts = np.array([fnum(r, 'stamp') for r in truth])
    xs = np.array([fnum(r, 'x') for r in truth])
    ys = np.array([fnum(r, 'y') for r in truth])
    ok = np.isfinite(ts) & np.isfinite(xs) & np.isfinite(ys)
    ts, xs, ys = ts[ok], xs[ok], ys[ok]
    td = np.hypot(xs - gx, ys - gy)
    min_truth = float(td.min()) if td.size else float('nan')
    final_truth = float(td[-1]) if td.size else float('nan')

    # truth path length, ignore sim resets / teleports
    path = 0.0
    for i in range(1, len(xs)):
        d = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
        if d < 1.0:
            path += d

    t_truth_1m = float(ts[np.argmax(td <= 1.0)]) if np.any(td <= 1.0) else float('nan')

    last = run[-1]
    px, py = fnum(last, 'x'), fnum(last, 'y')
    pdist = fnum(last, 'dist')
    state = last.get('state', '')
    planner_arrived = state == 'ARRIVED' and pdist <= 1.0

    # Vectorised planner-vs-truth error (the old per-row np.interp was O(n^2)
    # on the 15k-row FAST-LIO truth logs).
    order = np.argsort(ts)
    ts_s, xs_s, ys_s = ts[order], xs[order], ys[order]
    rt = np.array([fnum(r, 't') for r in run], dtype=float)
    px = np.array([fnum(r, 'x') for r in run], dtype=float)
    py = np.array([fnum(r, 'y') for r in run], dtype=float)
    if ts_s.size >= 2 and rt.size:
        ex = np.interp(rt, ts_s, xs_s)
        ey = np.interp(rt, ts_s, ys_s)
        errs = np.hypot(px - ex, py - ey)
    else:
        errs = np.array([float('nan')])

    escapes = 0
    escape_path = run_dir / 'escape.csv'
    if escape_path.exists():
        try:
            escapes = sum(1 for r in read_csv(escape_path) if r.get('mode') == 'ESCAPE')
        except Exception:
            escapes = 0

    return {
        'run': str(run_dir),
        'source': meta.get('source', run_dir.parent.name),
        'world': meta.get('map', run_dir.parent.name),
        'tag': meta.get('tag', ''),
        'seed': meta.get('seed', ''),
        'state': state,
        'planner_dist': round(pdist, 3),
        'truth_final': round(final_truth, 3),
        'truth_min': round(min_truth, 3),
        'planner_arrived': int(planner_arrived),
        'truth_arrived': int(final_truth <= 1.0),
        'mission_success': int(planner_arrived and final_truth <= 1.0),
        'a3d_truth_mean': round(float(np.nanmean(errs)), 3),
        'a3d_truth_max': round(float(np.nanmax(errs)), 3),
        'a3d_truth_final': round(float(errs[-1]), 3),
        'path_m': round(path, 2),
        't_truth_1m': round(t_truth_1m, 1) if math.isfinite(t_truth_1m) else '',
        'wall_s': meta.get('wall_elapsed_s', ''),
        'stop_reason': meta.get('stop_reason', ''),
        'escape_ticks': escapes,
        'rows': len(run),
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='runs/compare')
    ap.add_argument('--out', default='runs/compare/summary.csv')
    args = ap.parse_args()
    root = Path(args.root)
    rows = []
    for run_dir in sorted(root.glob('*/*')):
        if run_dir.is_dir():
            r = analyze_run(run_dir)
            if r:
                rows.append(r)
    if not rows:
        print('no runs found')
        return
    fields = list(rows[0].keys())
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        w.writerows(rows)
    print(f'wrote {out} ({len(rows)} runs)')
    cols = ['world', 'source', 'tag', 'state', 'planner_dist', 'truth_final',
            'truth_min', 'mission_success', 'a3d_truth_final', 'path_m',
            't_truth_1m', 'wall_s', 'stop_reason']
    print(' | '.join(cols))
    for r in rows:
        print(' | '.join(str(r[c]) for c in cols))


if __name__ == '__main__':
    main()
