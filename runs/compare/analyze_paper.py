#!/usr/bin/env python3
"""Paper-grade metrics for the V1.5-source vs V2-source comparison.

Usage:
    python3 runs/compare/analyze_paper.py \
        --root runs/paper_compare --out docs/paper/metrics.csv

The script does not modify the runs.  It computes:
  * mission success (planner and truth), final/min truth distance, path length;
  * A3D/planner pose error against Gazebo truth (ATE, max, final);
  * FAST-LIO pose error against truth (S2 only), to expose SLAM drift;
  * map health (points, valid paths, hmax) and V2 failure events parsed from
    the node console (No Effective Points, LIO jumps, reanchors, DEGRADED).
"""
from __future__ import annotations

import argparse
import csv
import math
import re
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


def _xy(rows, key='stamp'):
    ts = np.array([fnum(r, key) for r in rows], dtype=float)
    xs = np.array([fnum(r, 'x') for r in rows], dtype=float)
    ys = np.array([fnum(r, 'y') for r in rows], dtype=float)
    ok = np.isfinite(ts) & np.isfinite(xs) & np.isfinite(ys)
    return ts[ok], xs[ok], ys[ok]


def error_stats(t, x, y, ts, xs, ys):
    """Interpolate truth at times t and return (rmse, max, final)."""
    if t.size == 0 or ts.size < 2:
        return float('nan'), float('nan'), float('nan')
    order = np.argsort(ts)
    ts, xs, ys = ts[order], xs[order], ys[order]
    ex = np.interp(t, ts, xs)
    ey = np.interp(t, ts, ys)
    e = np.hypot(x - ex, y - ey)
    return (float(np.sqrt(np.mean(e ** 2))), float(np.max(e)),
            float(e[-1]))


def parse_console(path: Path) -> dict:
    out = {
        'n_no_effective': 0,
        'n_lio_jump': 0,
        'n_reanchor': 0,
        'n_degraded': 0,
        'n_speed_gate': 0,
        'n_freeze': 0,
        'last_cells': float('nan'),
        'cells_total': float('nan'),
    }
    if not path.exists():
        return out
    txt = path.read_text(errors='replace')
    out['n_no_effective'] = txt.count('No Effective Points!')
    out['n_lio_jump'] = txt.count('LIO jump rejected')
    out['n_reanchor'] = txt.count('GNSS re-anchor')
    out['n_degraded'] = txt.count('DEGRADED')
    out['n_speed_gate'] = txt.count('speed gate')
    out['n_freeze'] = txt.count('freeze')
    cells = re.findall(r'cells=(\d+)/(\d+)', txt)
    if cells:
        out['last_cells'] = float(cells[-1][0])
        out['cells_total'] = float(cells[-1][1])
    return out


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

    # Only completed runs have meta.txt; this avoids counting a run that is
    # still being written by the background matrix.
    if not (run_dir / 'meta.txt').exists():
        return None
    meta = load_meta(run_dir / 'meta.txt')
    tag = meta.get('tag', '')
    if 'smoke' in tag or tag.endswith('s7b'):
        return None
    gx = fnum(meta, 'goal_x', 0.0)
    gy = fnum(meta, 'goal_y', 0.0)
    ts, xs, ys = _xy(truth)
    td = np.hypot(xs - gx, ys - gy)
    min_truth = float(td.min()) if td.size else float('nan')
    final_truth = float(td[-1]) if td.size else float('nan')
    t1 = float(ts[np.argmax(td <= 1.0)]) if np.any(td <= 1.0) else float('nan')

    path = 0.0
    for i in range(1, len(xs)):
        d = math.hypot(xs[i] - xs[i - 1], ys[i] - ys[i - 1])
        if d < 1.0:
            path += d

    rt = np.array([fnum(r, 't') for r in run], dtype=float)
    rx = np.array([fnum(r, 'x') for r in run], dtype=float)
    ry = np.array([fnum(r, 'y') for r in run], dtype=float)
    a3d_rmse, a3d_max, a3d_final = error_stats(rt, rx, ry, ts, xs, ys)

    lio_rows = [r for r in truth_all if r.get('src') == 'lio']
    if lio_rows:
        lt, lx, ly = _xy(lio_rows)
        lio_rmse, lio_max, lio_final = error_stats(lt, lx, ly, ts, xs, ys)
        lio_end = float(lt[-1]) if lt.size else float('nan')
        lio_step = float(np.max(np.hypot(np.diff(lx), np.diff(ly)))) if lt.size > 1 else float('nan')
    else:
        lio_rmse = lio_max = lio_final = float('nan')
        lio_end = float('nan')
        lio_step = float('nan')

    h = np.array([[fnum(r, f'h{i}') for i in range(24)] for r in run],
                 dtype=float)
    valid = (h > 0).sum(axis=1)
    hmax = np.nanmax(h, axis=1) if h.size else np.array([float('nan')])
    mp = np.array([fnum(r, 'map_points') for r in run], dtype=float)

    last = run[-1]
    pdist = fnum(last, 'dist')
    state = last.get('state', '')
    planner_arrived = state == 'ARRIVED' and pdist <= 1.0
    truth_arrived = final_truth <= 1.0

    cons = parse_console(run_dir / 'console.log')
    enu_path = run_dir / 'enu.csv'
    health = {'GOOD': 0, 'DEGRADED': 0, 'REANCHOR': 0}
    if enu_path.exists():
        for r in read_csv(enu_path):
            hh = r.get('health', '')
            if hh in health:
                health[hh] += 1

    esc = 0
    escape_path = run_dir / 'escape.csv'
    if escape_path.exists():
        try:
            esc = sum(1 for r in read_csv(escape_path) if r.get('mode') == 'ESCAPE')
        except Exception:
            esc = 0

    return {
        'run': str(run_dir),
        'source': meta.get('source', run_dir.parent.name),
        'world': meta.get('map', run_dir.parent.name),
        'tag': meta.get('tag', ''),
        'seed': meta.get('seed', ''),
        'icp_mode': meta.get('icp_mode', ''),
        'state': state,
        'planner_dist': round(pdist, 3),
        'truth_final': round(final_truth, 3),
        'truth_min': round(min_truth, 3),
        'planner_arrived': int(planner_arrived),
        'truth_arrived': int(truth_arrived),
        'mission_success': int(planner_arrived and truth_arrived),
        'a3d_rmse': round(a3d_rmse, 3),
        'a3d_max': round(a3d_max, 3),
        'a3d_final': round(a3d_final, 3),
        'lio_rmse': round(lio_rmse, 3),
        'lio_max': round(lio_max, 3),
        'lio_final': round(lio_final, 3),
        'lio_max_step': round(lio_step, 3),
        'lio_end_t': round(lio_end, 1) if math.isfinite(lio_end) else '',
        'path_m': round(path, 2),
        't_truth_1m': round(t1, 1) if math.isfinite(t1) else '',
        'map_points_final': int(mp[-1]) if mp.size and math.isfinite(mp[-1]) else 0,
        'map_points_max': int(np.nanmax(mp)) if mp.size else 0,
        'valid_paths_final': int(valid[-1]) if valid.size else 0,
        'valid_paths_min': int(valid.min()) if valid.size else 0,
        'hmax_final': round(float(hmax[-1]), 3) if hmax.size else float('nan'),
        'n_no_effective': cons['n_no_effective'],
        'n_lio_jump': cons['n_lio_jump'],
        'n_reanchor': cons['n_reanchor'],
        'n_degraded': cons['n_degraded'],
        'n_speed_gate': cons['n_speed_gate'],
        'n_freeze': cons['n_freeze'],
        'cells_final': int(cons['last_cells']) if math.isfinite(cons['last_cells']) else '',
        'cells_total': int(cons['cells_total']) if math.isfinite(cons['cells_total']) else '',
        'health_good': health['GOOD'],
        'health_degraded': health['DEGRADED'],
        'health_reanchor': health['REANCHOR'],
        'escape_ticks': esc,
        'wall_s': meta.get('wall_elapsed_s', ''),
        'stop_reason': meta.get('stop_reason', ''),
        'rows': len(run),
    }


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default='runs/paper_compare')
    ap.add_argument('--out', default='docs/paper/metrics.csv')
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
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    print(f'wrote {out} ({len(rows)} runs)')
    cols = ['world', 'source', 'tag', 'state', 'planner_dist', 'truth_final',
            'planner_arrived', 'truth_arrived', 'a3d_rmse', 'a3d_max',
            'lio_rmse', 'lio_max', 'lio_final', 'map_points_final',
            'valid_paths_final', 'n_no_effective', 'n_lio_jump', 'n_reanchor',
            'health_degraded', 'health_reanchor']
    print(' | '.join(cols))
    for r in rows:
        print(' | '.join(str(r[c]) for c in cols))


if __name__ == '__main__':
    main()
