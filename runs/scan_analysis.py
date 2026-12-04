#!/usr/bin/env python3
"""Summarize one in-place scan run (run.csv + truth.csv)."""
import argparse, csv, json, math, os
import numpy as np


def load_csv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def interp_pose(rows, t, yaw_key='yaw'):
    ts = np.array([float(r['stamp']) for r in rows])
    i = int(np.argmin(np.abs(ts - t)))
    return rows[i]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('run')
    args = ap.parse_args()
    run = load_csv(os.path.join(args.run, 'run.csv'))
    truth = load_csv(os.path.join(args.run, 'truth.csv'))
    true = [r for r in truth if r['src'] == 'true']
    lio = [r for r in truth if r['src'] == 'lio']
    scan = [r for r in run if r['state'] == 'SCAN']
    if not scan:
        print(json.dumps({'error': 'no SCAN rows'})); return
    t0, t1 = float(scan[0]['t']), float(scan[-1]['t'])
    dur = t1 - t0
    # unwrap true yaw over the scan
    tr = [r for r in true if t0 - 0.2 <= float(r['stamp']) <= t1 + 0.2]
    if not tr:
        print(json.dumps({'error': 'no truth rows'})); return
    yaws = np.unwrap(np.array([float(r['yaw']) for r in tr]))
    sweep = math.degrees(abs(yaws[-1] - yaws[0]))
    rate_true = math.radians(sweep) / max(dur, 1e-6)
    lr = [r for r in lio if t0 - 0.2 <= float(r['stamp']) <= t1 + 0.2]
    x0, y0 = float(tr[0]['x']), float(tr[0]['y'])
    drift = [math.hypot(float(r['x']) - x0, float(r['y']) - y0) for r in lr]
    # yaw error between LIO and nearest truth
    yerr = []
    for r in lr:
        trr = interp_pose(true, float(r['stamp']))
        yerr.append(wrap(float(r['yaw']) - float(trr['yaw'])))
    last = scan[-1]
    h = [float(last.get(f'h{i}', 0.0) or 0.0) for i in range(24)]
    out = {
        'run': os.path.basename(args.run.rstrip('/')),
        'duration_s': round(dur, 2),
        'true_sweep_deg': round(sweep, 1),
        'true_rate_rad_s': round(rate_true, 3),
        'cmd_rate_rad_s': None,
        'lio_drift_end_m': round(drift[-1], 3) if drift else None,
        'lio_drift_max_m': round(max(drift), 3) if drift else None,
        'lio_yaw_err_end_deg': round(math.degrees(yerr[-1]), 2) if yerr else None,
        'lio_yaw_err_max_deg': round(math.degrees(max(abs(v) for v in yerr)), 2) if yerr else None,
        'map_points_end': int(last.get('map_points', 0)),
        'h_nonzero_cells': int(sum(v > 0.1 for v in h)),
        'h_mean': round(float(np.mean(h)), 3),
        'n_scan_rows': len(scan),
    }
    print(json.dumps(out, ensure_ascii=False))


if __name__ == '__main__':
    main()
