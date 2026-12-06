#!/usr/bin/env python3
"""Summarize runs/compare_v1v2/<terrain>/<version>/<map>/<arm>_<tag>/."""
import csv, glob, json, math, os, re
from pathlib import Path

ROOT = Path(__file__).resolve().parent / 'compare_v1v2'
GOALS = {'concave': (26.0, 0.0), 'slalom': (28.0, 0.0),
         'trap': (22.0, 0.0), 'valley': (32.0, 0.0)}

def last_truth(path):
    try:
        rows = [r for r in csv.DictReader(open(path)) if r.get('src') == 'true']
        if not rows: return None
        return float(rows[-1]['x']), float(rows[-1]['y'])
    except Exception:
        return None

def main():
    for d in sorted(ROOT.glob('*/*/*/*/meta.txt')):
        rd = d.parent
        meta = dict(line.strip().split('=', 1) for line in open(d) if '=' in line)
        terrain = rd.parts[-4]
        version = rd.parts[-3]
        arm_tag = rd.parts[-1]
        gx, gy = GOALS.get(terrain, (float(meta.get('goal_x', 0)), 0.0))
        pos = last_truth(rd / 'truth.csv')
        ef = math.hypot(pos[0]-gx, pos[1]-gy) if pos else None
        print(json.dumps({
            'terrain': terrain, 'version': version, 'run': arm_tag,
            'stop': meta.get('stop_reason'), 'wall_s': meta.get('wall_elapsed_s'),
            'path_m': meta.get('path_so_far_m'), 'truth_err_m': None if ef is None else round(ef, 3),
        }, ensure_ascii=False))

if __name__ == '__main__':
    main()
