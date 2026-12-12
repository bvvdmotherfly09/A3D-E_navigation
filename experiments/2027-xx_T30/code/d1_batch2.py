#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D1 batch with 2 parallel isolated runs (ROS_DOMAIN_ID/IGN_PARTITION per run)."""
import csv, json, os, re, subprocess, time
from concurrent.futures import ThreadPoolExecutor, as_completed

BASE = '/mnt/d/Dev/Projects/A3D-E/_cache'
ROOT = '/tmp/d1_runs'
RUN = '/mnt/d/Dev/Projects/A3D-E/_cache/d1_run.sh'
OUTCSV = '/tmp/d1_results.csv'

def parse(outdir):
    log = os.path.join(outdir, 'node.log')
    if not os.path.exists(log):
        return {'status': 'NO_LOG'}
    lines = [l for l in open(log, errors='ignore') if 'a3d_node' in l and re.search(r'#\d+', l)]
    if not lines:
        return {'status': 'NO_FRAMES'}
    dists, cells, states, maps = [], [], [], []
    for l in lines:
        m = re.search(r'dist=([0-9.]+)', l);  dists.append(float(m.group(1))) if m else None
        m = re.search(r'cells=(\d+)/144', l); cells.append(int(m.group(1))) if m else None
        m = re.search(r'state=(\w+)', l); states.append(m.group(1)) if m else None
        m = re.search(r'map=(\d+)', l); maps.append(int(m.group(1))) if m else None
    final_dist = dists[-1] if dists else None
    success = bool(final_dist is not None and final_dist <= 0.5)
    low_force = sum(1 for s in states if s == 'LOW_FORCE') / max(1, len(states))
    cs = sorted(cells)
    return {'status': 'OK', 'frames': len(lines), 'final_dist': final_dist,
            'success': int(success), 'low_force_ratio': round(low_force, 3),
            'cells_median': cs[len(cs)//2] if cs else None,
            'cells_p10': cs[max(0, int(0.1*len(cs))-1)] if cs else None,
            'map_final': maps[-1] if maps else None}

def one(job):
    world, arm, pi, seed = job
    outdir = os.path.join(ROOT, f'{world[:-4]}_{arm}_p{pi}_s{seed}')
    t0 = time.time()
    try:
        subprocess.run(['bash', RUN, world[:-4], arm, str(pi), str(seed), outdir], timeout=260)
    except subprocess.TimeoutExpired:
        pass
    r = parse(outdir)
    r.update({'world': world, 'arm': arm, 'pair': pi, 'seed': seed,
              'wall_s': round(time.time()-t0, 1)})
    return r

def main():
    jobs = [(w, a, p, s) for w in ['maze.sdf', 'maze_pillars.sdf'] for a in ['S', 'M']
            for p in range(1, 6) for s in [1, 2]]
    rows = []
    with ThreadPoolExecutor(max_workers=2) as ex:
        futs = {ex.submit(one, j): j for j in jobs}
        for i, fu in enumerate(as_completed(futs), 1):
            r = fu.result(); rows.append(r)
            print(i, r, flush=True)
    rows.sort(key=lambda r: (r['world'], r['arm'], r['pair'], r['seed']))
    with open(OUTCSV, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(rows)
    print('saved', OUTCSV, flush=True)

if __name__ == '__main__':
    main()
