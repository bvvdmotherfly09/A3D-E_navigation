#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Combined D1 stats: maze (from v6) + Rubicon (new batch) - original pre-registered matrix."""
import csv
import math
import re
import statistics as st

V6 = '/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_T30/d1_results_kin_v6.csv'
RUB = '/tmp/d1_results.csv'
LOG = '/tmp/d1_runs/%s_%s_p%s_s%s/node.log'


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def load(path):
    return list(csv.DictReader(open(path)))


rows = [r for r in load(V6) if r['world'] == 'maze.sdf']
rows += [r for r in load(RUB) if r['world'] == 'rubicon.sdf']
for r in rows:
    r['frames'] = int(r['frames'])
    r['success'] = int(r['success'])
    r['final_dist'] = float(r['final_dist'])
    r['low_force_ratio'] = float(r['low_force_ratio'])

valid, invalid = [], []
for r in rows:
    try:
        txt = open(LOG % (r['world'][:-4], r['arm'], r['pair'], r['seed']), errors='ignore').read()
    except OSError:
        txt = None
    ok = (txt is not None and 'A3D ready' in txt and 'Traceback' not in txt and r['frames'] >= 5)
    (valid if ok else invalid).append(r)

print('total %d  valid %d  invalid %d' % (len(rows), len(valid), len(invalid)))
for r in invalid:
    print('  invalid:', r['world'], r['arm'], r['pair'], r['seed'], 'frames', r['frames'])

print('\n%-12s %-4s %3s %4s %8s %8s %8s %8s' % ('world', 'arm', 'n', 'SR%', 'meanD', 'LF', 'jitter', 'early'))
summary = {}
for world in ['maze.sdf', 'rubicon.sdf']:
    for arm in ['S', 'M']:
        sub = [r for r in valid if r['world'] == world and r['arm'] == arm]
        if not sub:
            print('%-12s %-4s   0' % (world, arm))
            continue
        n = len(sub)
        k = sum(r['success'] for r in sub)
        sr = k / n
        md = st.mean(r['final_dist'] for r in sub)
        lf = st.mean(r['low_force_ratio'] for r in sub)
        jit, early = [], 0
        for r in sub:
            txt = open(LOG % (r['world'][:-4], r['arm'], r['pair'], r['seed']),
                       errors='ignore').read()
            th = [math.radians(float(m.group(1)))
                  for m in re.finditer(r'theta=([+-][0-9.]+)deg', txt)]
            if len(th) > 1:
                jit.append(st.mean(abs(wrap(b - a)) for a, b in zip(th, th[1:])))
            if 'NAVIGATION FAILED' in txt:
                early += 1
        jm = st.mean(jit) if jit else float('nan')
        summary[(world, arm)] = dict(n=n, sr=sr, md=md, lf=lf, jitter=jm)
        print('%-12s %-4s %3d %4.0f %8.2f %8.3f %8.3f %8d' % (
            world, arm, n, sr * 100, md, lf, jm, early))

print()
pairs = {}
for r in valid:
    pairs.setdefault((r['world'], r['pair'], r['seed']), {})[r['arm']] = r
for world in ['maze.sdf', 'rubicon.sdf']:
    diffs, sw, mw, both = [], 0, 0, 0
    for (w, p, s), d in sorted(pairs.items()):
        if w != world or 'S' not in d or 'M' not in d:
            continue
        diffs.append(d['S']['final_dist'] - d['M']['final_dist'])
        if d['S']['success'] and not d['M']['success']:
            sw += 1
        elif d['M']['success'] and not d['S']['success']:
            mw += 1
        elif d['M']['success'] and d['S']['success']:
            both += 1
    print('%s paired n=%d mean(S-M dist)=%.2f S-win=%d M-win=%d both=%d' % (
        world, len(diffs), st.mean(diffs) if diffs else float('nan'), sw, mw, both))

a, b = summary[('maze.sdf', 'S')], summary[('maze.sdf', 'M')]
print('\nmaze SR diff = %.1f pp' % (abs(a['sr'] - b['sr']) * 100))
if a['jitter'] == a['jitter'] and b['jitter'] == b['jitter'] and b['jitter'] > 0:
    print('maze jitter ratio S/M = %.2f' % (a['jitter'] / b['jitter']))
