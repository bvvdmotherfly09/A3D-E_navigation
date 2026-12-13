#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""D1 batch summary v3.

Validity (per run):
  * node.log exists and contains "A3D ready" (mission actually started);
  * at least MIN_FRAMES=5 logged control frames (#N lines);
  * no Python traceback in the log.
Early watchdog failures (NAVIGATION FAILED) are VALID outcomes, not invalid runs.
"""
import csv
import math
import re
import statistics as st

CSV = '/tmp/d1_results.csv'
MIN_FRAMES = 5
WORLDS = ['maze.sdf', 'rubicon.sdf']


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def read_log(world, arm, pair, seed):
    path = '/tmp/d1_runs/%s_%s_p%s_s%s/node.log' % (world[:-4], arm, pair, seed)
    try:
        return open(path, errors='ignore').read()
    except OSError:
        return None


def thetas(txt):
    return [math.radians(float(m.group(1)))
            for m in re.finditer(r'theta=([+-][0-9.]+)deg', txt)]


rows = list(csv.DictReader(open(CSV)))
for r in rows:
    try:
        r['frames'] = int(r['frames']) if r.get('frames') not in (None, '') else 0
    except (TypeError, ValueError):
        r['frames'] = 0
    try:
        r['success_odom'] = int(r['success']) if r.get('success') not in (None, '') else 0
    except (TypeError, ValueError):
        r['success_odom'] = 0
    for k in ('final_dist', 'low_force_ratio'):
        try:
            r[k] = float(r[k]) if r.get(k) not in (None, '') else float('nan')
        except (TypeError, ValueError):
            r[k] = float('nan')
    td = r.get('true_dist')
    try:
        r['true_dist'] = float(td) if td not in (None, '', 'None') else None
    except (TypeError, ValueError):
        r['true_dist'] = None
    # ground truth wins when available; fall back to the node's own (truth-based) distance
    if r['true_dist'] is not None and r['true_dist'] == r['true_dist']:
        r['truth_used'] = True
        r['success'] = int(r['true_dist'] <= 0.5)
    else:
        r['truth_used'] = False
        r['success'] = int(r['final_dist'] <= 0.5)

valid, invalid = [], []
for r in rows:
    txt = read_log(r['world'], r['arm'], r['pair'], r['seed'])
    ok = (txt is not None and 'A3D ready' in txt and 'Traceback' not in txt
          and r['frames'] >= MIN_FRAMES)
    (valid if ok else invalid).append(r)

print('total runs: %d   valid: %d   invalid: %d' % (len(rows), len(valid), len(invalid)))
for r in invalid:
    print('  invalid:', r['world'], r['arm'], 'P%s' % r['pair'], 'S%s' % r['seed'],
          'frames=%d' % r['frames'])

print()
print('%-16s %-4s %3s %3s %8s %8s %8s %8s %8s' % (
    'world', 'arm', 'n', 'SR', 'meanD', 'LFmean', 'jitter', 'earlyFail', 'SR95CI'))
summary = {}
for world in WORLDS:
    for arm in ['S', 'M']:
        sub = [r for r in valid if r['world'] == world and r['arm'] == arm]
        if not sub:
            print('%-16s %-4s   0   --' % (world, arm))
            continue
        n = len(sub)
        k = sum(r['success'] for r in sub)
        sr = k / n
        dists = [(r['true_dist'] if r['true_dist'] is not None and r['true_dist'] == r['true_dist'] else r['final_dist']) for r in sub]
        dists = [d for d in dists if d == d]
        md = st.mean(dists) if dists else float('nan')
        lf = st.mean(r['low_force_ratio'] for r in sub)
        jit, early = [], 0
        for r in sub:
            txt = read_log(r['world'], r['arm'], r['pair'], r['seed']) or ''
            th = thetas(txt)
            if len(th) > 1:
                jit.append(st.mean(abs(wrap(b - a)) for a, b in zip(th, th[1:])))
            if 'NAVIGATION FAILED' in txt:
                early += 1
        jm = st.mean(jit) if jit else float('nan')
        z = 1.96
        den = 1 + z * z / n
        centre = (sr + z * z / (2 * n)) / den
        half = z * ((sr * (1 - sr) / n + z * z / (4 * n * n)) ** 0.5) / den
        ci = '%.2f-%.2f' % (max(0, centre - half), min(1, centre + half))
        summary[(world, arm)] = dict(n=n, sr=sr, md=md, lf=lf, jitter=jm)
        print('%-16s %-4s %3d %3d %8.2f %8.3f %8.3f %8d %8s' % (
            world, arm, n, k, md, lf, jm, early, ci))

print()
pairs = {}
for r in valid:
    pairs.setdefault((r['world'], r['pair'], r['seed']), {})[r['arm']] = r
for world in WORLDS:
    diffs, s_only, m_only, both = [], 0, 0, 0
    for (w, p, s), d in sorted(pairs.items()):
        if w != world or 'S' not in d or 'M' not in d:
            continue
        diffs.append(d['S']['final_dist'] - d['M']['final_dist'])
        if d['S']['success'] and not d['M']['success']:
            s_only += 1
        elif d['M']['success'] and not d['S']['success']:
            m_only += 1
        elif d['M']['success'] and d['S']['success']:
            both += 1
    print(world, 'paired n=%d' % len(diffs),
          'mean(S-M dist)=%.2f' % (st.mean(diffs) if diffs else float('nan')),
          'S-only-win=%d M-only-win=%d both-win=%d' % (s_only, m_only, both))

print()
if ('maze.sdf', 'S') in summary and ('maze.sdf', 'M') in summary:
    a, b = summary[('maze.sdf', 'S')], summary[('maze.sdf', 'M')]
    print('maze SR: S=%.1f%% M=%.1f%%  diff=%.1f pp' % (a['sr'] * 100, b['sr'] * 100, abs(a['sr'] - b['sr']) * 100))
    if a['jitter'] == a['jitter'] and b['jitter'] == b['jitter'] and b['jitter'] > 0:
        print('maze jitter ratio S/M = %.2f' % (a['jitter'] / b['jitter']))
