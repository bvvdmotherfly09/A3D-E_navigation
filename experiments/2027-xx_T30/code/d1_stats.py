#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Summarise D1 batch results: validity gate + per-arm stats for maze."""
import csv
import statistics as st

CSV = '/tmp/d1_results.csv'
MIN_FRAMES = 20

rows = list(csv.DictReader(open(CSV)))
for r in rows:
    r['frames'] = int(r['frames'])
    r['success'] = int(r['success'])
    r['final_dist'] = float(r['final_dist'])
    r['low_force_ratio'] = float(r['low_force_ratio'])

print('total runs :', len(rows))
invalid = [r for r in rows if r['frames'] < MIN_FRAMES]
print('frames<%d :' % MIN_FRAMES, len(invalid))
for r in invalid:
    print('  invalid:', r['world'], r['arm'], 'P%s' % r['pair'], 'S%s' % r['seed'],
          'frames=%d dist=%.1f' % (r['frames'], r['final_dist']))

print()
print('%-12s %-4s %3s %3s %8s %8s %8s' % ('world', 'arm', 'n', 'SR', 'meanD', 'LFmean', 'SR95CI'))
for world in ['maze.sdf', 'rubicon.sdf']:
    for arm in ['S', 'M']:
        sub = [r for r in rows if r['world'] == world and r['arm'] == arm and r['frames'] >= MIN_FRAMES]
        if not sub:
            print('%-12s %-4s   0   --  (all invalid)' % (world, arm))
            continue
        n = len(sub)
        k = sum(r['success'] for r in sub)
        sr = k / n
        md = st.mean(r['final_dist'] for r in sub)
        lf = st.mean(r['low_force_ratio'] for r in sub)
        # Wilson 95% CI
        z = 1.96
        den = 1 + z * z / n
        centre = (sr + z * z / (2 * n)) / den
        half = z * ((sr * (1 - sr) / n + z * z / (4 * n * n)) ** 0.5) / den
        ci = '%.2f-%.2f' % (max(0, centre - half), min(1, centre + half))
        print('%-12s %-4s %3d %3d %8.2f %8.3f %8s' % (world, arm, n, k, md, lf, ci))

print()
# paired comparison on valid pairs (maze only, both arms valid)
pairs = {}
for r in rows:
    if r['frames'] < MIN_FRAMES:
        continue
    pairs.setdefault((r['world'], r['pair'], r['seed']), {})[r['arm']] = r
for world in ['maze.sdf', 'rubicon.sdf']:
    diffs, s_only, m_only, both = [], 0, 0, 0
    for (w, p, s), d in sorted(pairs.items()):
        if w != world or 'S' not in d or 'M' not in d:
            continue
        ds = d['S']['final_dist'] - d['M']['final_dist']
        diffs.append(ds)
        if d['S']['success'] and not d['M']['success']:
            s_only += 1
        elif d['M']['success'] and not d['S']['success']:
            m_only += 1
        elif d['M']['success'] and d['S']['success']:
            both += 1
    print(world, 'paired n=%d' % len(diffs),
          'mean(S-M dist)=%.2f' % (st.mean(diffs) if diffs else float('nan')),
          'S-only-win=%d M-only-win=%d both=%d' % (s_only, m_only, both))
