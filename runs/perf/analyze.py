#!/usr/bin/env python3
"""Summarise one /tmp/perf/<scenario> run."""
import csv
import re
import sys
from collections import defaultdict

D = sys.argv[1]
NCPU = 8


def stats(v):
    v = sorted(v)
    if not v:
        return 0, 0, 0, 0
    n = len(v)
    pick = lambda p: v[min(n - 1, int(p * n))]
    return sum(v) / n, pick(0.50), pick(0.95), v[-1]


# ---------------- processes ----------------
rows = list(csv.DictReader(open(f'{D}/proc.csv')))
by_t = defaultdict(float)
by_role = defaultdict(list)
rss_by_role = defaultdict(list)
for r in rows:
    cpu = float(r['cpu_pct'])
    by_t[r['t']] += cpu
    by_role[r['role']].append(cpu)
    rss_by_role[r['role']].append(float(r['rss_mb']))

print(f'## {D}')
print('\n### CPU (instantaneous % of one core; 800% = all 8 cores)')
print(f'{"role":<12}{"mean":>8}{"p50":>8}{"p95":>8}{"max":>8}   {"rss0":>7}{"rssEnd":>8}{"rssMax":>8}')
for role in sorted(by_role):
    m, p50, p95, mx = stats(by_role[role])
    rr = rss_by_role[role]
    print(f'{role:<12}{m:8.1f}{p50:8.1f}{p95:8.1f}{mx:8.1f}   {rr[0]:7.0f}{rr[-1]:8.0f}{max(rr):8.0f}')
tot_mean, tot_p50, tot_p95, tot_max = stats(list(by_t.values()))
print(f'{"TOTAL":<12}{tot_mean:8.1f}{tot_p50:8.1f}{tot_p95:8.1f}{tot_max:8.1f}'
      f'   (= {tot_mean / NCPU * 100:.0f}% of the 8-core box)')

# system memory
avail = [float(r['avail_mb']) for r in rows]
swap = [float(r['swap_free_mb']) for r in rows]
print(f'\nMemAvailable: min {min(avail):.0f} MB, end {avail[-1]:.0f} MB; '
      f'swap free end {swap[-1]:.0f} MB')

# ---------------- topics ----------------
trows = list(csv.DictReader(open(f'{D}/topics.csv')))
per = defaultdict(list)
for r in trows:
    per[r['topic']].append(r)
print('\n### Topics')
print(f'{"topic":<24}{"hz(mean)":>10}{"hz(min)":>9}{"age_mean_ms":>13}{"age_max_ms":>11}{"KB":>8}')
for topic in sorted(per):
    rr = per[topic]
    hz = [float(x['hz']) for x in rr if float(x['hz']) > 0]
    ages = [float(x['age_mean_ms']) for x in rr if int(x['n']) > 0 and float(x['age_mean_ms']) > 0]
    amax = max([float(x['age_max_ms']) for x in rr] or [0])
    kb = max([float(x['kb']) for x in rr] or [0])
    print(f'{topic:<24}{sum(hz)/len(hz):10.2f}{min(hz):9.2f}'
          f'{(sum(ages)/len(ages) if ages else 0):13.1f}{amax:11.1f}{kb:8.0f}')

# real-time factor
sims = [float(x['sim_t']) for x in trows if float(x['sim_t']) > 0]
walls = [float(x['t_wall']) for x in trows if float(x['sim_t']) > 0]
if len(sims) > 2:
    print(f'\nRTF (sim/wall): {(sims[-1]-sims[0])/(walls[-1]-walls[0]):.2f}')

# ---------------- node logs ----------------
log = open(f'{D}/console.log', errors='ignore').read()
proc = [float(x) for x in re.findall(r'proc=([0-9.]+)ms', log)]
print('\n### A3D planning cycle (proc_ms from node log)')
if proc:
    m, p50, p95, mx = stats(proc)
    print(f'n={len(proc)}  mean {m:.1f}  p50 {p50:.1f}  p95 {p95:.1f}  max {mx:.1f} ms')

mp = re.findall(r'IMU \+ Map \+ Input Downsample: ([0-9.]+) ave match: ([0-9.]+) '
                r'ave solve: ([0-9.]+)\s+ave ICP: ([0-9.]+)\s+map incre: ([0-9.]+) '
                r'ave total: ([0-9.]+) icp: ([0-9.]+) construct H: ([0-9.]+)', log)
print('\n### FAST-LIO mapping (per-frame, from built-in timer)')
if mp:
    f = [[float(x) for x in row] for row in mp]
    total = [a[0] + a[3] + a[4] for a in f]
    for idx, name in ((0, 'IMU+downsample'), (3, 'ICP (t3-t1)'), (4, 'map increment'),
                      (5, 'ave total (cum.)')):
        v = [a[idx] for a in f]
        print(f'{name:<20} mean {sum(v)/len(v)*1e3:7.2f} ms   max {max(v)*1e3:7.2f} ms')
    print(f'{"per-frame sum":<20} mean {sum(total)/len(total)*1e3:7.2f} ms   '
          f'p95 {sorted(total)[int(len(total)*0.95)]*1e3:7.2f} ms   max {max(total)*1e3:7.2f} ms')
    print(f'frames logged: {len(f)}')

# control rate from run.csv
run = list(csv.DictReader(open(f'{D}/run.csv')))
if len(run) > 2:
    t0, t1 = float(run[0]['t']), float(run[-1]['t'])
    print(f'\nControl loop: {len(run)} rows over {t1 - t0:.1f} sim s = '
          f'{(len(run)-1)/(t1-t0):.1f} Hz (target 20 Hz)')
