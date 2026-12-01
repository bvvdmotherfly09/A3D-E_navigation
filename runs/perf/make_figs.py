#!/usr/bin/env python3
"""Build the performance figures for docs/PERF_PROFILE.md."""
import csv
import re
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

BASE = '/tmp/perf'
OUT = sys.argv[1]

ROLE_ORDER = ['gz', 'gz_bridge', 'a3d_e', 'fastlio', 'emulator', 'bridge',
              'livox', 'rsp', 'static_tf', 'launch']
COLORS = dict(zip(ROLE_ORDER, plt.cm.tab20(np.linspace(0, 1, len(ROLE_ORDER)))))


def load_cpu(run):
    rows = list(csv.DictReader(open(f'{BASE}/{run}/proc.csv')))
    per = defaultdict(dict)
    for r in rows:
        per[r['role']][float(r['t'])] = float(r['cpu_pct'])
    ts = sorted(set(float(r['t']) for r in rows))
    return per, ts


def load_rss(run):
    rows = list(csv.DictReader(open(f'{BASE}/{run}/proc.csv')))
    per = defaultdict(dict)
    for r in rows:
        per[r['role']][float(r['t'])] = float(r['rss_mb'])
    ts = sorted(set(float(r['t']) for r in rows))
    return per, ts


# ---------------------------------------------------------------- fig 1 (CPU)
fig, ax = plt.subplots(figsize=(12, 5.2))
per, ts = load_cpu('field_base')
stack = []
labels = []
for role in ROLE_ORDER:
    y = np.interp(ts, sorted(per[role]), [per[role][k] for k in sorted(per[role])])
    stack.append(y)
    labels.append(role)
ax.stackplot(ts, *stack, labels=labels, colors=[COLORS[r] for r in labels], alpha=0.9)
total = np.sum(stack, axis=0)
ax.plot(ts, total, color='k', lw=1.6, label='total')
ax.axhline(100, color='k', ls=':', lw=0.8)
ax.axhline(200, color='k', ls=':', lw=0.8)
ax.set_xlabel('wall time [s]')
ax.set_ylabel('CPU [% of one core]')
ax.set_title('A3D-E + FAST-LIO2 + Gazebo CPU on obst_field (8-core VM, 4 GB)')
ax.set_xlim(0, max(ts))
ax.legend(loc='upper right', ncol=3, fontsize=8)
ax.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(f'{OUT}/perf_cpu_field.png', dpi=140)
plt.close(fig)

# ------------------------------------------------------------- fig 2 (memory)
fig, axes = plt.subplots(1, 2, figsize=(12, 4.6), sharey=True)
for ax, run, title in ((axes[0], 'field_base', 'obst_field'),
                       (axes[1], 'course', 'a3d_course')):
    per, ts = load_rss(run)
    for role in ('gz', 'fastlio', 'a3d_e'):
        y = np.interp(ts, sorted(per[role]), [per[role][k] for k in sorted(per[role])])
        ax.plot(ts, y, label=role, color=COLORS[role], lw=1.6)
    ax.set_title(title)
    ax.set_xlabel('wall time [s]')
    ax.grid(alpha=0.25)
    ax.text(0.02, 0.95, 'FAST-LIO +10-13 MB/min\nA3D-E +5 MB/min',
            transform=ax.transAxes, va='top', fontsize=8,
            bbox=dict(fc='white', alpha=0.8, ec='0.7'))
axes[0].set_ylabel('RSS [MB]')
axes[0].legend(loc='lower right')
fig.suptitle('Per-process RSS: ikd-Tree keeps growing, Gazebo plateaus')
fig.tight_layout()
fig.savefig(f'{OUT}/perf_memory.png', dpi=140)
plt.close(fig)

# ------------------------------------------------------------- fig 3 (timing)
fig, axes = plt.subplots(1, 2, figsize=(12, 4.4))
ax = axes[0]
for run, lab, color in (('field_base', 'obst_field', 'tab:blue'),
                        ('course', 'a3d_course', 'tab:red')):
    log = open(f'{BASE}/{run}/console.log', errors='ignore').read()
    v = [float(x) for x in re.findall(r'proc=([0-9.]+)ms', log)]
    ax.hist(v, bins=np.arange(0, 160, 5), alpha=0.55, label=f'{lab} (n={len(v)})',
            color=color)
ax.axvline(50, color='k', ls='--', lw=1, label='20 Hz budget (50 ms)')
ax.set_xlabel('A3D planning cycle [ms]')
ax.set_ylabel('count')
ax.set_title('A3D evaluate + publish time')
ax.legend(fontsize=8)
ax.grid(alpha=0.25)

ax = axes[1]
for run, lab, color in (('field_base', 'obst_field', 'tab:blue'),
                        ('course', 'a3d_course', 'tab:red')):
    log = open(f'{BASE}/{run}/console.log', errors='ignore').read()
    rows = re.findall(r'IMU \+ Map \+ Input Downsample: ([0-9.]+) ave match: ([0-9.]+) '
                      r'ave solve: ([0-9.]+)\s+ave ICP: ([0-9.]+)\s+map incre: ([0-9.]+) '
                      r'ave total: ([0-9.]+)', log)
    tot = [float(a[0]) + float(a[3]) + float(a[4]) for a in rows]
    ax.plot(tot, label=f'{lab} mean {np.mean(tot)*1e3:.1f} ms', color=color, lw=1)
ax.axhline(0.010, color='k', ls='--', lw=1, label='10 ms tip')
ax.set_xlabel('LIO frame')
ax.set_ylabel('mapping time [s]')
ax.set_title('FAST-LIO per-frame mapping (built-in timer)')
ax.legend(fontsize=8)
ax.grid(alpha=0.25)
fig.tight_layout()
fig.savefig(f'{OUT}/perf_timing.png', dpi=140)
plt.close(fig)
print('figures written to', OUT)
