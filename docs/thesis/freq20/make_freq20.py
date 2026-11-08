#!/usr/bin/env python3
"""Summarise the 20 Hz slalom run and plot control rate / planning time."""
import csv
import json
import re
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
LOG = HERE / 'slalom_20hz.log'

d = np.genfromtxt(HERE / 'slalom_20hz.csv', delimiter=',', names=True)
t = d['t'] - d['t'][0]
dt = np.diff(t)
rate = 1.0 / np.maximum(dt, 1e-6)
path = float(np.hypot(np.diff(d['x']), np.diff(d['y'])).sum())
summary = {
    'scenario': 'slalom',
    'goal': [28.0, 0.0],
    'path_length_m': round(path, 2),
    'duration_s': round(float(t[-1]), 2),
    'final_error_m': round(float(d['dist'][-1]), 3),
    'arrived_0_5m': bool(d['dist'][-1] <= 0.5),
    'control_rate_median_hz': round(float(np.median(rate)), 2),
    'control_rate_mean_hz': round(float(rate.mean()), 2),
    'control_rate_p05_hz': round(float(np.percentile(rate, 5)), 2),
    'config': 'N=24, r_max=6 m, sigmoid, flatness=0.93, DBSCAN, voxel=0.20 m, direct V',
}

# proc= lines from the node log
proc = []
if LOG.exists():
    for line in LOG.read_text(errors='ignore').splitlines():
        m = re.search(r'#(\d+).*proc=([0-9.]+)ms', line)
        if m:
            proc.append((int(m.group(1)), float(m.group(2))))
proc = np.array(proc, dtype=float)
if len(proc):
    summary['proc_median_ms'] = round(float(np.median(proc[:, 1])), 2)
    summary['proc_mean_ms'] = round(float(proc[:, 1].mean()), 2)
    summary['proc_p95_ms'] = round(float(np.percentile(proc[:, 1], 95)), 2)
    # map frame index to sim time using measured control rate
    proc_t = proc[:, 0] / max(summary['control_rate_median_hz'], 1e-6)
    proc_t -= proc_t[0]
else:
    summary['proc_median_ms'] = None
    proc_t = None

with open(HERE / 'summary.json', 'w') as f:
    json.dump(summary, f, indent=2)
print(json.dumps(summary, indent=2))

fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=False, constrained_layout=True)
axes[0].plot(t[1:], rate, '.', ms=1.5, color='#1f77b4', alpha=0.35, label='instantaneous')
if len(rate) > 20:
    k = 20
    smooth = np.convolve(rate, np.ones(k) / k, mode='valid')
    axes[0].plot(t[k:], smooth, color='#d62728', lw=1.4, label='1 s rolling mean')
axes[0].axhline(20.0, color='k', ls='--', lw=0.9, label='20 Hz target')
axes[0].set_ylabel('control rate [Hz]')
axes[0].set_xlabel('simulation time [s]')
axes[0].set_title(f'20 Hz decoupled A3D control — slalom, {summary["control_rate_median_hz"]:.2f} Hz median')
axes[0].set_ylim(0, 30)
axes[0].legend(fontsize=8)
axes[0].grid(alpha=0.25)

if len(proc):
    axes[1].plot(proc_t, proc[:, 1], '.', ms=2.5, color='#2ca02c', alpha=0.6)
    axes[1].axhline(50.0, color='k', ls='--', lw=0.9, label='20 Hz period (50 ms)')
    axes[1].axhline(summary['proc_median_ms'], color='#d62728', ls='-', lw=1.0,
                    label=f'median {summary["proc_median_ms"]:.1f} ms')
    axes[1].set_ylabel('A3D evaluate time [ms]')
    axes[1].set_xlabel('simulation time [s]')
    axes[1].set_title('Planning cost per control tick')
    axes[1].set_ylim(0, 55)
    axes[1].legend(fontsize=8)
    axes[1].grid(alpha=0.25)
else:
    axes[1].text(0.5, 0.5, 'no proc log', ha='center')
fig.savefig(HERE / 'control_performance.png', dpi=180, bbox_inches='tight')
plt.close(fig)
