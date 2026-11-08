#!/usr/bin/env python3
"""Compare action-step control vs direct V track-speed control."""
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
RUNS = {'actions': 'Actions (F/L/R)', 'direct': 'Direct V (30 Hz)'}
COLORS = {'actions': '#d95f02', 'direct': '#1b9e77'}
summary = {}
plt.rcParams.update({'font.size': 9})
fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True, constrained_layout=True)
for name, label in RUNS.items():
    d = np.genfromtxt(HERE / f'{name}.csv', delimiter=',', names=True)
    t = d['t'] - d['t'][0]
    v = d['v']
    yaw = np.unwrap(d['yaw'])
    path = np.hypot(np.diff(d['x']), np.diff(d['y'])).sum()
    acc = np.gradient(v, t)
    jerk = np.gradient(acc, t)
    yaw_rate = np.gradient(yaw, t)
    yaw_acc = np.gradient(yaw_rate, t)
    summary[name] = {
        'duration_s': round(float(t[-1]), 2),
        'path_length_m': round(float(path), 3),
        'final_error_m': round(float(d['dist'][-1]), 3),
        'mean_speed_m_s': round(float(v.mean()), 4),
        'speed_std_m_s': round(float(v.std()), 4),
        'accel_rms_m_s2': round(float(np.sqrt(np.mean(acc ** 2))), 4),
        'jerk_rms_m_s3': round(float(np.sqrt(np.mean(jerk ** 2))), 4),
        'yaw_rate_rms_deg_s': round(float(np.degrees(np.sqrt(np.mean(yaw_rate ** 2)))), 3),
        'yaw_acc_rms_deg_s2': round(float(np.degrees(np.sqrt(np.mean(yaw_acc ** 2)))), 3),
    }
    axes[0].plot(t, v, color=COLORS[name], lw=1.0, label=label)
    axes[1].plot(t, np.degrees(yaw), color=COLORS[name], lw=1.0, label=label)
axes[0].set_ylabel('speed [m/s]')
axes[0].set_title('Longitudinal smoothness: step actions vs direct track-speed V')
axes[0].legend()
axes[0].grid(alpha=0.25)
axes[1].set_ylabel('yaw [deg]')
axes[1].set_xlabel('simulation time [s]')
axes[1].legend()
axes[1].grid(alpha=0.25)
fig.savefig(HERE / 'smoothness.png', dpi=180, bbox_inches='tight')
plt.close(fig)
with open(HERE / 'summary.json', 'w') as f:
    json.dump(summary, f, indent=2)
print(json.dumps(summary, indent=2))
