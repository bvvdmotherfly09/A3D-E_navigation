#!/usr/bin/env python3
"""画「A3D 地图位姿 yaw vs /odom yaw」以及清图请求被拒的证据图。

用法::

    python3 make_yaw_figure.py <csv_dir> <figure_dir>

左图：整段录像里 A3D 地图 pose 的 yaw（/a3d/status.yaw）与 /odom 的 yaw。
      前者恒 0、后者扫过 360° —— 这就是「Livox IMU 不提供姿态」导致的航向缺失。
右图：/a3d/motion_setpoint 的角速度（能看出机器人在原地转）与 GNSS 门控状态。
"""
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        head = fh.readline().strip().split(',')
        return [dict(zip(head, p)) for p in
                (ln.rstrip('\n').split(',') for ln in fh) if len(p) == len(head)]


def fnum(v, d=float('nan')):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    csv_dir, fig_dir = sys.argv[1], sys.argv[2]
    os.makedirs(fig_dir, exist_ok=True)
    tags = sorted({os.path.basename(p).rsplit('_status.csv', 1)[0]
                   for p in glob.glob(os.path.join(csv_dir, 'a3d_*_status.csv'))
                   if not p.endswith('_odom_status.csv')})
    fig, axes = plt.subplots(1, 2, figsize=(13, 4.2))
    for tag in tags:
        st = read_csv(os.path.join(csv_dir, f'{tag}_status.csv'))
        od = read_csv(os.path.join(csv_dir, f'{tag}_odom.csv'))
        sp = read_csv(os.path.join(csv_dir, f'{tag}_setpoint.csv'))
        gst = read_csv(os.path.join(csv_dir, f'{tag}_odom_status.csv'))
        if not st or not od:
            continue
        t_st = [fnum(r['t']) for r in st]
        yaw_map = [math.degrees(fnum(r['yaw'], 0.0)) for r in st]
        ax = axes[0]
        ax.plot([fnum(r['t']) for r in od],
                [math.degrees(fnum(r['yaw'], 0.0)) for r in od],
                color='#58a6ff', lw=1.2, label='/odom yaw (gyro)')
        ax.plot(t_st, yaw_map, color='#f85149', lw=1.8,
                label='A3D map pose yaw')

        ax2 = axes[1]
        if sp:
            ax2.plot([fnum(r['t']) for r in sp], [fnum(r['w']) for r in sp],
                     color='#d29922', lw=1.0, label='cmd angular.z [rad/s]')
        if gst:
            ax2.plot([fnum(r['t']) for r in gst],
                     [1 if r.get('gnss_state') == 'degraded' else 0
                      for r in gst], color='#a371f7', lw=1.4, ls='--',
                     label='GNSS degraded (1=yes)')
            ax2.plot([fnum(r['t']) for r in gst],
                     [fnum(r['used'], 0) / 100.0 for r in gst],
                     color='#3fb950', lw=1.0, label='gate used / 100')

    ax = axes[0]
    ax.set_xlabel('t [s]')
    ax.set_ylabel('yaw [deg]')
    ax.set_title('A3D map yaw stuck at 0 while the robot really turned 360°',
                 fontsize=10)
    ax.legend(fontsize=8, loc='center left')
    ax.grid(alpha=0.15)
    ax = axes[1]
    ax.set_xlabel('t [s]')
    ax.set_title('turn-in-place commands and GNSS gate during the run', fontsize=10)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.15)
    fig.tight_layout()
    out = os.path.join(fig_dir, 'fig1_yaw_vs_odom.png')
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print(f'  {os.path.basename(out)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
