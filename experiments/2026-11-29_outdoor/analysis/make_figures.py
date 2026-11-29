#!/usr/bin/env python3
"""生成实验图：状态机/目标距离时间线 + GNSS 门控锁死曲线。

用法::

    python3 make_figures.py <csv_dir> <figure_dir>

输出 ``fig1_state_timeline.png``、``fig2_gnss_gate.png``。
只依赖 CSV（不需要 ROS），标签用英文以免缺中文字体。
"""
import glob
import json
import math
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import matplotlib.patches as mpatches  # noqa: E402

STATE_COLOR = {
    'NAVIGATE': '#3fb950', 'FAILED': '#f85149', 'WAIT_GOAL': '#8b949e',
    'STALLED': '#d29922', 'SPINUP': '#58a6ff', 'RECOVER': '#a371f7',
    'WARMUP': '#484f58', 'ARRIVED': '#39c5cf', 'LOW_FORCE': '#db6d28',
}


def read_csv(path):
    if not os.path.exists(path):
        return []
    with open(path) as fh:
        head = fh.readline().strip().split(',')
        rows = []
        for line in fh:
            parts = line.rstrip('\n').split(',')
            if len(parts) == len(head):
                rows.append(dict(zip(head, parts)))
    return rows


def fnum(v, d=float('nan')):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def fig1(csv_dir, out):
    tags = sorted({os.path.basename(p).rsplit('_status.csv', 1)[0]
                   for p in glob.glob(os.path.join(csv_dir, 'a3d_*_status.csv'))
                   if not p.endswith('_odom_status.csv')})
    fig, axes = plt.subplots(2, 3, figsize=(15, 6.5), sharex=False)
    axes = axes.ravel()
    for ax, tag in zip(axes, tags):
        st = read_csv(os.path.join(csv_dir, f'{tag}_status.csv'))
        sp = read_csv(os.path.join(csv_dir, f'{tag}_setpoint.csv'))
        if not st:
            continue
        t = [fnum(r['t']) for r in st]
        dist = [fnum(r['dist']) for r in st]
        vr = [fnum(r['v_ratio']) for r in st]
        # 状态底色
        y0, y1 = 0.0, max([d for d in dist if d == d] or [1.0]) * 1.05 + 0.2
        prev, tprev = None, t[0]
        for i, r in enumerate(st):
            s = r['state']
            if s != prev:
                if prev is not None:
                    ax.axvspan(tprev, t[i], color=STATE_COLOR.get(prev, '#30363d'),
                               alpha=0.16, lw=0)
                prev, tprev = s, t[i]
        ax.axvspan(tprev, t[-1], color=STATE_COLOR.get(prev, '#30363d'),
                   alpha=0.16, lw=0)
        ax.plot(t, dist, color='#58a6ff', lw=1.6, label='dist to goal [m]')
        ax2 = ax.twinx()
        if sp:
            ax2.plot([fnum(r['t']) for r in sp], [fnum(r['v']) for r in sp],
                     color='#f0883e', lw=0.9, alpha=0.8, label='cmd v [m/s]')
            ax2.set_ylim(0, max(0.4, max([fnum(r['v'], 0) for r in sp] or [0.3]) * 1.4))
        ax.set_title(f'{tag[-6:]}  ({t[-1]:.0f}s)', fontsize=9)
        ax.set_ylabel('dist [m]', fontsize=8)
        ax.set_ylim(y0, y1)
        ax.grid(alpha=0.15)
        # 状态图例
        seen = {r['state'] for r in st}
        ax.legend(handles=[mpatches.Patch(color=STATE_COLOR.get(s, '#30363d'),
                                          alpha=0.4, label=s) for s in sorted(seen)],
                  fontsize=6, loc='upper right', ncol=2)
        for lbl in ax.get_xticklabels() + ax.get_yticklabels():
            lbl.set_fontsize(7)
        ax.set_xlabel('t [s]', fontsize=8)
    fig.suptitle('A3D outdoor run 2026-11-29 — state / distance-to-goal / commanded speed',
                 fontsize=11)
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print(f'  {os.path.basename(out)}')


def fig2(csv_dir, out):
    tags = sorted({os.path.basename(p).rsplit('_odom_status.csv', 1)[0]
                   for p in glob.glob(os.path.join(csv_dir, 'a3d_*_odom_status.csv'))})
    fig, axes = plt.subplots(1, 2, figsize=(12, 4.2))
    # 左：累计 used / rejected（锁死特征：used 不再增长，rejected 猛涨）
    ax = axes[0]
    tt, used, rej, jump = [], [], [], []
    offset = 0.0
    for tag in tags:
        rows = read_csv(os.path.join(csv_dir, f'{tag}_odom_status.csv'))
        for r in rows:
            tt.append(offset + fnum(r['t'], 0.0))
            used.append(fnum(r['used'], 0.0))
            rej.append(fnum(r['rejected'], 0.0))
            jump.append(fnum(r['jumps'], 0.0))
        if rows:
            offset = tt[-1]
    ax.plot(tt, used, color='#3fb950', lw=1.8, label='gate used (accepted fixes)')
    ax.plot(tt, rej, color='#f85149', lw=1.8, label='gate rejected')
    ax.plot(tt, jump, color='#d29922', lw=1.2, ls='--', label='of which: jump')
    ax.axhline(used[0] if used else 0, color='#3fb950', lw=0.6, ls=':')
    ax.set_xlabel('session time [s] (bags concatenated)')
    ax.set_ylabel('cumulative count')
    ax.set_title('GNSS gate counters — used freezes ⇒ permanently degraded', fontsize=10)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.15)

    # 右：跨 bag 的绝对 GNSS 轨迹（换场地的跳变）
    ax = axes[1]
    seq = []
    for meta_p in sorted(glob.glob(os.path.join(csv_dir, 'a3d_*_meta.json'))):
        m = json.load(open(meta_p))
        for r in read_csv(os.path.join(csv_dir, f"{m['bag']}_gnss.csv")):
            seq.append((m['t_start_unix'] + fnum(r['t'], 0.0),
                        fnum(r['lat'], 0.0), fnum(r['lon'], 0.0)))
    seq.sort()
    if seq:
        lat0, lon0 = seq[0][1], seq[0][2]
        de = [(lon - lon0) * math.pi / 180 * 6378137.0 * math.cos(lat0 * math.pi / 180)
              for _, lat, lon in seq]
        dn = [(lat - lat0) * math.pi / 180 * 6378137.0 for _, lat, lon in seq]
        ax.plot(de, dn, color='#58a6ff', lw=1.2, marker='.', ms=3)
        # 标出 >2 m 的单步跳变
        for a, b in zip(range(len(de) - 1), range(1, len(de))):
            d = math.hypot(de[b] - de[a], dn[b] - dn[a])
            if d > 2.0:
                ax.annotate('', xy=(de[b], dn[b]), xytext=(de[a], dn[a]),
                            arrowprops=dict(arrowstyle='->', color='#f85149', lw=1.2))
                ax.text(de[b], dn[b], f' {d:.0f} m', color='#f85149', fontsize=7)
        ax.set_xlabel('east [m]')
        ax.set_ylabel('north [m]')
        ax.set_title('GNSS raw track - red arrows: >2 m single-step jumps (site change)',
                     fontsize=10)
        ax.grid(alpha=0.15)
        ax.set_aspect('equal', adjustable='datalim')
    fig.tight_layout()
    fig.savefig(out, dpi=130)
    plt.close(fig)
    print(f'  {os.path.basename(out)}')


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    csv_dir, fig_dir = sys.argv[1], sys.argv[2]
    os.makedirs(fig_dir, exist_ok=True)
    fig1(csv_dir, os.path.join(fig_dir, 'fig1_state_timeline.png'))
    fig2(csv_dir, os.path.join(fig_dir, 'fig2_gnss_gate.png'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
