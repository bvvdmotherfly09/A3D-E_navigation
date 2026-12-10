#!/usr/bin/env python3
"""从 data/csv 出图（不需要 ROS 环境，只要 numpy/matplotlib）。

    python3 make_figures.py            # 出全部图到 ../figures

产出：
  fig1_trajectory.png      ENU 轨迹（按 v_ratio 着色）+ 起点/目标
  fig2_nav_timeseries.png  dist / v_ratio / 指令速度 / 状态 四联
  fig3_state_timeline.png  状态机与 ESCAPE/D1-D4 时间线
  fig4_localmap_topview.png  最后一帧 localmap 俯视（按高程着色）+ 轨迹
  fig5_never_stop.png      v_ratio 分布与"零速区间"（永不停车证据）
"""
import csv
import json
import os
import sqlite3
import struct
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Patch

HERE = os.path.dirname(os.path.abspath(__file__))
EXP = os.path.dirname(HERE)
CSVD = os.path.join(EXP, 'data', 'csv')
FIGD = os.path.join(EXP, 'figures')
BAGS = os.environ.get('A3D_BAGS_DIR', os.path.expanduser('~/work_space_A3DE/bags'))

# 图上要写中文，挑一个机器上真有的 CJK 字体（缺字会变成方框）
for _f in ('Noto Sans CJK JP', 'Noto Sans CJK SC', 'Droid Sans Fallback',
           'AR PL UMing CN', 'WenQuanYi Zen Hei'):
    if _f in {f.name for f in matplotlib.font_manager.fontManager.ttflist}:
        matplotlib.rcParams['font.sans-serif'] = [_f, 'DejaVu Sans']
        break
matplotlib.rcParams['axes.unicode_minus'] = False

BAG_LABEL = {
    'a3d_20261210_145247': 'bag1  14:52:47 (225.6 s)',
    'a3d_20261210_163057': 'bag2  16:30:57 (173.5 s)',
}
BAGS_ORDER = ['a3d_20261210_145247', 'a3d_20261210_163057']

STATE_COLOR = {
    'NAVIGATE': '#2e7d32',
    'SCAN': '#1565c0',
    'LOW_FORCE': '#f9a825',
    'DONE': '#6a1b9a',
    'IDLE': '#9e9e9e',
    'ESTOP': '#c62828',
}


def load(name):
    def rd(tag):
        p = os.path.join(CSVD, name + '_' + tag + '.csv')
        if not os.path.exists(p):
            return []
        return list(csv.DictReader(open(p)))
    return rd


def f(v, d=0.0):
    try:
        return float(v)
    except (TypeError, ValueError):
        return d


def t0_of(rows):
    return f(rows[0]['t']) if rows else 0.0


# --------------------------------------------------------------------------
def traj(bags):
    fig, axes = plt.subplots(1, len(bags), figsize=(6.2 * len(bags), 5.6), squeeze=False)
    for ax, name in zip(axes[0], bags):
        rd = load(name)
        enu = rd('enu')
        st = rd('status')
        x = np.array([f(r['x']) for r in enu])
        y = np.array([f(r['y']) for r in enu])
        v = np.array([f(r['v_ratio']) for r in st])[:len(x)]
        if len(v) < len(x):
            v = np.concatenate([v, np.full(len(x) - len(v), np.nan)])
        t = np.array([f(r['t']) for r in enu])
        t -= t[0]
        sc = ax.scatter(x, y, c=t, s=6, cmap='viridis', linewidths=0)
        ax.plot(x, y, '-', lw=0.6, color='0.75', zorder=0)
        ax.plot(x[0], y[0], '^', ms=11, mfc='#1565c0', mec='k', label='起点')
        st0 = st[0] if st else {}
        gx, gy = f(st0.get('goal_x'), np.nan), f(st0.get('goal_y'), np.nan)
        if gx == gx and gy == gy:
            ax.plot(gx, gy, '*', ms=16, mfc='#c62828', mec='k', label='目标')
            ax.plot([x[-1], gx], [y[-1], gy], ':', color='#c62828', lw=1.0)
        ax.plot(x[-1], y[-1], 'o', ms=9, mfc='#2e7d32', mec='k', label='终点')
        ax.set_aspect('equal', 'box')
        ax.set_xlabel('E / m   (ENU x)')
        ax.set_ylabel('N / m   (ENU y)')
        pathlen = float(np.sum(np.hypot(np.diff(x), np.diff(y))))
        netdisp = float(np.hypot(x[-1] - x[0], y[-1] - y[0]))
        gdist = float(np.hypot(x[-1] - gx, y[-1] - gy)) if gx == gx else float('nan')
        ax.set_title('%s\n路径 %.1f m，净位移 %.1f m，末距目标 %.1f m' % (
            BAG_LABEL.get(name, name), pathlen, netdisp, gdist), fontsize=10)
        ax.grid(alpha=0.3, ls=':')
        ax.legend(loc='best', fontsize=8)
        cb = fig.colorbar(sc, ax=ax, shrink=0.8)
        cb.set_label('t / s')
    fig.suptitle('图1  ENU 轨迹（颜色=时间）', fontsize=13)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGD, 'fig1_trajectory.png'), dpi=130)
    plt.close(fig)


# --------------------------------------------------------------------------
def nav_timeseries(bags):
    fig, axes = plt.subplots(len(bags), 4, figsize=(20, 3.4 * len(bags)), squeeze=False)
    for i, name in enumerate(bags):
        rd = load(name)
        st = rd('status')
        sp = rd('setpoint')
        tt = np.array([f(r['t']) for r in st])
        tt -= tt[0]
        dist = np.array([f(r['dist']) for r in st])
        vr = np.array([f(r['v_ratio']) for r in st])
        state = [r['state'] for r in st]
        estop = np.array([1.0 if r['gate'] == 'estop' else np.nan for r in st])
        ts = np.array([f(r['t']) for r in sp])
        ts -= ts[0] if len(ts) else 0
        v = np.array([f(r['v']) for r in sp])
        w = np.array([f(r['w']) for r in sp])

        ax = axes[i][0]
        ax.plot(tt, dist, color='#1565c0', lw=1.2)
        ax.set_ylabel('dist / m')
        ax.set_title('%s — 距目标距离' % BAG_LABEL.get(name, name), fontsize=10)
        ax.grid(alpha=0.3, ls=':')
        for x0, x1, s in runs(state, tt):
            if s != 'NAVIGATE':
                ax.axvspan(x0, x1, color=STATE_COLOR.get(s, '#eeeeee'), alpha=0.18, lw=0)

        ax = axes[i][1]
        ax.plot(tt, vr, color='#2e7d32', lw=0.8)
        ax.axhline(0.0, color='k', lw=0.6)
        ax.set_ylim(-0.05, 1.05)
        ax.set_ylabel('v_ratio')
        ax.set_title('v_ratio（>0 即"不停车"）', fontsize=10)
        ax.grid(alpha=0.3, ls=':')

        ax = axes[i][2]
        ax.plot(ts, v, color='#6a1b9a', lw=0.9, label='v / (m/s)')
        ax.plot(ts, w, color='#ef6c00', lw=0.6, alpha=0.7, label='w / (rad/s)')
        ax.legend(fontsize=8, loc='upper right')
        ax.set_ylabel('指令')
        ax.set_title('motion_setpoint', fontsize=10)
        ax.grid(alpha=0.3, ls=':')

        ax = axes[i][3]
        ax.plot(tt, estop, '|', color='#c62828', ms=10)
        for x0, x1, s in runs(state, tt):
            ax.axvspan(x0, x1, color=STATE_COLOR.get(s, '#eeeeee'), alpha=0.35, lw=0)
        ax.set_yticks([])
        ax.set_title('状态（同色带）/ 红色=estop 门控', fontsize=10)
        ax.legend(handles=[Patch(color=STATE_COLOR[s], label=s) for s in STATE_COLOR
                           if s in set(state)], fontsize=7, loc='upper left')
        for a in axes[i]:
            a.set_xlabel('t / s')
    fig.suptitle('图2  导航时序：距离、v_ratio、指令、状态', fontsize=13)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGD, 'fig2_nav_timeseries.png'), dpi=130)
    plt.close(fig)


def runs(seq, tt):
    out = []
    for i, s in enumerate(seq):
        if not out or out[-1][2] != s:
            out.append([tt[i], tt[i], s])
        else:
            out[-1][1] = tt[i]
    return [tuple(r) for r in out]


# --------------------------------------------------------------------------
def state_timeline(bags):
    fig, axes = plt.subplots(len(bags), 1, figsize=(13, 1.9 * len(bags) + 0.6), squeeze=False)
    for i, name in enumerate(bags):
        rd = load(name)
        st = rd('status')
        boss = rd('boss')
        tt = np.array([f(r['t']) for r in st])
        tt -= tt[0]
        state = [r['state'] for r in st]
        ax = axes[i][0]
        ax.set_yticks([1.0, 0.55, 0.1])
        ax.set_yticklabels(['a3d 状态', 'a3d_e 模式', 'estop'], fontsize=8)
        ax.set_ylim(-0.1, 1.5)
        for x0, x1, s in runs(state, tt):
            ax.barh(1.0, x1 - x0, left=x0, height=0.3, color=STATE_COLOR.get(s, '#9e9e9e'))
        if boss:
            tb = np.array([f(r['t']) for r in boss])
            tb -= tt[0]
            modes = [r['mode'] for r in boss]
            cmap = {'NAVIGATE': '#2e7d32', 'ESCAPE': '#c62828'}
            for x0, x1, s in runs(modes, tb):
                ax.barh(0.55, x1 - x0, left=x0, height=0.3, color=cmap.get(s, '#9e9e9e'))
        es = [f(r['t']) - tt[0] for r in st if r['gate'] == 'estop']
        if es:
            ax.plot(es, [0.1] * len(es), '|', color='#c62828', ms=8)
        ax.set_title(BAG_LABEL.get(name, name) + '  状态时间线', fontsize=10)
        ax.set_xlabel('t / s')
        ax.grid(axis='x', alpha=0.3, ls=':')
        hs = [Patch(color=STATE_COLOR[s], label=s) for s in STATE_COLOR if s in set(state)]
        hs += [Patch(color='#c62828', label='ESCAPE(a3d_e)')]
        ax.legend(handles=hs, ncol=7, fontsize=7, loc='upper center',
                  bbox_to_anchor=(0.5, 1.45), frameon=False)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGD, 'fig3_state_timeline.png'), dpi=130)
    plt.close(fig)


# --------------------------------------------------------------------------
def _read_cloud(db, topic='/a3d/local_map', last=True):
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import PointCloud2
    con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
    cur = con.cursor()
    row = cur.execute('SELECT id FROM topics WHERE name=?', (topic,)).fetchone()
    if not row:
        return None, None
    q = 'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp %s LIMIT 1'
    r = cur.execute(q % ('DESC' if last else 'ASC'), (row[0],)).fetchone()
    m = deserialize_message(bytes(r[1]), PointCloud2)
    n, step, d = m.width * m.height, m.point_step, m.data
    pts = np.zeros((n, 3), dtype=np.float32)
    for i in range(n):
        pts[i] = struct.unpack_from('<fff', d, i * step)
    return pts, r[0] / 1e9


def localmap_topview(bags):
    fig, axes = plt.subplots(1, len(bags), figsize=(6.6 * len(bags), 6.0), squeeze=False)
    for ax, name in zip(axes[0], bags):
        db = os.path.join(BAGS, name, 'bag', 'bag_0.db3')
        if not os.path.exists(db):
            ax.text(0.5, 0.5, '缺 %s' % db, ha='center', transform=ax.transAxes)
            continue
        pts, ts = _read_cloud(db)
        rd = load(name)
        enu = rd('enu')
        x = np.array([f(r['x']) for r in enu])
        y = np.array([f(r['y']) for r in enu])
        if pts is None:
            continue
        sc = ax.scatter(pts[:, 0], pts[:, 1], c=pts[:, 2], s=3, cmap='jet',
                        vmin=-0.5, vmax=1.5, linewidths=0)
        ax.plot(x, y, '-', color='k', lw=1.3, label='轨迹（里程计）')
        ax.plot(x[-1], y[-1], 'o', mfc='none', mec='k', ms=9)
        ax.set_aspect('equal', 'box')
        ax.set_xlabel('E / m')
        ax.set_ylabel('N / m')
        ax.set_title('%s\n最后一帧 localmap：%d 个 0.15 m 栅格单元（ENU）' % (
            BAG_LABEL.get(name, name), len(pts)), fontsize=10)
        ax.grid(alpha=0.3, ls=':')
        ax.legend(fontsize=8)
        fig.colorbar(sc, ax=ax, shrink=0.8).set_label('z / m')
    fig.tight_layout()
    fig.savefig(os.path.join(FIGD, 'fig4_localmap_topview.png'), dpi=130)
    plt.close(fig)


# --------------------------------------------------------------------------
def never_stop(bags):
    fig, axes = plt.subplots(1, len(bags) + 1, figsize=(5.4 * (len(bags) + 1), 4.4), squeeze=False)
    ax = axes[0][0]
    for name in bags:
        rd = load(name)
        st = rd('status')
        vr = np.array([f(r['v_ratio']) for r in st])
        ax.hist(vr, bins=40, range=(0, 1), alpha=0.55, label=BAG_LABEL.get(name, name))
    ax.set_xlabel('v_ratio')
    ax.set_ylabel('帧数')
    ax.set_title('v_ratio 分布（0 只在复位/急停瞬间）', fontsize=10)
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3, ls=':')

    for j, name in enumerate(bags, start=1):
        rd = load(name)
        st = rd('status')
        tt = np.array([f(r['t']) for r in st])
        tt -= tt[0]
        sp = rd('setpoint')
        ts = np.array([f(r['t']) for r in sp])
        ts -= ts[0] if len(ts) else 0
        v = np.array([f(r['v']) for r in sp])
        ax = axes[0][j]
        dt = np.median(np.diff(ts)) if len(ts) > 2 else 0.1
        w = np.array([f(r['w']) for r in sp])
        stop = v <= 1e-6
        full_stop = (np.abs(v) <= 1e-6) & (np.abs(w) <= 1e-6)
        # 连续零速区间的长度
        seg, cur = [], 0
        for s in stop:
            if s:
                cur += 1
            elif cur:
                seg.append(cur * dt)
                cur = 0
        if cur:
            seg.append(cur * dt)
        ax.plot(ts, v, lw=0.8, color='#6a1b9a', label='指令 v')
        ax.fill_between(ts, 0, v, where=stop, color='#f9a825', alpha=0.5, step='mid',
                        label='v=0（仍可原地转）')
        ax.fill_between(ts, 0, v.max() if len(v) else 1, where=full_stop,
                        color='#c62828', alpha=0.45, step='mid', label='完全静止 v=w=0')
        ax.set_xlabel('t / s')
        ax.set_ylabel('指令 v / (m/s)')
        n0 = int(stop.sum())
        seg2, cur = [], 0
        for s_ in full_stop:
            if s_:
                cur += 1
            elif cur:
                seg2.append(cur * dt)
                cur = 0
        if cur:
            seg2.append(cur * dt)
        ax.set_title('%s\nv>0 占 %.1f%%；v=0 段最长 %.1f s；完全静止最长 %.1f s' % (
            name, 100.0 * (1 - n0 / max(1, len(v))), max(seg) if seg else 0.0,
            max(seg2) if seg2 else 0.0), fontsize=9)
        ax.grid(alpha=0.3, ls=':')
        if seg:
            ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(FIGD, 'fig5_never_stop.png'), dpi=130)
    plt.close(fig)


def main():
    os.makedirs(FIGD, exist_ok=True)
    bags = [b for b in BAGS_ORDER if os.path.exists(os.path.join(CSVD, b + '_status.csv'))]
    if not bags:
        print('没有 CSV，先跑 export_csv.py')
        return 1
    print('出图:', bags)
    traj(bags)
    nav_timeseries(bags)
    state_timeline(bags)
    localmap_topview(bags)
    never_stop(bags)
    for fn in sorted(os.listdir(FIGD)):
        if fn.startswith('fig'):
            print('  ✓', fn)
    return 0


if __name__ == '__main__':
    sys.exit(main())
