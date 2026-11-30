#!/usr/bin/env python3
"""把录好的 ROSBAG 里的 local-map（`/a3d/ssmap`）画成 rviz 风格的图，方便检查。

只读 `/a3d/ssmap`（2.5D 高程面，map 系）+ `/a3d/status`（JSON），**不需要 /livox/lidar**，
一个包几十秒。

每个 bag 产出：

* ``<bag>_topmap.png``   —— 俯视高程图（rviz top view 等价物）+ 3D 透视 + 机器人/轨迹/目标
* ``<bag>_split.png``    —— **地面 vs 结构**：左图按"是否地面带"上色（灰=地面，红=结构），
                            右图只画地面带，看地面薄片是否连续
* ``<bag>_overview.png`` —— 六联诊断：高程噪声-距离（全点 vs 地面带）、A3D 格 z 极差
                            直方图、valid_cells/candidates 时间序列、地图规模、轨迹、24 扇区
* ``<bag>_strip.png``    —— 俯视图的时间胶片

用法::

    python3 map_view.py <bag_0.db3 或 bag 目录> [--out DIR] [--title NAME]

**判读要点**（2026-11-30 晚修正过的口径）：

* 地图 z 直方图有两个东西叠在一起：**地面薄片**（≈0，占 30–60%）和**结构**
  （墙/树/建筑，+2…+24 m）。不筛地面就算"邻域 |Δz|"，量到的基本是结构边界，
  跟水平化误差无关 —— 这是第一次分析踩过的坑。
* 所以本脚本所有噪声指标都**先取地面带**（`|z - z_ground| <= 0.30 m`）。
* A3D 格的 z 极差也有两份：含结构的（本该被 `max_cell_height_range` 判成障碍，
  是**正确行为**）和只含地面的（那才是"地图被糊"）。两个都画。
* 地面带的 A3D 格 z 极差中位：M2 修复前 **0.30–0.34 m**、>0.45 占 11–18%；
  修复后（τ=0.3 s）**0.11–0.21 m**、>0.45 占 0–6%。
"""
import argparse
import json
import math
import os
import sqlite3
import sys

import numpy as np

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrow
from mpl_toolkits.mplot3d import Axes3D  # noqa: F401

import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

for _f in ('Noto Sans CJK JP', 'AR PL UMing CN', 'WenQuanYi Zen Hei'):
    try:
        matplotlib.font_manager.findfont(_f, fallback_to_default=False)
        plt.rcParams['font.sans-serif'] = [_f, 'DejaVu Sans']
        break
    except Exception:
        continue
plt.rcParams['axes.unicode_minus'] = False

R_MIN, R_MAX, CELL = 1.0, 6.0, 1.0
N_SECT, M_CELL = 24, int(math.ceil((R_MAX - R_MIN) / CELL))
GROUND_BAND = 0.30          # 判"地面点"的 z 容差 [m]


# ---------------------------------------------------------------- 读包
def cloud_to_xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
    out = np.empty((n, 3), np.float32)
    for i, ax in enumerate(('x', 'y', 'z')):
        if ax not in off:
            return np.zeros((0, 3))
        out[:, i] = np.ndarray((n,), dtype='<f4', buffer=buf,
                               offset=off[ax], strides=(m.point_step,))
    return out


def bag_name(path):
    """`.../a3d_20261130_144004/bag/bag_0.db3` -> `a3d_20261130_144004`"""
    p = os.path.abspath(path)
    if os.path.basename(p) == 'bag_0.db3':
        p = os.path.dirname(p)
        if os.path.basename(p) == 'bag':
            p = os.path.dirname(p)
        return os.path.basename(p)
    return os.path.basename(p)


def find_db(path):
    if os.path.isdir(path):
        for cand in (os.path.join(path, 'bag', 'bag_0.db3'),
                     os.path.join(path, 'bag_0.db3')):
            if os.path.exists(cand):
                return cand
        raise SystemExit(f'{path} 里找不到 bag_0.db3')
    return path


def load(db):
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    names = {t: n for t, n in con.execute('select id,name from topics')}

    def fetch(topic):
        ids = [k for k, n in names.items() if n == topic]
        if not ids:
            return []
        return con.execute('select timestamp,data from messages where topic_id=? '
                           'order by timestamp', (ids[0],)).fetchall()

    ss, st, clr = fetch('/a3d/ssmap'), fetch('/a3d/status'), fetch('/a3d/map_cleared')
    con.close()
    frames = []
    for ts, d in ss:
        p = cloud_to_xyz(ser.deserialize_message(bytes(d), PointCloud2))
        frames.append((ts / 1e9, p[np.isfinite(p).all(axis=1)]))
    stat = []
    for ts, d in st:
        try:
            stat.append((ts / 1e9,
                         json.loads(ser.deserialize_message(bytes(d), String).data)))
        except Exception:
            pass
    clears = [ts / 1e9 for ts, _ in clr]
    if not frames:
        raise SystemExit('bag 里没有 /a3d/ssmap —— 录包时 a3d_node 没跑')
    return frames, stat, clears


def pose_at(stat, t):
    if not stat:
        return np.zeros(4)
    ts = np.array([s[0] for s in stat])
    d = stat[int(np.clip(np.searchsorted(ts, t), 0, len(stat) - 1))][1]
    return np.array([float(d.get('x') or 0.0), float(d.get('y') or 0.0),
                     0.0, float(d.get('yaw') or 0.0)])


def status_at(stat, t):
    if not stat:
        return {}
    ts = np.array([s[0] for s in stat])
    return stat[int(np.clip(np.searchsorted(ts, t), 0, len(stat) - 1))][1]


# ---------------------------------------------------------------- 度量
def ground_datum(z):
    """地面 z：3 cm 直方图里"低 60% 分位以下"最高的峰（地面是最大的一个面）。"""
    lo, hi = float(np.percentile(z, 1)), float(np.percentile(z, 99))
    if not (hi > lo):
        return float(np.median(z))
    hist, edges = np.histogram(z, bins=np.arange(lo, hi + 0.03, 0.03))
    limit = float(np.percentile(z, 60))
    idx = [i for i in range(len(hist)) if edges[i] <= limit]
    if not idx:
        return float(np.median(z))
    i = max(idx, key=lambda j: hist[j])
    return float(0.5 * (edges[i] + edges[i + 1]))


def split_ground(P):
    """返回 (地面掩码, z_ground, 地面占比)。"""
    if len(P) == 0:
        return np.zeros(0, bool), 0.0, 0.0
    zg = ground_datum(P[:, 2])
    m = np.abs(P[:, 2] - zg) <= GROUND_BAND
    return m, zg, float(m.mean())


def neighbour_dz(P, max_pts=1400):
    """按距离分档的 0.30 m 邻域 |Δz| 中位（P 应已筛过地面带）。"""
    if len(P) < 80:
        return {}
    key = np.rint(P / 0.15).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    Q = P[np.sort(idx)]
    r = np.hypot(Q[:, 0], Q[:, 1])
    out = {}
    for lo, hi in ((1, 2), (2, 3), (3, 4), (4, 6), (6, 9)):
        m = (r >= lo) & (r < hi)
        if m.sum() < 40:
            continue
        S = Q[m][:max_pts]
        d2 = ((S[:, None, :2] - S[None, :, :2]) ** 2).sum(-1)
        near = (d2 > 1e-9) & (d2 <= 0.09)
        ok = np.where(near.sum(1) >= 2)[0][:400]
        if len(ok) < 15:
            continue
        out[f'{lo}-{hi}'] = (float(np.median([np.median(np.abs(S[i, 2] - S[near[i], 2]))
                                              for i in ok])),
                             float(lo + hi) / 2.0)
    return out


def a3d_cell_spans(P, pose, min_pts=6):
    """A3D 的 24×5 走廊分格，返回每格 z 极差（机器人系）。"""
    if len(P) < 50:
        return np.zeros(0)
    c, s = math.cos(pose[3]), math.sin(pose[3])
    dx, dy = P[:, 0] - pose[0], P[:, 1] - pose[1]
    L = np.stack([c * dx + s * dy, -s * dx + c * dy, P[:, 2] - pose[2]], axis=1)
    ang = np.arange(N_SECT) * 2 * math.pi / N_SECT
    ca, sa = np.cos(ang)[:, None], np.sin(ang)[:, None]
    lat = ca * L[None, :, 1] - sa * L[None, :, 0]
    rad = ca * L[None, :, 0] + sa * L[None, :, 1]
    spans = []
    for i in range(N_SECT):
        ins = (np.abs(lat[i]) <= 0.285) & (rad[i] >= R_MIN) & (rad[i] <= R_MAX)
        if not ins.any():
            continue
        rr, zz = rad[i][ins], L[ins, 2]
        for k in range(M_CELL):
            sel = (rr >= R_MIN + k * CELL) & (rr < R_MIN + (k + 1) * CELL)
            if sel.sum() < min_pts:
                continue
            zk = zz[sel]
            med = np.median(zk)
            kk = zk[np.abs(zk - med) <= 0.35]
            if len(kk) < min_pts:
                continue
            spans.append(float(kk.max() - kk.min()))
    return np.array(spans)


# ---------------------------------------------------------------- 画图
def robot_marker(ax, pose, color='lime'):
    x, y, _, yaw = pose
    ax.plot(x, y, 'o', ms=7, color=color, mec='k', mew=0.8, zorder=5)
    ax.add_patch(FancyArrow(x, y, 0.55 * math.cos(yaw), 0.55 * math.sin(yaw),
                            width=0.06, head_width=0.22, head_length=0.22,
                            color=color, length_includes_head=True, zorder=5))


def draw_top(ax, pts, pose, traj, goal, title='', vmin=None, vmax=None, cbar_ax=None):
    if len(pts) == 0:
        ax.set_title(title + '（无地图）')
        return None
    z = pts[:, 2]
    if vmin is None:
        vmin, vmax = np.percentile(z, [3, 97])
    sc = ax.scatter(pts[:, 0], pts[:, 1], c=z, cmap='turbo', s=1.6,
                    vmin=vmin, vmax=vmax, linewidths=0, rasterized=True)
    if traj is not None and len(traj) > 1:
        ax.plot(traj[:, 0], traj[:, 1], '-', color='0.2', lw=1.0, alpha=0.8)
    if goal is not None:
        ax.plot(*goal, marker='*', ms=16, color='magenta', mec='k', mew=0.6, zorder=6)
        ax.annotate('goal', goal, textcoords='offset points', xytext=(7, 7),
                    color='magenta', fontsize=8)
    robot_marker(ax, pose)
    ax.set_aspect('equal')
    ax.set_xlabel('map x [m]')
    ax.set_ylabel('map y [m]')
    ax.set_title(title)
    ax.grid(alpha=0.25, lw=0.4)
    return sc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--out', default=None)
    ap.add_argument('--title', default=None)
    ap.add_argument('--snapshots', type=int, default=6)
    ap.add_argument('--quiet', action='store_true')
    ap.add_argument('--gif', action='store_true',
                    help='额外输出一个动画 GIF（看地图怎么建起来/被抹开）')
    ap.add_argument('--gif-every', type=int, default=2)
    args = ap.parse_args()

    db = find_db(args.bag)
    name = args.title or bag_name(db)
    out = args.out or os.path.join(os.path.dirname(os.path.dirname(db)), 'mapview')
    os.makedirs(out, exist_ok=True)

    frames, stat, clears = load(db)
    t0 = frames[0][0]
    T = np.array([f[0] - t0 for f in frames])
    sizes = np.array([len(p) for _, p in frames])
    pick = int(np.argmax(sizes))
    tp = pose_at(stat, frames[pick][0])
    st = status_at(stat, frames[pick][0])
    P = frames[pick][1]
    gmask, zg, gfrac = split_ground(P)
    traj = np.array([[pose_at(stat, t0 + t)[0], pose_at(stat, t0 + t)[1]] for t in T])
    goal = None
    if stat:
        g = stat[0][1].get('goal')
        if g:
            goal = (float(g[0]), float(g[1]))

    if not args.quiet:
        print(f'{name}: {len(frames)} 帧 ssmap / {len(stat)} 帧 status / '
              f'{len(clears)} 次清图 / {T[-1]:.1f}s')
        print(f'  取地图最大帧 t={T[pick]:.1f}s：{len(P)} 格，地面 z≈{zg:+.2f} m，'
              f'地面带占 {gfrac:.0%}')

    # ---- ① 高程俯视 + 3D
    fig = plt.figure(figsize=(15.5, 6.8))
    ax1 = fig.add_subplot(1, 2, 1)
    sc = draw_top(ax1, P, tp, traj, goal,
                  f'local-map 俯视（t={T[pick]:.1f}s，{len(P)} 格）')
    if sc is not None:
        fig.colorbar(sc, ax=ax1, shrink=0.8, label='z 高程 [m]')
    ax2 = fig.add_subplot(1, 2, 2, projection='3d')
    step = max(1, len(P) // 9000)
    Q = P[::step]
    ax2.scatter(Q[:, 0], Q[:, 1], Q[:, 2], c=Q[:, 2], cmap='turbo', s=1.0,
                vmin=np.percentile(P[:, 2], 3), vmax=np.percentile(P[:, 2], 97),
                linewidths=0)
    ax2.scatter([tp[0]], [tp[1]], [0], marker='o', color='lime', s=40, edgecolors='k')
    if goal:
        ax2.scatter([goal[0]], [goal[1]], [0], marker='*', color='magenta', s=120,
                    edgecolors='k')
    ax2.set_xlabel('x [m]', labelpad=0)
    ax2.set_ylabel('y [m]', labelpad=0)
    ax2.set_zlabel('z [m]', labelpad=0)
    ax2.set_title('3D 透视（2.5D 高程面；注意地面薄片与上方结构）')
    ax2.tick_params(labelsize=7)
    fig.suptitle(f'{name}   state={st.get("state")}  dist={st.get("dist")}  '
                 f'valid_cells={st.get("valid_cells")}  '
                 f'cand={sum(st.get("candidates") or [])}/24', fontsize=11)
    p1 = os.path.join(out, f'{name}_topmap.png')
    fig.savefig(p1, dpi=115, bbox_inches='tight')
    plt.close(fig)
    print('  ->', p1)

    # ---- ② 地面 / 结构 拆分
    fig, (axa, axb) = plt.subplots(1, 2, figsize=(13.2, 6.4))
    axa.scatter(P[gmask][:, 0], P[gmask][:, 1], c='0.55', s=1.4, label='地面带',
                rasterized=True)
    axa.scatter(P[~gmask][:, 0], P[~gmask][:, 1], c='tab:red', s=2.2,
                label=f'结构/高处 ({1 - gfrac:.0%})', rasterized=True)
    robot_marker(axa, tp)
    if goal:
        axa.plot(*goal, marker='*', ms=15, color='magenta', mec='k', zorder=6)
    axa.set_aspect('equal')
    axa.legend(fontsize=9, markerscale=6)
    axa.set_title(f'地图构成：地面 {gfrac:.0%}（灰） vs 结构（红）')
    axa.set_xlabel('map x [m]')
    axa.set_ylabel('map y [m]')
    axa.grid(alpha=0.25, lw=0.4)

    Gp = P[gmask]
    if len(Gp):
        sc = draw_top(axb, Gp, tp, traj, goal,
                      f'只画地面带（{len(Gp)} 点）—— 应是一张连续薄片')
        if sc is not None:
            fig.colorbar(sc, ax=axb, shrink=0.8, label='z [m]')
    p2 = os.path.join(out, f'{name}_split.png')
    fig.tight_layout()
    fig.savefig(p2, dpi=115, bbox_inches='tight')
    plt.close(fig)
    print('  ->', p2)

    # ---- ③ 六联诊断
    fig = plt.figure(figsize=(15.5, 8.6))

    ax = fig.add_subplot(2, 3, 1)
    da = neighbour_dz(P)
    dg = neighbour_dz(Gp)
    for d, lab, col in ((da, '全部点（含结构→不可信）', '0.6'),
                        (dg, '地面带（可信）', 'tab:red')):
        if not d:
            continue
        rs = [v[1] for v in d.values()]
        ms = [v[0] for v in d.values()]
        ax.plot(rs, ms, 'o-', color=col, label=lab)
    if dg and len(dg) >= 3:
        rs = [v[1] for v in dg.values()]
        ms = [v[0] for v in dg.values()]
        sl = np.polyfit(rs, ms, 1)[0]
        ax.plot(rs, np.polyval([sl, np.polyfit(rs, ms, 1)[1]], rs), '--',
                color='tab:red', alpha=0.6,
                label=f'地面斜率 {sl:.4f} → σ≈{math.degrees(math.atan(sl / math.sqrt(2))):.2f}°')
    ax.legend(fontsize=7, loc='upper left')
    ax.set_xlabel('到机器人距离 [m]')
    ax.set_ylabel('0.30 m 邻域 |Δz| 中位 [m]')
    ax.set_title('① 高程噪声-距离（地面带才可信）')
    ax.grid(alpha=0.3)

    ax = fig.add_subplot(2, 3, 2)
    sa = a3d_cell_spans(P, tp)
    sg = a3d_cell_spans(Gp, tp) if len(Gp) > 200 else np.zeros(0)
    bins = np.arange(0, 0.85, 0.05)
    if len(sa):
        ax.hist(sa, bins=bins, color='0.7', alpha=0.85,
                label=f'含结构: 中位 {np.median(sa):.2f}, >0.45 {np.mean(sa > 0.45):.0%}')
    if len(sg):
        ax.hist(sg, bins=bins, color='tab:blue', alpha=0.8,
                label=f'仅地面: 中位 {np.median(sg):.2f}, >0.45 {np.mean(sg > 0.45):.0%}')
    ax.axvline(0.45, color='r', ls='--', lw=1)
    ax.legend(fontsize=7)
    ax.set_xlabel('A3D 格 z 极差 [m]')
    ax.set_ylabel('格数')
    ax.set_title('② 逐格 z 极差（灰=含结构，本该判障碍）')

    ax = fig.add_subplot(2, 3, 3)
    if stat:
        ts = np.array([s[0] - t0 for s in stat])
        vc = np.array([float(s[1].get('valid_cells') or 0) for s in stat])
        cd = np.array([sum(s[1].get('candidates') or []) for s in stat])
        ax.plot(ts, vc, lw=1, color='tab:blue', label='valid_cells /120')
        a2 = ax.twinx()
        a2.plot(ts, cd, lw=1, color='tab:orange', label='candidates /24')
        a2.set_ylabel('candidates', color='tab:orange')
        ax.set_ylabel('valid_cells', color='tab:blue')
        ax.legend(loc='upper left', fontsize=7)
        a2.legend(loc='upper right', fontsize=7)
    for tc in clears:
        ax.axvline(tc - t0, color='0.6', ls=':', lw=0.8)
    ax.set_xlabel('t [s]（灰虚线=清图）')
    ax.set_title('③ 可用方向随时间')

    ax = fig.add_subplot(2, 3, 4)
    ax.plot(T, sizes, lw=1.2)
    for tc in clears:
        ax.axvline(tc - t0, color='0.6', ls=':', lw=0.8)
    ax.set_xlabel('t [s]')
    ax.set_ylabel('地图格数')
    ax.set_title('④ local-map 规模')
    ax.grid(alpha=0.3)

    ax = fig.add_subplot(2, 3, 5)
    ax.plot(traj[:, 0], traj[:, 1], '-', color='tab:green', lw=1.2)
    ax.plot(traj[0, 0], traj[0, 1], 'o', color='k', ms=5, label='起点')
    ax.plot(traj[-1, 0], traj[-1, 1], 's', color='r', ms=5, label='终点')
    if goal:
        ax.plot(*goal, marker='*', ms=14, color='magenta', label='goal')
    ax.set_aspect('equal')
    ax.legend(fontsize=7)
    ax.grid(alpha=0.3)
    ax.set_title('⑤ 轨迹（/odom → map 系）')

    ax = fig.add_subplot(2, 3, 6, projection='polar')
    h = st.get('h') or []
    cand = st.get('candidates') or []
    if h:
        ang = np.arange(len(h)) * 2 * math.pi / len(h)
        ax.bar(ang, h, width=2 * math.pi / len(h) * 0.85,
               color=['tab:green' if (i < len(cand) and cand[i]) else 'tab:gray'
                      for i in range(len(h))], alpha=0.9)
        if st.get('goal_bearing') is not None:
            ax.plot([float(st['goal_bearing'])] * 2, [0, 1], 'm--', lw=1.2)
        bp = st.get('best_path')
        if bp is not None and int(bp) >= 0:
            b = int(bp)
            ax.plot([ang[b]] * 2, [0, 1], 'r-', lw=2, label='best_path')
            ax.legend(fontsize=7, loc='lower right')
    ax.set_title('⑥ 24 扇区 h（绿=候选，灰=不可用）', fontsize=10)
    ax.set_ylim(0, 1.05)

    fig.suptitle(f'{name}  诊断总览（t={T[pick]:.1f}s 那一帧）', fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.96])
    p3 = os.path.join(out, f'{name}_overview.png')
    fig.savefig(p3, dpi=115, bbox_inches='tight')
    plt.close(fig)
    print('  ->', p3)

    # ---- ④ 时间胶片
    idxs = np.linspace(0, len(frames) - 1, args.snapshots).astype(int)
    cols, rows = 3, int(math.ceil(len(idxs) / 3))
    fig, axes = plt.subplots(rows, cols, figsize=(5.2 * cols, 4.8 * rows))
    axes = np.atleast_1d(axes).ravel()
    allz = np.concatenate([frames[i][1][:, 2] for i in idxs if len(frames[i][1])])
    vmin, vmax = np.percentile(allz, [3, 97])
    for k, i in enumerate(idxs):
        draw_top(axes[k], frames[i][1], pose_at(stat, frames[i][0]), None, goal,
                 f't={T[i]:.1f}s  {len(frames[i][1])} 格', vmin=vmin, vmax=vmax)
        if any(abs(tc - frames[i][0]) < 2.0 for tc in clears):
            axes[k].set_facecolor('#fff3e0')
    for k in range(len(idxs), len(axes)):
        axes[k].axis('off')
    fig.suptitle(f'{name}  local-map 时间胶片（同一色标，橙底=刚清过图）', fontsize=12)
    fig.tight_layout(rect=[0, 0, 1, 0.95])
    p4 = os.path.join(out, f'{name}_strip.png')
    fig.savefig(p4, dpi=100, bbox_inches='tight')
    plt.close(fig)
    print('  ->', p4)

    # ---- 动画 GIF
    if args.gif:
        from PIL import Image
        import io
        step = max(1, args.gif_every)
        idxs = list(range(0, len(frames), step))
        figs = []
        allz = np.concatenate([frames[i][1][:, 2] for i in idxs if len(frames[i][1])])
        vmin, vmax = np.percentile(allz, [3, 97])
        for i in idxs:
            f = plt.figure(figsize=(5.6, 5.2))
            a = f.add_subplot(111)
            draw_top(a, frames[i][1], pose_at(stat, frames[i][0]), None, goal,
                     f'{name}  t={T[i]:.1f}s  {len(frames[i][1])} 格',
                     vmin=vmin, vmax=vmax)
            if any(abs(tc - frames[i][0]) < 1.0 for tc in clears):
                a.set_facecolor('#fff3e0')
            sti = status_at(stat, frames[i][0])
            a.text(0.01, 0.01, f'state={sti.get("state")}  '
                   f'valid_cells={sti.get("valid_cells")}  '
                   f'cand={sum(sti.get("candidates") or [])}/24',
                   transform=a.transAxes, fontsize=7, color='0.3')
            buf = io.BytesIO()
            f.savefig(buf, format='png', dpi=90, bbox_inches='tight')
            plt.close(f)
            buf.seek(0)
            figs.append(Image.open(buf).convert('P', palette=Image.ADAPTIVE))
        if figs:
            p5 = os.path.join(out, f'{name}_anim.gif')
            figs[0].save(p5, save_all=True, append_images=figs[1:],
                         duration=int(1000 * 0.2 * step), loop=0, optimize=True)
            print('  ->', p5)

    # ---- 关键数字
    print(f'  关键数字（t={T[pick]:.1f}s，地面带 {gfrac:.0%}）')
    for d, lab in ((dg, '地面带'), (da, '全部点')):
        if not d:
            continue
        txt = '  '.join(f'{k}m:{v[0]:.3f}' for k, v in sorted(d.items(), key=lambda x: x[1][1]))
        print(f'    |Δz| ({lab}) {txt}')
    if len(sg):
        print(f'    A3D 格 z 极差：仅地面 中位 {np.median(sg):.3f} m / >0.45 {np.mean(sg > 0.45):.0%}'
              f'；含结构 中位 {np.median(sa):.3f} m / >0.45 {np.mean(sa > 0.45):.0%}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
