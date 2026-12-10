#!/usr/bin/env python3
"""离线评测 ENU EKF 的 GNSS 配置：同一段 bag、同一份车体增量，只换滤波器参数。

为什么要它
----------
2026-12-09 户外 bag 里出现「GNSS 只进前几次修正，后面全被卡方门拒掉」：
``sigma_trans=0.02`` 让 P 只有 ±2 cm，航向误差攒出来的 0.3 m 偏差被当离群点，
位姿退化成纯航位推算 —— PC 上看就是「里程计尺度不对」。

2026-12-10 起主路径换成 **增量（位移）观测**：绝对位置观测会把 GNSS 的共模
偏置整块搬进位姿（静止 20–55 s 均值就能漂 0.2–0.5 m，坏的时候 1–4 m），而
位移观测只比两个窗口均值之差，偏置相消。这个脚本就是拿录好的数据把
「绝对 0.2 Hz」和「增量 0.05 Hz」放在同一段轨迹上比。

用法::

    python3 eval_enu_kf.py <bag目录>               # 全部配置对比
    python3 eval_enu_kf.py <bag目录> --csv out.csv # 逐秒绝对误差导出

指标
----
* ``绝对``    ：每秒取最近的 GNSS fix 当参考的 |误差| RMS / p95 / max
  —— 和 2026-12-09 那版报告的数字可直接比。
* ``增量``    ：固定 20 s 网格上 |(滤波器位移) − (GNSS 窗口均值位移)|
  —— 这条才是长程导航真正在乎的：轨迹跟着 GNSS 的位移走了多少。
  绝对位置误差里含有 GNSS 自己的偏置，增量误差里没有。
* ``跳变``    ：每次修正让位姿瞬移的量（max / 中位），越小越平滑。
"""
from __future__ import annotations

import argparse
import math
import os
import sqlite3
import sys

import numpy as np

from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix

# 用**仓库里这份** enu_kf，而不是 PYTHONPATH 里可能过期的 install 副本
# （env_ros.sh 里还挂着 V2 workspace 的 a3d_nav，会先被找到）。
_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, '..', '..', 'src', 'a3d_nav')
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
for _k in [k for k in list(sys.modules) if k == 'a3d_nav' or k.startswith('a3d_nav.')]:
    del sys.modules[_k]
from a3d_nav.enu_kf import (EnuEkf, EnuEkfParams,  # noqa: E402
                            estimate_frame_psi, windowed_gnss)


# --------------------------------------------------------------------- 读包
def find_db(bag_dir: str) -> str:
    d = os.path.join(bag_dir, 'bag') if os.path.isdir(
        os.path.join(bag_dir, 'bag')) else bag_dir
    for name in sorted(os.listdir(d)):
        if name.endswith('.db3'):
            return os.path.join(d, name)
    raise SystemExit(f'{bag_dir} 里没有 .db3')


def stamp_of(msg) -> float:
    h = msg.header.stamp
    return float(h.sec) + float(h.nanosec) * 1e-9


def read_bag(bag_dir: str):
    """返回 (odom, fixes)：odom=[(stamp,x,y,yaw)]，fixes=[(stamp,lat,lon,sig)]"""
    db = find_db(bag_dir)
    con = sqlite3.connect(db)
    topics = {name: tid for tid, name in
              con.execute('select id, name from topics').fetchall()}
    odom, fixes = [], []

    if '/a3d/body_odom' in topics:
        q = ('select data from messages where topic_id=? order by timestamp')
        for (blob,) in con.execute(q, (topics['/a3d/body_odom'],)):
            try:
                m = deserialize_message(blob, Odometry)
            except Exception:                        # noqa: BLE001
                continue
            p, o = m.pose.pose.position, m.pose.pose.orientation
            yaw = math.atan2(2.0 * (o.w * o.z + o.x * o.y),
                             1.0 - 2.0 * (o.y * o.y + o.z * o.z))
            odom.append((stamp_of(m), float(p.x), float(p.y), yaw))

    if '/gnss/fix' in topics:
        q = ('select data from messages where topic_id=? order by timestamp')
        for (blob,) in con.execute(q, (topics['/gnss/fix'],)):
            try:
                m = deserialize_message(blob, NavSatFix)
            except Exception:                        # noqa: BLE001
                continue
            if not (math.isfinite(m.latitude) and math.isfinite(m.longitude)):
                continue
            if int(m.status.status) < 0:
                continue
            cov = m.position_covariance
            xx = float(cov[0]) if len(cov) > 0 else 0.0
            yy = float(cov[4]) if len(cov) > 4 else 0.0
            sig = 1.5
            vals = [v for v in (xx, yy) if math.isfinite(v) and v > 0.0]
            if vals:
                sig = max(0.30, min(10.0, math.sqrt(max(vals))))
            fixes.append((stamp_of(m), float(m.latitude), float(m.longitude), sig))
    con.close()
    return odom, fixes


# --------------------------------------------------------------- 仿真一次
CONFIGS = {
    # 2026-12-09 之前（1 Hz 中值、无重锚），留作对照
    'abs 1Hz 中值 (旧)': dict(
        mode='abs', update_hz=1.0, window_s=10.0, agg='median',
        min_fixes=5, max_age=0.5,
        sigma_trans=0.02, sigma_trans_rel=0.01, sigma_yaw_deg=0.02,
        enable_scale=False, inflate=1.0, reanchor_streak=0),
    # 13.x 那版（绝对位置、0.2 Hz、5 s 均值、重锚）
    'abs 0.2Hz 5s (13.x)': dict(
        mode='abs', update_hz=0.2, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0,
        sigma_trans=0.05, sigma_trans_rel=0.05, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    # 同上，过程噪声按打滑实测回正（0.10 m + 20% 行程）
    'abs 0.2Hz + Q↑': dict(
        mode='abs', update_hz=0.2, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0,
        sigma_trans=0.10, sigma_trans_rel=0.20, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    # 14.x 本版：增量（位移）观测，0.05 Hz
    'delta 0.05Hz (本版)': dict(
        mode='delta', update_hz=0.05, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0, delta_sigma=0.30, abs_gain=0.05,
        sigma_trans=0.10, sigma_trans_rel=0.20, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    'delta 0.1Hz': dict(
        mode='delta', update_hz=0.1, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0, delta_sigma=0.30, abs_gain=0.05,
        sigma_trans=0.10, sigma_trans_rel=0.20, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    'delta 0.2Hz': dict(
        mode='delta', update_hz=0.2, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0, delta_sigma=0.30, abs_gain=0.05,
        sigma_trans=0.10, sigma_trans_rel=0.20, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    # 参考下界：完全不用 GNSS
    '仅航位推算 (下界)': dict(
        mode='none', update_hz=0.0, window_s=5.0, agg='mean',
        min_fixes=3, max_age=2.0,
        sigma_trans=0.10, sigma_trans_rel=0.20, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=1.0, reanchor_streak=0),
}


def fit_psi0(odom, geo, seg=20.0, min_sigma=0.60):
    """标定 odom → ENU 的帧旋转 ``initial_psi``（现场标定那一步的离线版）。

    做法：取所有 20 s 位移对（odom 位移, GNSS 窗口均值位移），求把前者转到后者
    的角度。**这一步不能省**：增量观测把「帧旋转错」直接看成「位移错」，
    10 m 基线上 10° 错就是 1.7 m 假位移；绝对观测则被 5 s 一次的钉死掩盖了。
    """
    ts = [o[0] for o in odom]
    pairs = []
    t = ts[0] + 6.0
    while t < ts[-1] - seg:
        ga = windowed_gnss(geo, t, 5.0, 'mean', 3, 2.0, min_sigma)
        gb = windowed_gnss(geo, t + seg, 5.0, 'mean', 3, 2.0, min_sigma)
        if ga is not None and gb is not None:
            ia = max(0, min(np.searchsorted(ts, t), len(ts) - 1))
            ib = max(0, min(np.searchsorted(ts, t + seg), len(ts) - 1))
            do = np.array([odom[ib][1] - odom[ia][1],
                           odom[ib][2] - odom[ia][2]])
            dg = np.array([gb[1] - ga[1], gb[2] - ga[2]])
            if np.linalg.norm(do) > 1.0:
                pairs.append((do, dg))
        t += 2.0
    if not pairs:
        return 0.0
    c = sum(float(np.cross(a, b)) for a, b in pairs)
    d = sum(float(np.dot(a, b)) for a, b in pairs)
    return math.atan2(c, d)


def run(odom, fixes, cfg, rate_hz=10.0, gate_chi2=13.8, min_sigma=0.60,
        psi0=0.0, verbose=False):
    """按 10 Hz 喂增量（= 节点里 /livox/lidar 的触发频率），返回统计字典。"""
    if not odom or not fixes:
        raise SystemExit('bag 里缺 /a3d/body_odom 或 /gnss/fix')
    t0, t1 = odom[0][0], odom[-1][0]
    mode = cfg.get('mode', 'abs')

    # ENU 原点：窗口里前 min_fixes 个 fix 的中值（和节点一致）
    n_org = max(1, int(cfg.get('min_fixes', 3)))
    lat0 = float(np.median([f[1] for f in fixes[:n_org]]))
    lon0 = float(np.median([f[2] for f in fixes[:n_org]]))
    kx, ky = 111320.0 * math.cos(math.radians(lat0)), 110540.0

    geo = [(f[0], (f[2] - lon0) * kx, (f[1] - lat0) * ky, f[3]) for f in fixes]

    ekf = EnuEkf(EnuEkfParams(
        enable_scale=cfg['enable_scale'],
        sigma_scale=cfg.get('sigma_scale', 0.004),
        sigma_trans=cfg['sigma_trans'],
        sigma_trans_rel=cfg['sigma_trans_rel'],
        sigma_yaw_deg=cfg['sigma_yaw_deg'],
        gate_chi2=gate_chi2,
        min_sigma_gnss=min_sigma,
        delta_sigma=cfg.get('delta_sigma', 0.30),
    ))
    pred_hist = []
    errors, times = [], []
    traj = []                                  # [(t, e, n)] 每 tick
    jumps = []                                 # 每次修正造成的位姿瞬移
    accepts = rejects = updates = 0
    last_upd = -1.0
    i_odom = 0
    last_pose = None
    dt = 1.0 / rate_hz
    t = t0
    anchor = None                              # delta 模式的锚点
    psi_ref = None                             # psi 自动标定的起点
    psi_est = []
    psi_done = not cfg.get('psi_auto', False)

    def window(tc):
        return windowed_gnss(geo, tc, cfg['window_s'], cfg['agg'],
                             cfg['min_fixes'], cfg['max_age'], min_sigma)

    while t <= t1:
        # 取 <= t 的最后一帧车体位姿（和节点里"用最近一次 /odom 位姿"一致）
        while i_odom + 1 < len(odom) and odom[i_odom + 1][0] <= t:
            i_odom += 1
        pose = odom[i_odom]

        if not ekf.initialized:
            g = window(t)
            if g is not None:
                cen, e, n, sig, _nf = g
                ekf.initialize(e, n, psi0)
                ekf.set_abs_var(sig ** 2)
                if mode == 'delta':
                    ekf.reset_anchor_cov(sig ** 2)
                    anchor = (cen, e, n, float(ekf.x[0]), float(ekf.x[1]))
                    psi_ref = (pose[1], pose[2], pose[3], e, n)
                    psi_est = []
                pred_hist = [(t, g[1], g[2])]
                last_pose = (t, pose)
        else:
            if last_pose is not None:
                ddt = t - last_pose[0]
                if 0.0 < ddt <= 1.0:
                    dx = pose[1] - last_pose[1][1]
                    dy = pose[2] - last_pose[1][2]
                    dps = math.atan2(math.sin(pose[3] - last_pose[1][3]),
                                     math.cos(pose[3] - last_pose[1][3]))
                    ekf.predict(dx, dy, dps, ddt)
            last_pose = (t, pose)
            pred_hist.append((t, float(ekf.x[0]), float(ekf.x[1])))
            if len(pred_hist) > 400:
                del pred_hist[:-400]

            if mode != 'none' and cfg['update_hz'] > 0.0:
                due = last_upd < 0.0 or (t - last_upd) >= 1.0 / cfg['update_hz']
                if due:
                    g = window(t)
                    if g is not None:
                        cen, e, n, sig, _nf = g
                        last_upd = t
                        ref = min(pred_hist, key=lambda it: abs(it[0] - cen))
                        x0 = ekf.x[:2].copy()
                        if mode == 'abs':
                            d2, ok = ekf.update_gnss(
                                e, n, sig,
                                allow_yaw=bool(cfg.get('allow_yaw', False)),
                                ref_e=ref[1], ref_n=ref[2])
                            updates += 1
                        else:
                            if not psi_done and psi_ref is not None:
                                # 与节点 source_v15._try_psi_auto 同一套逻辑：
                                # 标定游标（不是位置锚点）+ 直线 + 样本中值
                                cur = last_pose[1]
                                d_o = (cur[1] - psi_ref[0], cur[2] - psi_ref[1])
                                d_g = (e - psi_ref[3], n - psi_ref[4])
                                n_o = math.hypot(*d_o)
                                n_g = math.hypot(*d_g)
                                dyaw = abs(math.atan2(
                                    math.sin(cur[3] - psi_ref[2]),
                                    math.cos(cur[3] - psi_ref[2])))
                                md = cfg.get('psi_auto_min_dist', 2.0)
                                ok_base = (n_o >= md
                                           and dyaw <= math.radians(20.0)
                                           and n_g >= 1.0 and n_g >= 0.4 * n_o)
                                if ok_base:
                                    est = estimate_frame_psi(d_o, d_g,
                                                             min_dist=md)
                                    if est is not None:
                                        psi_est.append(est)
                                        psi_ref = (cur[1], cur[2], cur[3],
                                                   e, n)
                                elif n_o > 3.0 * md or dyaw > math.radians(60.0):
                                    psi_ref = (cur[1], cur[2], cur[3], e, n)
                                if (len(psi_est) < 3
                                        and not (psi_est and n_o >= 3.0 * md)):
                                    continue
                                ekf.set_psi(float(np.median(psi_est)),
                                            math.radians(5.0) ** 2)
                                ekf.reanchor(e, n)
                                ekf.set_abs_var(sig ** 2)
                                ekf.reset_anchor_cov(cfg['delta_sigma'] ** 2)
                                psi_done = True
                                anchor = (cen, e, n, float(ekf.x[0]),
                                          float(ekf.x[1]))
                                psi_ref = (cur[1], cur[2], cur[3], e, n)
                                x0 = ekf.x[:2].copy()
                            if anchor is None:
                                anchor = (cen, e, n, ref[1], ref[2])
                                ekf.reset_anchor_cov(cfg['delta_sigma'] ** 2)
                                continue
                            a_t, a_ge, a_gn, a_pe, a_pn = anchor
                            span = cen - a_t
                            if span <= 0.05:
                                continue
                            d2, ok = ekf.update_gnss_delta(
                                e - a_ge, n - a_gn, cfg['delta_sigma'],
                                a_pe, a_pn, ref[1], ref[2],
                                allow_yaw=bool(cfg.get('allow_yaw', False)))
                            updates += 1
                            if ok and cfg.get('abs_gain', 0.0) > 0.0:
                                ekf.shift_position(
                                    cfg['abs_gain'] * (e - ref[1]),
                                    cfg['abs_gain'] * (n - ref[2]))
                            shift = ekf.x[:2] - x0
                            if ok:
                                anchor = (cen, e, n,
                                          ref[1] + shift[0], ref[2] + shift[1])
                        if ok:
                            accepts += 1
                            jumps.append(float(np.hypot(*(ekf.x[:2] - x0))))
                        else:
                            rejects += 1
                            if cfg['inflate'] > 1.0:
                                ekf.inflate_position(cfg['inflate'])
                            if (cfg['reanchor_streak'] > 0
                                    and ekf.reject_streak
                                    >= cfg['reanchor_streak']):
                                near = min(geo, key=lambda it: abs(it[0] - t))
                                ekf.reanchor(near[1], near[2])
                                if mode == 'delta':
                                    ekf.reset_anchor_cov(min_sigma ** 2)
                                    anchor = (near[0], near[1], near[2],
                                              float(ekf.x[0]), float(ekf.x[1]))

        if ekf.initialized:
            traj.append((t, float(ekf.x[0]), float(ekf.x[1])))
            near = min(geo, key=lambda it: abs(it[0] - t))
            if abs(near[0] - t) <= 0.6:
                errors.append(math.hypot(ekf.x[0] - near[1], ekf.x[1] - near[2]))
                times.append(t - t0)
        dt = 1.0 / rate_hz
        t += dt

    err = np.asarray(errors, dtype=float)
    # ---- 段增量误差（固定 20 s 网格，与各配置的修正频率无关）--------------
    seg = 20.0
    seg_err, seg_true = [], []
    tr = traj
    if len(tr) > 2:
        tt = np.arange(tr[0][0] + 2.5, tr[-1][0] - seg, 1.0)
        for ta in tt:
            ia = min(range(len(tr)), key=lambda k: abs(tr[k][0] - ta))
            ib = min(range(len(tr)), key=lambda k: abs(tr[k][0] - (ta + seg)))
            if abs(tr[ia][0] - ta) > 0.2 or abs(tr[ib][0] - (ta + seg)) > 0.2:
                continue
            ga, gb = window(ta), window(ta + seg)
            if ga is None or gb is None:
                continue
            d_est = np.array([tr[ib][1] - tr[ia][1], tr[ib][2] - tr[ia][2]])
            d_gnss = np.array([gb[1] - ga[1], gb[2] - ga[2]])
            if np.linalg.norm(d_gnss) < 1.0:      # 没走路就不算（尺度不可观测）
                continue
            seg_err.append(float(np.linalg.norm(d_est - d_gnss)))
            seg_true.append(float(np.linalg.norm(d_gnss)))
    se = np.asarray(seg_err, dtype=float)
    jm = np.asarray(jumps, dtype=float)
    return {
        'cfg': cfg, 'n': int(err.size),
        'rms': float(np.sqrt((err ** 2).mean())) if err.size else float('nan'),
        'p95': float(np.percentile(err, 95)) if err.size else float('nan'),
        'max': float(err.max()) if err.size else float('nan'),
        'seg_rms': float(np.sqrt((se ** 2).mean())) if se.size else float('nan'),
        'seg_p95': float(np.percentile(se, 95)) if se.size else float('nan'),
        'seg_n': int(se.size),
        'jump_max': float(jm.max()) if jm.size else float('nan'),
        'jump_med': float(np.median(jm)) if jm.size else float('nan'),
        'updates': updates, 'accepts': accepts, 'rejects': rejects,
        'scale': ekf.odom_scale, 'scale_sigma': ekf.scale_sigma,
        'psi_deg': math.degrees(ekf.psi),
        'times': times, 'errors': err.tolist(),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description='离线评测 ENU EKF 的 GNSS 配置')
    ap.add_argument('bag')
    ap.add_argument('--csv', default='')
    ap.add_argument('--only', default='', help='只跑名字里含该子串的配置')
    ap.add_argument('--psi', type=float, default=None,
                    help='[deg] 指定 initial_psi；默认由 20 s 位移对自动标定')
    a = ap.parse_args()

    odom, fixes = read_bag(a.bag)
    dur = (odom[-1][0] - odom[0][0]) if odom else 0.0
    print(f'bag = {a.bag}')
    print(f'  /a3d/body_odom {len(odom)} 帧 / /gnss/fix {len(fixes)} 帧 / {dur:.0f} s')
    lat0 = float(np.median([f[1] for f in fixes[:3]])) if fixes else 0.0
    lon0 = float(np.median([f[2] for f in fixes[:3]])) if fixes else 0.0
    kx, ky = 111320.0 * math.cos(math.radians(lat0)), 110540.0
    geo = [(f[0], (f[2] - lon0) * kx, (f[1] - lat0) * ky, f[3]) for f in fixes]
    psi0 = math.radians(a.psi) if a.psi is not None else fit_psi0(odom, geo)
    print(f'  initial_psi = {math.degrees(psi0):+.1f}° '
          f'({"给定" if a.psi is not None else "由 20 s 位移对自动标定"})')
    print(f'  {"配置":30s} {"绝对RMS":>7s} {"p95":>6s} | '
          f'{"段增量RMS":>8s} {"p95":>6s} | {"跳变max":>7s} {"中位":>5s} | 修正')
    res = {}
    for name, cfg in CONFIGS.items():
        if a.only and a.only not in name:
            continue
        r = run(odom, fixes, cfg, psi0=psi0)
        res[name] = r
        print(f'  {name:30s} {r["rms"]:7.2f} {r["p95"]:6.2f} | '
              f'{r["seg_rms"]:8.2f} {r["seg_p95"]:6.2f} | '
              f'{r["jump_max"]:7.2f} {r["jump_med"]:5.2f} | '
              f'{r["updates"]}({r["accepts"]}/{r["rejects"]})')
    if a.csv and res:
        import csv
        with open(a.csv, 'w', newline='') as fh:
            w = csv.writer(fh)
            w.writerow(['t'] + list(res.keys()))
            base = res[list(res)[0]]
            for i, t in enumerate(base['times']):
                w.writerow([f'{t:.1f}'] + [res[k]['errors'][i] for k in res])
        print(f'  逐秒误差 → {a.csv}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
