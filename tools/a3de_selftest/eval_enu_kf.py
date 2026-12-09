#!/usr/bin/env python3
"""离线评测 ENU EKF 的 GNSS 配置：同一段 bag、同一份车体增量，只换滤波器参数。

为什么要它
----------
2026-12-09 户外 bag 里出现「GNSS 只进前几次修正，后面全被卡方门拒掉」：
``sigma_trans=0.02`` 让 P 只有 ±2 cm，航向误差攒出来的 0.3 m 偏差被当离群点，
位姿退化成纯航位推算 —— PC 上看就是「里程计尺度不对」。
改了四件事之后必须先用录好的数据验一遍，再上车：

1. 修正频率 1 Hz → **0.2 Hz**，观测值取最近 **5 s** 所有 fix 的均值；
2. 均值观测滞后约 2.5 s，新息对着「那一刻的预测位置」算（``ref_e/ref_n``）；
3. 过程噪声改为 5 cm + 5% 行程（原 2 cm + 1% 过于自信）；
4. 连续被拒 → 放大位置方差，拒满 N 次 → 以最新 GNSS 重锚；
5. 可选：里程计尺度做成状态（``ekf_scale_enabled``），由 GNSS 观测。

用法::

    python3 eval_enu_kf.py <bag目录/bag>            # 新旧对比
    python3 eval_enu_kf.py <bag目录> --csv out.csv  # 逐秒误差导出

指标：每一秒取与该时刻最近的 GNSS fix 当参考，算位置误差的 RMS / p95 / max，
外加「修正次数 / 接受 / 拒绝 / 尺度估计 / psi」。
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
from a3d_nav.enu_kf import EnuEkf, EnuEkfParams, windowed_gnss  # noqa: E402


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
    '旧 (1 Hz 中值/无重锚)': dict(
        update_hz=1.0, window_s=10.0, agg='median', min_fixes=5, max_age=0.5,
        sigma_trans=0.02, sigma_trans_rel=0.01, sigma_yaw_deg=0.02,
        enable_scale=False, inflate=1.0, reanchor_streak=0),
    '新 (默认: 0.2Hz/5s均值/重锚)': dict(
        update_hz=0.2, window_s=5.0, agg='mean', min_fixes=3, max_age=2.0,
        sigma_trans=0.05, sigma_trans_rel=0.05, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=4.0, reanchor_streak=3),
    '新+尺度诊断 (ekf_scale_enabled)': dict(
        update_hz=0.2, window_s=5.0, agg='mean', min_fixes=3, max_age=2.0,
        sigma_trans=0.05, sigma_trans_rel=0.05, sigma_yaw_deg=0.05,
        enable_scale=True, sigma_scale=0.001,
        inflate=4.0, reanchor_streak=3),
    '仅航位推算 (参考下界)': dict(
        update_hz=0.0, window_s=5.0, agg='mean', min_fixes=3, max_age=2.0,
        sigma_trans=0.05, sigma_trans_rel=0.05, sigma_yaw_deg=0.05,
        enable_scale=False, inflate=1.0, reanchor_streak=0),
}


def run(odom, fixes, cfg, rate_hz=10.0, gate_chi2=13.8, min_sigma=0.60,
        verbose=False):
    """按 10 Hz 喂增量（= 节点里 /livox/lidar 的触发频率），返回统计字典。"""
    if not odom or not fixes:
        raise SystemExit('bag 里缺 /a3d/body_odom 或 /gnss/fix')
    t0, t1 = odom[0][0], odom[-1][0]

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
    ))
    pred_hist = []
    errors, times = [], []
    accepts = rejects = updates = 0
    last_upd = -1.0
    i_odom = 0
    last_pose = None
    dt = 1.0 / rate_hz
    t = t0
    while t <= t1:
        # 取 <= t 的最后一帧车体位姿（和节点里"用最近一次 /odom 位姿"一致）
        while i_odom + 1 < len(odom) and odom[i_odom + 1][0] <= t:
            i_odom += 1
        pose = odom[i_odom]

        if not ekf.initialized:
            g = windowed_gnss(geo, t, cfg['window_s'], cfg['agg'],
                              cfg['min_fixes'], cfg['max_age'], min_sigma)
            if g is not None:
                ekf.initialize(g[1], g[2], 0.0)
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

            if cfg['update_hz'] > 0.0:
                due = last_upd < 0.0 or (t - last_upd) >= 1.0 / cfg['update_hz']
                if due:
                    g = windowed_gnss(geo, t, cfg['window_s'], cfg['agg'],
                                      cfg['min_fixes'], cfg['max_age'], min_sigma)
                    if g is not None:
                        cen, e, n, sig, _nf = g
                        ref = min(pred_hist, key=lambda it: abs(it[0] - cen))
                        d2, ok = ekf.update_gnss(
                            e, n, sig,
                            allow_yaw=bool(cfg.get('allow_yaw', False)),
                                                 ref_e=ref[1], ref_n=ref[2])
                        updates += 1
                        last_upd = t
                        if ok:
                            accepts += 1
                        else:
                            rejects += 1
                            if cfg['inflate'] > 1.0:
                                ekf.inflate_position(cfg['inflate'])
                            if (cfg['reanchor_streak'] > 0
                                    and ekf.reject_streak >= cfg['reanchor_streak']):
                                latest = geo[-1]
                                near = min(geo, key=lambda it: abs(it[0] - t))
                                ekf.reanchor(near[1], near[2])

        if ekf.initialized:
            near = min(geo, key=lambda it: abs(it[0] - t))
            if abs(near[0] - t) <= 0.6:
                errors.append(math.hypot(ekf.x[0] - near[1], ekf.x[1] - near[2]))
                times.append(t - t0)
        t += dt

    err = np.asarray(errors, dtype=float)
    return {
        'cfg': cfg, 'n': int(err.size),
        'rms': float(np.sqrt((err ** 2).mean())) if err.size else float('nan'),
        'p95': float(np.percentile(err, 95)) if err.size else float('nan'),
        'max': float(err.max()) if err.size else float('nan'),
        'updates': updates, 'accepts': accepts, 'rejects': rejects,
        'scale': ekf.odom_scale, 'scale_sigma': ekf.scale_sigma,
        'psi_deg': math.degrees(ekf.psi),
        'times': times, 'errors': err.tolist(),
    }


def main() -> int:
    ap = argparse.ArgumentParser(description='离线评测 ENU EKF 的 GNSS 配置')
    ap.add_argument('bag')
    ap.add_argument('--csv', default='')
    a = ap.parse_args()

    odom, fixes = read_bag(a.bag)
    dur = (odom[-1][0] - odom[0][0]) if odom else 0.0
    print(f'bag = {a.bag}')
    print(f'  /a3d/body_odom {len(odom)} 帧 / /gnss/fix {len(fixes)} 帧 / {dur:.0f} s')
    res = {}
    for name, cfg in CONFIGS.items():
        r = run(odom, fixes, cfg)
        res[name] = r
        print(f'  {name:26s} 误差 RMS={r["rms"]:.2f} m  p95={r["p95"]:.2f} '
              f'max={r["max"]:.2f} | 修正 {r["updates"]} 次 '
              f'(接受 {r["accepts"]}/拒绝 {r["rejects"]}) '
              f'scale={r["scale"]:.3f}±{r["scale_sigma"]:.3f} '
              f'psi={r["psi_deg"]:+.1f}°')
    if a.csv:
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
