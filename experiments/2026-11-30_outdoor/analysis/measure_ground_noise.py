"""只测"地面薄片"的高程噪声（把墙/树等结构排除掉），按距离分档。

为什么必须这样测：地图的 z 直方图主峰在 ≈0（地面），但还有大量 +4…+24 m 的
结构点（墙/树/建筑）。不筛地面的话，"邻域 |Δz|" 量到的几乎全是结构边界，
和水平化误差无关（2026-11-30 晚发现，并据此推翻了之前 2.4–2.6° 的结论）。
"""
import json
import math
import sqlite3
import sys

import numpy as np
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String


def c2xyz(m):
    off = {f.name: f.offset for f in m.fields}
    n = m.width * m.height
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8)
    out = np.empty((n, 3), np.float32)
    for i, ax in enumerate(('x', 'y', 'z')):
        out[:, i] = np.ndarray((n,), dtype='<f4', buffer=buf,
                               offset=off[ax], strides=(m.point_step,))
    return out


def load(db):
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    names = {t: n for t, n in con.execute('select id,name from topics')}

    def f(t):
        ids = [k for k, n in names.items() if n == t]
        if not ids:
            return []
        return con.execute('select timestamp,data from messages where topic_id=? '
                           'order by timestamp', (ids[0],)).fetchall()

    ss, st = f('/a3d/ssmap'), f('/a3d/status')
    con.close()
    F = [(ts / 1e9, c2xyz(ser.deserialize_message(bytes(d), PointCloud2)))
         for ts, d in ss]
    S = [(ts / 1e9, json.loads(ser.deserialize_message(bytes(d), String).data))
         for ts, d in st]
    return F, S


def ground_datum(z):
    """地面 z：3 cm 直方图里"低 60% 分位以下"最高的那个峰（地面是最大的面）。"""
    lo = float(np.percentile(z, 1))
    hi = float(np.percentile(z, 99))
    if hi <= lo:
        return float(np.median(z))
    hist, edges = np.histogram(z, bins=np.arange(lo, hi + 0.03, 0.03))
    limit = float(np.percentile(z, 60))
    idx = [i for i in range(len(hist)) if edges[i] <= limit]
    if not idx:
        return float(np.median(z))
    i = max(idx, key=lambda j: hist[j])
    return float(0.5 * (edges[i] + edges[i + 1]))


def metric(P, band=0.30, max_pts=1400):
    """返回 {zg, frac, (lo,hi): (|dz|中位, 中心距离, 样本数)}"""
    if len(P) < 100:
        return {}
    zg = ground_datum(P[:, 2])
    G = P[np.abs(P[:, 2] - zg) <= band]
    frac = len(G) / max(len(P), 1)
    if len(G) < 80:
        return {}
    key = np.rint(G / 0.15).astype(np.int64)
    _, idx = np.unique(key, axis=0, return_index=True)
    G = G[np.sort(idx)]
    r = np.hypot(G[:, 0], G[:, 1])
    out = {'zg': zg, 'frac': frac, 'n': len(G)}
    for lo, hi in ((1, 2), (2, 3), (3, 4), (4, 6), (6, 9)):
        m = (r >= lo) & (r < hi)
        if m.sum() < 40:
            continue
        Q = G[m][:max_pts]
        d2 = ((Q[:, None, :2] - Q[None, :, :2]) ** 2).sum(-1)
        near = (d2 > 1e-9) & (d2 <= 0.09)
        cnt = near.sum(1)
        ok = np.where(cnt >= 2)[0][:400]
        if len(ok) < 15:
            continue
        out[(lo, hi)] = (float(np.median([np.median(np.abs(Q[i, 2] - Q[near[i], 2]))
                                          for i in ok])),
                         float(lo + hi) / 2.0, len(ok))
    return out


def summarize(db, name, step=8):
    F, _ = load(db)
    if not F:
        print(f'{name}: 空')
        return
    accs, fracs = {}, []
    kept = 0
    for k in range(0, len(F), step):
        if len(F[k][1]) < 500:
            continue
        m = metric(F[k][1])
        if not m:
            continue
        kept += 1
        fracs.append(m['frac'])
        for key in [(1, 2), (2, 3), (3, 4), (4, 6), (6, 9)]:
            if key in m:
                accs.setdefault(key, []).append(m[key][0])
    print(f'{name}:  参与统计 {kept} 帧（每 {step} 帧取一帧），'
          f'地面带占总点数中位 {np.median(fracs):.0%}' if fracs else name)
    for key in sorted(accs):
        v = np.array(accs[key])
        print(f'    |Δz| @{key[0]:>2}-{key[1]:<2}m : 中位 {np.median(v):.3f} m  '
              f'p90 {np.percentile(v, 90):.3f}  帧数 {len(v)}')
    ks = sorted(accs)
    if len(ks) >= 3:
        rc = np.array([(a + b) / 2 for a, b in ks])
        ms = np.array([np.median(accs[k]) for k in ks])
        sl = float(np.polyfit(rc, ms, 1)[0])
        print(f'    斜率 {sl:.4f} m/m  → 等效角度 σ ≈ '
              f'{math.degrees(math.atan(sl / math.sqrt(2))):.2f}°')


if __name__ == '__main__':
    bags = sys.argv[1:] or [
        ('bags/a3d_20261130_122621/bag/bag_0.db3', '旧 122621（M2 关）'),
        ('bags/a3d_20261130_122925/bag/bag_0.db3', '旧 122925（M2 关）'),
        ('bags/a3d_20261130_144004/bag/bag_0.db3', '新 144004（M2 开）'),
        ('bags/a3d_20261130_144117/bag/bag_0.db3', '新 144117（M2 开）'),
        ('bags/a3d_20261130_144251/bag/bag_0.db3', '新 144251（M2 开）'),
        ('bags/a3d_20261130_144427/bag/bag_0.db3', '新 144427（M2 开）'),
        ('bags/a3d_20261130_144606/bag/bag_0.db3', '新 144606（M2 开）'),
    ]
    for item in bags:
        db, name = item if isinstance(item, tuple) else (item, item)
        summarize(db, name)
        print()
