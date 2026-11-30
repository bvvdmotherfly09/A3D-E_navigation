"""M2 的 A/B：同一份 bag，瞬时重力 vs 低通重力，测"地图每格 z 的跨帧散布"。

这是决定融合地图 z 噪声的量：地图对每个 0.15 m 格子采用"最新观测覆盖"，
所以该格子的 z 误差 ≈ 各帧观测的跨帧标准差。这里不做任何地图/位姿积分假设，
只用 /odom 位姿把点云搬到世界系。
"""
import sys, math, sqlite3, bisect
import numpy as np
sys.path.insert(0, '/home/cat/work_space_A3DE/A3D-E_navigation/src/a3d_nav')
import rclpy.serialization as ser
from sensor_msgs.msg import PointCloud2, Imu
from nav_msgs.msg import Odometry
from a3d_nav.a3d_core import align_up_to_z, smooth_up

DB = sys.argv[1]
TAU = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
RES = 0.15

def c2xyz(m):
    off = {f.name: f.offset for f in m.fields}; n = m.width * m.height
    buf = np.frombuffer(bytes(m.data), dtype=np.uint8); out = np.empty((n, 3), np.float32)
    for i, ax in enumerate(('x', 'y', 'z')):
        out[:, i] = np.ndarray((n,), dtype='<f4', buffer=buf, offset=off[ax], strides=(m.point_step,))
    return out

con = sqlite3.connect(f'file:{DB}?mode=ro', uri=True)
names = {t: n for t, n in con.execute('select id,name from topics')}
def tid(t): return [k for k, n in names.items() if n == t][0]
lid = con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/lidar")} order by timestamp').fetchall()
imu = con.execute(f'select timestamp,data from messages where topic_id={tid("/livox/imu")} order by timestamp').fetchall()
odm = con.execute(f'select timestamp,data from messages where topic_id={tid("/odom")} order by timestamp').fetchall()
con.close()

# IMU：按 200 Hz 得到 (a) 瞬时 up  (b) 生产代码 smooth_up 的低通 up
its, inst, filt = [], [], []
prev = None
for ts, d in imu:
    m = ser.deserialize_message(bytes(d), Imu)
    a = np.array([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    ts_s = ts / 1e9
    dt = 0.005 if not its else max(1e-4, min(0.5, ts_s - its[-1]))
    prev = smooth_up(a, prev, dt, TAU)
    ac = a.copy()
    if ac[2] < 0: ac = -ac
    inst.append(ac / np.linalg.norm(ac))
    filt.append(prev.copy())
    its.append(ts_s)
its = np.array(its); inst = np.array(inst); filt = np.array(filt)

ots, ox, oy, oyaw = [], [], [], []
for ts, d in odm:
    m = ser.deserialize_message(bytes(d), Odometry)
    p, q = m.pose.pose.position, m.pose.pose.orientation
    ots.append(ts / 1e9); ox.append(p.x); oy.append(p.y)
    oyaw.append(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
ots = np.array(ots); ox = np.array(ox); oy = np.array(oy); oyaw = np.array(oyaw)

# 世界系 0.15 m 格 -> 该格所有 z 观测
cells = {'inst': {}, 'filt': {}}
for ti, (ts, data) in enumerate(lid):
    t = ts / 1e9
    msg = ser.deserialize_message(bytes(data), PointCloud2)
    P = c2xyz(msg); P = P[np.isfinite(P).all(axis=1)]
    if len(P) < 50: continue
    P[:, 2] += 0.15                                  # livox_frame -> base_link
    rr0 = np.hypot(P[:, 0], P[:, 1])
    P = P[(rr0 >= 0.5) & (rr0 <= 12.0)]
    if len(P) < 40: continue
    k = min(np.searchsorted(ots, t), len(ots) - 1)
    j = min(bisect.bisect_left(its, t), len(its) - 1)
    c, s = math.cos(oyaw[k]), math.sin(oyaw[k])
    for name, up in (('inst', inst[j]), ('filt', filt[j])):
        L = P @ align_up_to_z(up).T
        X = c * L[:, 0] - s * L[:, 1] + ox[k]
        Y = s * L[:, 0] + c * L[:, 1] + oy[k]
        key = (np.rint(X / RES).astype(np.int64) << 32) ^ (np.rint(Y / RES).astype(np.int64) & 0xffffffff)
        d = cells[name]
        for kk, z in zip(key.tolist(), L[:, 2].tolist()):
            d.setdefault(kk, []).append(z)

print(f'0.15 m 世界格数：瞬时 {len(cells["inst"])} / 低通 {len(cells["filt"])}   (τ={TAU}s)')
print(f'\n{"每格被观测次数":>14} {"瞬时 σ(z) 中位":>14} {"低通 σ(z) 中位":>14} {"改善":>7}')
for lo, hi in ((2, 4), (4, 10), (10, 30)):
    a = np.array([np.std(v) for v in cells['inst'].values() if lo <= len(v) < hi])
    b = np.array([np.std(v) for v in cells['filt'].values() if lo <= len(v) < hi])
    if len(a) < 20 or len(b) < 20: continue
    ma, mb = float(np.median(a)), float(np.median(b))
    print(f'{lo:6d}–{hi:<7d} {ma:14.3f} {mb:14.3f} {ma/max(mb,1e-9):6.2f}×')
print('\n说明：地图对每格采用"最新观测覆盖"，所以该格 z 误差 ≈ 跨帧 σ(z)；'
      '\n      一个 A3D 格含 ~25 个 0.15 m 小格，z 极差 ≈ 4·σ（25 个正态的期望极差）。')
