#!/usr/bin/env python3
"""从一段 V3 的 rosbag 里算出**上车标定所需的全部数字**。

用法::

    python3 analyze_bag_v3.py <bag_dir>            # bag_dir 里有 bag_0.db3
    python3 analyze_bag_v3.py bags/a3d_20261210_140000/bag

会依次报告（缺话题的段落自动跳过，不会报错）：

1. 数据率 / 完整性：`/livox/lidar`、`/livox/imu`、`/gnss/fix`、`/a3d/odom_cmd`
2. IMU：加速度单位（g / m/s²）、安装倾角、静止陀螺零偏、四元数是否可用
3. 编码器里程计：前进/后退符号、实测 rps / 指令 rps（→ `odom_v_scale`）
4. 陀螺 vs 编码器：原地转时两者的 dyaw 符号与比值（→ `odom_w_scale`、确认陀螺符号）
5. GNSS → ENU：直行段的 GNSS 航迹角 vs `/odom` 的 yaw（→ **`initial_psi`**）
6. 局部图：地面平面倾角、0.15 m 格内 z 极差（`>0.45 m` 占比）
7. A3D/A3D-E：状态分布、是否出现 `field_blind`、逃逸次数、`v_ratio/dist` 轨迹

设计原则：**只读**、不依赖 ROS 运行（直接读 sqlite3 + 反序列化 CDR），
所以可以在车上/PC 上离线跑。
"""
from __future__ import annotations

import math
import os
import sqlite3
import sys

import numpy as np

# ---------------------------------------------------------------- bag 读取
TYPE_MAP = {}


def _load_types() -> None:
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
    from std_msgs.msg import Float32, Float64MultiArray, String
    TYPE_MAP.update({
        'sensor_msgs/msg/Imu': Imu,
        'sensor_msgs/msg/NavSatFix': NavSatFix,
        'sensor_msgs/msg/PointCloud2': PointCloud2,
        'nav_msgs/msg/Odometry': Odometry,
        'geometry_msgs/msg/Twist': Twist,
        'std_msgs/msg/String': String,
        'std_msgs/msg/Float32': Float32,
        'std_msgs/msg/Float64MultiArray': Float64MultiArray,
    })
    return deserialize_message


def find_db(bag_dir: str) -> str:
    if os.path.isfile(bag_dir) and bag_dir.endswith('.db3'):
        return bag_dir
    for root, _dirs, files in os.walk(bag_dir):
        for f in files:
            if f.endswith('.db3'):
                return os.path.join(root, f)
    raise SystemExit(f'{bag_dir} 里没有 .db3')


def stamp_of(msg) -> float:
    h = msg.header.stamp
    return float(h.sec) + float(h.nanosec) * 1e-9


def read(bag_dir: str, topics: list[str], limit: int = 0):
    """返回 {topic: [(stamp, msg)]}"""
    deserialize = _load_types()
    db = find_db(bag_dir)
    con = sqlite3.connect(db)
    rows = con.execute('select id, name, type from topics').fetchall()
    by_name = {name: (tid, typ) for tid, name, typ in rows}
    out = {}
    for t in topics:
        if t not in by_name:
            continue
        tid, typ = by_name[t]
        cls = TYPE_MAP.get(typ)
        if cls is None:
            continue
        q = ('select timestamp, data from messages where topic_id=? '
             'order by timestamp')
        if limit:
            q += f' limit {int(limit)}'
        msgs = []
        bad = 0
        for ts, blob in con.execute(q, (tid,)):
            try:
                msgs.append((ts * 1e-9, deserialize(blob, cls)))
            except Exception as exc:  # noqa: BLE001
                bad += 1
                if bad == 1:
                    print(f'  ! {t} 反序列化失败（后续同类错误不再打印）: {exc}')
                continue
        out[t] = msgs
    con.close()
    return out


# ---------------------------------------------------------------- 小工具
def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a: float) -> float:
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def seg(msgs, t0: float, t1: float):
    return [(t, m) for t, m in msgs if t0 <= t <= t1]


def rate(msgs, dur: float) -> float:
    return len(msgs) / dur if dur > 0 else 0.0


def hdr(title: str) -> None:
    print(f'\n=== {title} ===')


def cloud_xyz(msg) -> np.ndarray:
    n = int(msg.width) * int(msg.height)
    if n == 0 or not msg.data:
        return np.empty((0, 3))
    off = {f.name: f.offset for f in msg.fields}
    if not {'x', 'y', 'z'} <= set(off):
        return np.empty((0, 3))
    step = int(msg.point_step)
    cols = []
    for name in ('x', 'y', 'z'):
        cols.append(np.ndarray((n,), dtype=np.float32, buffer=msg.data,
                               offset=off[name], strides=(step,)).astype(float))
    pts = np.stack(cols, axis=1)
    return pts[np.isfinite(pts).all(axis=1)]


# ---------------------------------------------------------------- 各段分析
def report_rates(data, dur):
    hdr('1. 数据率')
    for t in ('/livox/lidar', '/livox/imu', '/gnss/fix', '/a3d/odom_cmd',
              '/a3d/body_odom', '/a3d/odometry', '/odom', '/a3d/status',
              '/a3d/local_map'):
        if t in data:
            print(f'  {t:22s} {len(data[t]):6d} 条  {rate(data[t], dur):6.2f} Hz')
        else:
            print(f'  {t:22s}   —    （bag 里没有）')


def report_imu(data):
    msgs = data.get('/livox/imu')
    if not msgs or len(msgs) < 20:
        return
    hdr('2. IMU')
    acc = np.array([[m.linear_acceleration.x, m.linear_acceleration.y,
                     m.linear_acceleration.z] for _, m in msgs])
    gyr = np.array([[m.angular_velocity.x, m.angular_velocity.y,
                     m.angular_velocity.z] for _, m in msgs])
    mag = np.linalg.norm(acc, axis=1)
    unit = 'g' if np.median(mag) < 3.0 else 'm/s^2'
    print(f'  |a| 中位数 = {np.median(mag):.3f}  → 单位 {unit}')
    # 用**最安静**的 2 s 窗口估重力方向与零偏：整段平均会被转弯/加减速污染
    ts = np.array([t for t, _ in msgs])       # bag 到达时间（单调）
    gmag = np.linalg.norm(gyr, axis=1)
    if ts[-1] > ts[0] + 2.0:
        step = max(1, len(ts) // 200)
        best_i, best_v = 0, float('inf')
        for i in range(0, len(ts) - step, step):
            j = np.searchsorted(ts, ts[i] + 2.0)
            if j <= i + 10:
                continue
            v = float(np.mean(gmag[i:j]))
            if v < best_v:
                best_v, best_i = v, i
        j = np.searchsorted(ts, ts[best_i] + 2.0)
        quiet = slice(best_i, j)
        print(f'  用最安静的一段来估（内 |gyro| 均值 '
              f'{best_v * 57.2958:.3f} deg/s，取 %d 条）' % (j - best_i))
        mean = acc[quiet].mean(0)
        gyr = gyr[quiet]
    else:
        mean = acc.mean(0)
    if unit == 'g':
        mean = mean  # 方向与单位无关
    tilt = np.degrees(np.arctan2(math.hypot(mean[0], mean[1]), abs(mean[2])))
    print(f'  重力根 = ({mean[0]:+.3f}, {mean[1]:+.3f}, {mean[2]:+.3f})  '
          f'→ 安装倾角 ≈ {tilt:.2f} deg')
    print(f'  倾角分量：绕 x {np.degrees(math.atan2(mean[0], abs(mean[2]))):+.2f} deg, '
          f'绕 y {np.degrees(math.atan2(mean[1], abs(mean[2]))):+.2f} deg')
    bias = gyr.mean(0)
    print(f'  陀螺零偏 = ({bias[0]:+.5f}, {bias[1]:+.5f}, {bias[2]:+.5f}) rad/s '
          f'= ({np.degrees(bias[0]):+.2f}, {np.degrees(bias[1]):+.2f}, '
          f'{np.degrees(bias[2]):+.2f}) deg/s')
    q = msgs[len(msgs) // 2][1].orientation
    nq = math.sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w)
    ident = abs(q.x) < 1e-3 and abs(q.y) < 1e-3 and abs(q.z) < 1e-3
    print(f'  中段四元数 |q|={nq:.3f}' + ('（**恒等**：驱动不做姿态解算，'
                                         '`_gravity_up` 必须用加速度）'
                                         if ident and nq > 0.5 else ''))
    # 静止段：角速度幅值
    print(f'  该窗口 |gyro| 中位数 = '
          f'{np.degrees(np.median(np.linalg.norm(gyr, axis=1))):.3f} deg/s'
          f'（>2 deg/s 说明没找到真正的静止段，零偏只能当参考）')


def report_encoder(data):
    cmd = data.get('/a3d/odom_cmd')
    if not cmd:
        hdr('3. 编码器里程计')
        print('  bag 里没有 /a3d/odom_cmd（lower_bridge 没开 wheel_enabled？）')
        return
    hdr('3. 编码器里程计（/a3d/odom_cmd = [d_m, d_theta, v, w]）')
    d = np.array([m.data[0] for _, m in cmd if len(m.data) >= 2])
    w = np.array([m.data[1] for _, m in cmd if len(m.data) >= 2])
    print(f'  样本 {len(d)}，总位移 Σd = {d.sum():+.3f} m，'
          f'Σdθ = {np.degrees(w.sum()):+.1f} deg')
    print(f'  d>0 占 {100.0 * (d > 0).mean():.0f}%  '
          f'd<0 占 {100.0 * (d < 0).mean():.0f}%  |d|max={np.abs(d).max():.4f} m')
    # 与 /a3d/body_odom 的位移对照（一致性）
    od = data.get('/a3d/body_odom')
    if od and len(od) > 2:
        x0, y0 = od[0][1].pose.pose.position.x, od[0][1].pose.pose.position.y
        x1, y1 = od[-1][1].pose.pose.position.x, od[-1][1].pose.pose.position.y
        print(f'  /a3d/body_odom 位移 = {math.hypot(x1 - x0, y1 - y0):.3f} m '
              f'(x {x0:+.2f}→{x1:+.2f}, y {y0:+.2f}→{y1:+.2f})')


def report_gyro_vs_encoder(data):
    """原地转段：编码器 dyaw 与陀螺 ∫wz 的符号/比值。"""
    cmd = data.get('/a3d/odom_cmd')
    imu = data.get('/livox/imu')
    if not cmd or not imu:
        return
    hdr('4. 陀螺 vs 编码器（航向融合的前提）')
    # 找 |dθ| 累计最大的 3 s 窗口
    ts = np.array([t for t, m in cmd if len(m.data) >= 2])
    dth = np.array([m.data[1] for _, m in cmd if len(m.data) >= 2])
    if len(ts) < 10:
        print('  样本太少')
        return
    best = (0.0, 0.0)
    for i in range(len(ts)):
        j = np.searchsorted(ts, ts[i] + 3.0)
        if j <= i + 2:
            continue
        span = abs(dth[i:j].sum())
        if span > best[0]:
            best = (span, ts[i])
    span, t0 = best
    t1 = t0 + 3.0
    enc = dth[(ts >= t0) & (ts <= t1)].sum()
    g = [(t, m.angular_velocity.z) for t, m in imu if t0 <= t <= t1]
    if span < math.radians(5.0):
        print(f'  这段没有明显转向（编码器 Σdθ 最大窗口只有 '
              f'{math.degrees(span):.1f}°）—— 户外需要一段原地转 360°')
        return
    if len(g) < 20:
        print('  该窗口没有 IMU 数据')
        return
    gt = np.array([t for t, _ in g])
    gz = np.array([w for _, w in g])
    gyro = float(np.trapz(gz, gt))
    print(f'  窗口 {t0:.1f}–{t1:.1f}s：编码器 dyaw={np.degrees(enc):+.1f} deg，'
          f'陀螺 ∫wz={np.degrees(gyro):+.1f} deg')
    if abs(enc) > math.radians(5) and abs(gyro) > math.radians(5):
        same = (enc > 0) == (gyro > 0)
        print(f'  符号{"一致 ✔" if same else "相反 ✘（gyro_scale 要取负）"}；'
              f'比值 陀螺/编码器 = {gyro / enc:.3f} → `odom_w_scale` 建议 '
              f'{enc / gyro:.3f}' if abs(gyro) > 1e-6 else '')
    else:
        print('  这段没有明显的原地转向（编码器和陀螺都没转起来），跳过')


def report_gnss_psi(data):
    """直行段：GNSS 航迹角 vs /odom 的 yaw → initial_psi。"""
    fix = data.get('/gnss/fix')
    od = data.get('/a3d/body_odom') or data.get('/odom')
    if not fix or not od or len(fix) < 5:
        hdr('5. GNSS → ENU（initial_psi）')
        print('  bag 里 GNSS 或里程计不足，跳过')
        return
    hdr('5. GNSS → ENU（initial_psi）')
    lat0 = np.median([m.latitude for _, m in fix])
    lon0 = np.median([m.longitude for _, m in fix])
    pts = []
    for t, m in fix:
        e = (m.longitude - lon0) * 111320.0 * math.cos(math.radians(lat0))
        n = (m.latitude - lat0) * 110540.0
        pts.append((t, e, n))
    pts = np.array(pts)
    print(f'  fix 数 = {len(pts)}，ENU 原点 lat={lat0:.7f} lon={lon0:.7f}')
    print(f'  位移范围 E=[{pts[:,1].min():+.1f},{pts[:,1].max():+.1f}] '
          f'N=[{pts[:,2].min():+.1f},{pts[:,2].max():+.1f}] m')
    moved = math.hypot(pts[-1, 1] - pts[0, 1], pts[-1, 2] - pts[0, 2])
    if moved < 5.0:
        print(f'  总位移只有 {moved:.1f} m（<5 m 定不出航向），这段不能用来标 psi')
        return
    bearing = math.atan2(pts[-1, 2] - pts[0, 2], pts[-1, 1] - pts[0, 1])
    y0 = yaw_of(od[0][1].pose.pose.orientation)
    y1 = yaw_of(od[-1][1].pose.pose.orientation)
    dyaw = wrap(y1 - y0)
    psi = wrap(bearing - y0)
    print(f'  GNSS 航迹角 = {np.degrees(bearing):+.1f} deg')
    print(f'  /odom 首帧 yaw = {np.degrees(y0):+.1f} deg，末帧 = {np.degrees(y1):+.1f} deg '
          f'(Δ={np.degrees(dyaw):+.1f})')
    print(f'  → **initial_psi ≈ {psi:+.4f} rad = {np.degrees(psi):+.1f} deg**'
          f'（填进 a3d_robot_overlay.yaml；车头朝东时才是 0）')
    if abs(dyaw) > math.radians(15):
        print('  ! 这段里车拐了超过 15°：航迹角不等于起始朝向，psi 只作参考')


def report_map(data):
    """地面平面倾角 + 0.15 m 格内 z 极差。"""
    pts = None
    for t in ('/a3d/local_map', '/a3d/ssmap'):
        if data.get(t):
            pts = cloud_xyz(data[t][-1][1])
            print(f'\n=== 6. 局部图（用 {t} 最后一帧）===')
            break
    if pts is None or len(pts) < 100:
        if pts is not None:
            print(f'  点太少（{len(pts)}）')
        return
    print(f'  点 {len(pts)}  z 范围 [{pts[:,2].min():+.2f}, {pts[:,2].max():+.2f}]')
    r = np.hypot(pts[:, 0], pts[:, 1])
    for lo, hi in [(-0.3, 0.3), (-0.15, 0.15)]:
        sel = pts[(pts[:, 2] > lo) & (pts[:, 2] < hi) & (r < 6.0)]
        if len(sel) < 150:
            continue
        c = sel - sel.mean(0)
        _u, _s, vt = np.linalg.svd(c, full_matrices=False)
        nrm = vt[2]
        if nrm[2] < 0:
            nrm = -nrm
        tilt = np.degrees(math.acos(max(-1.0, min(1.0, nrm[2]))))
        print(f'  地面带 |z|<{hi}: {len(sel)} 点  法向倾角 = {tilt:.2f} deg '
              f'(平地应 <1°，>2° 说明重力补偿或静态 TF 有问题)')
        break
    sel = pts[(np.abs(pts[:, 2]) < 0.3) & (r < 6.0)]
    if len(sel) > 200:
        ii = np.floor(sel[:, 0] / 0.15).astype(int)
        jj = np.floor(sel[:, 1] / 0.15).astype(int)
        key = ii * 100000 + jj
        uq, inv = np.unique(key, return_inverse=True)
        span, cnt = [], []
        for k in range(len(uq)):
            z = sel[inv == k, 2]
            span.append(z.max() - z.min())
            cnt.append(len(z))
        span, cnt = np.array(span), np.array(cnt)
        ok = cnt >= 4
        if ok.sum():
            print(f'  0.15 m 格（>=4 点，{ok.sum()} 格）z 极差: '
                  f'p50={np.percentile(span[ok], 50):.3f} '
                  f'p90={np.percentile(span[ok], 90):.3f} '
                  f'max={span[ok].max():.3f}  >0.45 占 '
                  f'{100.0 * (span[ok] > 0.45).mean():.1f}%')


def report_a3d(data):
    st = data.get('/a3d/status') or data.get('/a3d/status_raw')
    esc = data.get('/a3d_e/status')
    if not st:
        return
    import json
    hdr('7. A3D / A3D-E')
    states, blind, vr, dist, src = {}, 0, [], [], set()
    for _t, m in st:
        try:
            j = json.loads(m.data)
        except Exception:  # noqa: BLE001
            continue
        states[j.get('state')] = states.get(j.get('state'), 0) + 1
        if j.get('source'):
            src.add(j['source'])
        if j.get('v_ratio') is not None:
            vr.append(float(j['v_ratio']))
        if j.get('dist') is not None:
            dist.append(float(j['dist']))
    print(f'  source={sorted(src)}  status 帧数={sum(states.values())}')
    print('  state 分布:', dict(sorted(states.items(), key=lambda kv: -kv[1])))
    if vr:
        print(f'  v_ratio: 中位 {np.median(vr):.2f}  >0 占 '
              f'{100.0 * np.mean(np.array(vr) > 0.02):.0f}%')
    if dist:
        print(f'  dist: {dist[0]:.2f} → {dist[-1]:.2f} m')
    if esc:
        modes = {}
        for _t, m in esc:
            try:
                j = json.loads(m.data)
            except Exception:  # noqa: BLE001
                continue
            modes[j.get('mode')] = modes.get(j.get('mode'), 0) + 1
            if j.get('field_blind'):
                blind += 1
        print('  escape mode 分布:', dict(sorted(modes.items(), key=lambda kv: -kv[1])))
        print(f'  field_blind 出现 {blind} 帧（>0 = 盲逃逸起过作用，"不停车"生效）')


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    bag = sys.argv[1]
    data = read(bag, [
        '/livox/lidar', '/livox/imu', '/gnss/fix', '/gnss/status',
        '/a3d/odom_cmd', '/a3d/body_odom', '/a3d/odometry', '/odom',
        '/a3d/status', '/a3d/status_raw', '/a3d_e/status',
        '/a3d/local_map', '/a3d/ssmap', '/a3d/motion_setpoint',
        '/a3d/motion_setpoint_raw', '/tf', '/tf_static',
    ])
    all_t = [t for msgs in data.values() for t, _m in msgs]
    if not all_t:
        print('bag 里没有可用话题')
        return 1
    dur = max(all_t) - min(all_t)
    print(f'bag = {bag}')
    print(f'时长 {dur:.1f} s，可用话题 {len(data)} 个')
    report_rates(data, dur)
    report_imu(data)
    report_encoder(data)
    report_gyro_vs_encoder(data)
    report_gnss_psi(data)
    report_map(data)
    report_a3d(data)
    print('\n（把上面 → 标注的几个数字填进 '
          'src/a3d_board_io/config/a3d_robot_overlay.yaml）')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
