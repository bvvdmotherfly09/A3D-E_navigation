#!/usr/bin/env python3
"""V3 台架 rosbag → 诊断 CSV（点云只导出统计量，不导出点）。

用法::

    source /opt/ros/humble/setup.bash
    python3 export_csv.py <bags_root> <out_dir> [bag_name ...]

约定：``<bags_root>/<bag_name>/bag/bag_0.db3``；不给 bag_name 就处理目录下所有
``a3d_*`` 且带 ``bag/metadata.yaml`` 的包。输出 ``<out_dir>/<bag_name>_*.csv``。

与 V2 版（experiments/2026-11-30_outdoor/analysis/export_csv.py）的差别：

* 位姿取 ``/a3d/odometry``（V3 是 ENU，单位 m；V2 是 FAST-LIO 的 odom 系）。
* ``/a3d/status`` 在 V3 多了 ``resetting / reset_count / pose_jump_m / gate /
  lio_ok / goal_received / goal / x / y / yaw`` 等字段，全部落进 CSV。
* 点云话题（``/livox/lidar`` 1.3 GB、``/a3d/ssmap``、``/a3d/local_map``）只在
  ``*_cloud_stats.csv`` 里留每帧统计量（点数、包围盒、z 范围）。
"""
import json
import os
import sqlite3
import sys

from rclpy.serialization import deserialize_message
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Float32, Float64MultiArray, String
from rosidl_runtime_py.utilities import get_message

import struct

STRING_TOPICS = {
    '/a3d/status': 'status',
    '/a3d_e/status': 'boss',
    '/odom/status': 'odom_status',
    '/gnss/status': 'gnss_status',
}
CLOUD_TOPICS = {
    '/a3d/local_map': 'local_map',
    '/a3d/ssmap': 'ssmap',
}


def open_db(path):
    con = sqlite3.connect('file:%s?mode=ro' % path, uri=True)
    cur = con.cursor()
    topics = {}
    for tid, name, typ in cur.execute('SELECT id, name, type FROM topics'):
        topics[name] = (tid, typ)
    return con, cur, topics


def iter_topic(cur, tid):
    for ts, data in cur.execute(
            'SELECT timestamp, data FROM messages WHERE topic_id=? ORDER BY timestamp', (tid,)):
        yield ts / 1e9, bytes(data)


def quat_to_yaw(q):
    import math
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cloud_stats(msg):
    step = msg.point_step
    n = msg.width * msg.height
    if n == 0 or step < 12:
        return n, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    d = msg.data
    x0 = y0 = z0 = 1e9
    x1 = y1 = z1 = -1e9
    zs = []
    stride = max(1, n // 4000)          # 抽样估计包围盒/z 分布，够了
    for i in range(0, n, stride):
        off = i * step
        x, y, z = struct.unpack_from('<fff', d, off)
        x0, x1 = min(x0, x), max(x1, x)
        y0, y1 = min(y0, y), max(y1, y)
        z0, z1 = min(z0, z), max(z1, z)
        zs.append(z)
    zs.sort()
    med = zs[len(zs) // 2]
    p95 = zs[int(len(zs) * 0.95)]
    return n, x0, x1, y0, y1, z0, z1, med, p95


def export_bag(bag_dir, out_dir, t0_fallback=None):
    name = os.path.basename(bag_dir.rstrip('/'))
    db = os.path.join(bag_dir, 'bag', 'bag_0.db3')
    if not os.path.exists(db):
        print('  ! 跳过（没有 bag/bag_0.db3）: %s' % bag_dir)
        return None
    meta = {}
    mp = os.path.join(bag_dir, 'bag', 'metadata.yaml')
    if os.path.exists(mp):
        try:
            import yaml
            meta = yaml.safe_load(open(mp))['rosbag2_bagfile_information']
        except Exception:
            meta = {}
    con, cur, topics = open_db(db)

    def has(t):
        return t in topics

    t_first = cur.execute('SELECT MIN(timestamp) FROM messages').fetchone()[0] / 1e9
    t_last = cur.execute('SELECT MAX(timestamp) FROM messages').fetchone()[0] / 1e9
    wall0 = t_first

    files = {}

    # ---- /a3d/status（10 Hz，主表）------------------------------------
    if has('/a3d/status'):
        f = open(os.path.join(out_dir, name + '_status.csv'), 'w')
        f.write('t,wall,state,resetting,reset_count,goal_received,'
                'x,y,z,yaw,dist,theta,v_ratio,i_goal,best_path,goal_bearing,'
                'valid_cells,map_points,fr1_hz,pred_err_m,pose_jump_m,pose_predict,'
                'lio_ok,gate,escape_count,escape_mode,goal_x,goal_y,'
                'n_cand,h_max,h_mean,flat_min\n')
        files['status'] = f
        tid = topics['/a3d/status'][0]
        for ts, data in iter_topic(cur, tid):
            d = json.loads(deserialize_message(data, String).data)
            hs = [v for v in d.get('h', []) if v]
            fl = [v for v in d.get('flatness', []) if v]
            goal = d.get('goal') or [None, None]
            f.write('%.3f,%.3f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%.4f,%s,%s,%.4f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%.4f,%.4f,%.4f\n' % (
                ts - t_first, ts, d.get('state'), int(bool(d.get('resetting'))),
                d.get('reset_count'), int(bool(d.get('goal_received'))),
                d.get('x'), d.get('y'), d.get('z', 0.0), d.get('yaw'),
                round(float(d.get('dist') or 0), 3), round(float(d.get('theta') or 0), 4),
                round(float(d.get('v_ratio') or 0), 4), d.get('i_goal'), d.get('best_path'),
                round(float(d.get('goal_bearing') or 0), 4), d.get('valid_cells'),
                d.get('map_points'), d.get('fr1_hz'), d.get('pred_err_m'),
                d.get('pose_jump_m'), int(bool(d.get('pose_predict'))),
                int(bool(d.get('lio_ok'))), json.dumps(d.get('gate')),
                d.get('escape_count'), json.dumps(d.get('escape_mode')),
                (goal[0] if isinstance(goal, list) and len(goal) > 1 else ''),
                (goal[1] if isinstance(goal, list) and len(goal) > 1 else ''),
                sum(1 for c in d.get('candidates', []) if c),
                max(hs) if hs else 0.0, (sum(hs) / len(hs)) if hs else 0.0,
                min(fl) if fl else 0.0))
        f.close()

    # ---- /a3d/status_raw（原始，无 reset/gate 字段，但 h 是原始未平滑）---
    if has('/a3d/status_raw'):
        f = open(os.path.join(out_dir, name + '_status_raw.csv'), 'w')
        f.write('t,state,dist,v_ratio,theta,i_goal,valid_cells,map_points,fr1_hz,pred_err_m,n_cand,h_max\n')
        files['status_raw'] = f
        for ts, data in iter_topic(cur, topics['/a3d/status_raw'][0]):
            d = json.loads(deserialize_message(data, String).data)
            hs = [v for v in d.get('h', []) if v]
            f.write('%.3f,%s,%.3f,%.4f,%.4f,%s,%s,%s,%s,%s,%d,%.4f\n' % (
                ts, d.get('state'), float(d.get('dist') or 0), float(d.get('v_ratio') or 0),
                float(d.get('theta') or 0), d.get('i_goal'), d.get('valid_cells'),
                d.get('map_points'), d.get('fr1_hz'), d.get('pred_err_m'),
                sum(1 for c in d.get('candidates', []) if c), max(hs) if hs else 0.0))
        f.close()

    # ---- /a3d_e/status（状态机）--------------------------------------
    if has('/a3d_e/status'):
        f = open(os.path.join(out_dir, name + '_boss.csv'), 'w')
        f.write('t,mode,reason,virtual_sector,real_goal_sector,escape_count,escape_level,'
                'escape_resets,best_dist,h_forward,field_blind,n_fail\n')
        files['boss'] = f
        for ts, data in iter_topic(cur, topics['/a3d_e/status'][0]):
            d = json.loads(deserialize_message(data, String).data)
            fc = d.get('fail_counts') or []
            f.write('%.3f,%s,%s,%s,%s,%s,%s,%s,%.4f,%.4f,%s,%d\n' % (
                ts, d.get('mode'), (d.get('reason') or '').replace(',', ';'),
                d.get('virtual_sector'), d.get('real_goal_sector'), d.get('escape_count'),
                d.get('escape_level'), d.get('escape_resets'),
                float(d.get('best_dist') or 0), float(d.get('h_forward') or 0),
                int(bool(d.get('field_blind'))), sum(1 for v in fc if v)))
        f.close()

    # ---- 位姿：/a3d/odometry（ENU）、/a3d/body_odom、/odom --------------
    def dump_odom(topic, tag):
        if not has(topic):
            return
        f = open(os.path.join(out_dir, name + '_%s.csv' % tag), 'w')
        f.write('t,x,y,z,yaw,vx,vy,vz,wz\n')
        for ts, data in iter_topic(cur, topics[topic][0]):
            m = deserialize_message(data, Odometry)
            p, tw = m.pose.pose, m.twist.twist
            f.write('%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n' % (
                ts, p.position.x, p.position.y, p.position.z, quat_to_yaw(p.orientation),
                tw.linear.x, tw.linear.y, tw.linear.z, tw.angular.z))
        f.close()

    dump_odom('/a3d/odometry', 'enu')
    dump_odom('/a3d/body_odom', 'body_odom')
    dump_odom('/odom', 'odom')

    # ---- 指令：/a3d/motion_setpoint、/a3d/odom_cmd --------------------
    if has('/a3d/motion_setpoint'):
        f = open(os.path.join(out_dir, name + '_setpoint.csv'), 'w')
        f.write('t,v,w\n')
        for ts, data in iter_topic(cur, topics['/a3d/motion_setpoint'][0]):
            m = deserialize_message(data, Twist)
            f.write('%.3f,%.4f,%.4f\n' % (ts, m.linear.x, m.angular.z))
        f.close()
    if has('/a3d/odom_cmd'):
        f = open(os.path.join(out_dir, name + '_odom_cmd.csv'), 'w')
        f.write('t,' + ','.join('c%d' % i for i in range(8)) + '\n')
        for ts, data in iter_topic(cur, topics['/a3d/odom_cmd'][0]):
            m = deserialize_message(data, Float64MultiArray)
            vals = ['%0.5f' % v for v in list(m.data)[:8]]
            while len(vals) < 8:
                vals.append('')
            f.write('%.3f,%s\n' % (ts, ','.join(vals)))
        f.close()

    # ---- GNSS -------------------------------------------------------
    if has('/gnss/fix'):
        f = open(os.path.join(out_dir, name + '_gnss.csv'), 'w')
        f.write('t,lat,lon,alt,status\n')
        for ts, data in iter_topic(cur, topics['/gnss/fix'][0]):
            m = deserialize_message(data, NavSatFix)
            f.write('%.3f,%.9f,%.9f,%.2f,%d\n' % (ts, m.latitude, m.longitude, m.altitude, m.status.status))
        f.close()
    if has('/gnss/status'):
        f = open(os.path.join(out_dir, name + '_gnss_status.csv'), 'w')
        f.write('t,fix,sats,hdop,alive\n')
        for ts, data in iter_topic(cur, topics['/gnss/status'][0]):
            d = json.loads(deserialize_message(data, String).data)
            f.write('%.3f,%s,%s,%s,%d\n' % (ts, d.get('fix'), d.get('sats'), d.get('hdop'),
                                            int(bool(d.get('alive')))))
        f.close()

    # ---- /odom/status（门控与二重确认）-------------------------------
    if has('/odom/status'):
        f = open(os.path.join(out_dir, name + '_odom_status.csv'), 'w')
        f.write('t,gnss_state,motion_blocked,cmd_src,odom_x,odom_y,odom_yaw,wheel,wheel_fresh,wheel_samples,cmd_fallbacks,ligo\n')
        files['odom_status'] = f
        for ts, data in iter_topic(cur, topics['/odom/status'][0]):
            d = json.loads(deserialize_message(data, String).data)
            g = (d.get('gnss') or {}).get('state')
            mo = (d.get('motion') or {}).get('blocked')
            o = d.get('odom') or {}
            f.write('%.3f,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' % (
                ts, g, int(bool(mo)), d.get('cmd_src'), o.get('x'), o.get('y'), o.get('yaw'),
                int(bool(o.get('wheel'))), int(bool(o.get('wheel_fresh'))),
                o.get('wheel_samples'), o.get('cmd_fallbacks'), json.dumps(d.get('lio'))))
        f.close()

    # ---- 标量 -------------------------------------------------------
    for topic, tag in (('/a3d/v_ratio', 'v_ratio'), ('/a3d/theta', 'theta')):
        if not has(topic):
            continue
        f = open(os.path.join(out_dir, name + '_%s.csv' % tag), 'w')
        f.write('t,v\n')
        for ts, data in iter_topic(cur, topics[topic][0]):
            f.write('%.3f,%.6f\n' % (ts, deserialize_message(data, Float32).data))
        f.close()

    # ---- 点云统计 ---------------------------------------------------
    if any(t in topics for t in CLOUD_TOPICS):
        f = open(os.path.join(out_dir, name + '_cloud_stats.csv'), 'w')
        f.write('t,topic,n,x0,x1,y0,y1,z0,z1,z_med,z_p95\n')
        for topic, tag in CLOUD_TOPICS.items():
            if topic not in topics:
                continue
            step = 1
            for i, (ts, data) in enumerate(iter_topic(cur, topics[topic][0])):
                if i % step:
                    continue
                m = deserialize_message(data, PointCloud2)
                n, x0, x1, y0, y1, z0, z1, zmed, zp95 = cloud_stats(m)
                f.write('%.3f,%s,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n' % (
                    ts, tag, n, x0, x1, y0, y1, z0, z1, zmed, zp95))
        f.close()

    for f in files.values():
        f.close()
    con.close()

    meta_out = {
        'bag': name,
        'db': db,
        'duration_s': round(t_last - t_first, 2),
        't_first': t_first,
        't_last': t_last,
        'message_count': meta.get('message_count'),
        'topics': sorted(topics),
    }
    with open(os.path.join(out_dir, name + '_meta.json'), 'w') as fh:
        json.dump(meta_out, fh, indent=1, ensure_ascii=False)
    print('  ✓ %s  (%.1f s) → %s' % (name, t_last - t_first, out_dir))
    return meta_out


def main(argv):
    if len(argv) < 3:
        print(__doc__)
        return 2
    root, out_dir = argv[1], argv[2]
    picks = argv[3:]
    os.makedirs(out_dir, exist_ok=True)
    bags = []
    if picks:
        bags = [os.path.join(root, p) for p in picks]
    else:
        for n in sorted(os.listdir(root)):
            d = os.path.join(root, n)
            if n.startswith('a3d_') and os.path.exists(os.path.join(d, 'bag', 'metadata.yaml')):
                bags.append(d)
    if not bags:
        print('没找到 bag')
        return 1
    index = []
    for b in bags:
        m = export_bag(b, out_dir)
        if m:
            index.append(m)
    with open(os.path.join(out_dir, 'index.json'), 'w') as fh:
        json.dump(index, fh, indent=1, ensure_ascii=False)
    print('导出 %d 个包 → %s' % (len(index), out_dir))
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv))
