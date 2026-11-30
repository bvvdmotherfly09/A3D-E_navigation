#!/usr/bin/env python3
"""把一段 A3D rosbag 的「诊断话题」导成 CSV（点云/SS-Map 只导出统计量）。

用法::

    python3 export_csv.py <bags_root> <out_dir> [bag_name ...]

`bags_root` 下每个 `a3d_*/bag/bag_0.db3` 会被处理，输出到
``<out_dir>/<bag_name>_*.csv``。原始 bag 里的 /livox/lidar（1.46 GB）和
/a3d/ssmap（110 MB）不进 CSV，只保留每帧/每 2 s 的统计量。

需要 ROS 2 环境（用 rclpy 反序列化）：``source /opt/ros/<distro>/setup.bash``。
"""
import json
import os
import sqlite3
import sys

import rclpy.serialization as ser
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Float32, Float32MultiArray, String

R_EARTH = 6378137.0

TYPES = {
    '/a3d/status': String,
    '/odom/status': String,
    '/a3d/motion_setpoint': Twist,
    '/odom': Odometry,
    '/a3d/ssmap': PointCloud2,
    '/a3d/sectors': Float32MultiArray,
    '/a3d/theta': Float32,
    '/a3d/v_ratio': Float32,
    '/gnss/fix': NavSatFix,
    '/gnss/status': String,
    '/a3d/map_cleared': String,
    '/cmd_vel': Twist,
}


def yaw_of(q):
    import math
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def read_bag(db):
    con = sqlite3.connect(f'file:{db}?mode=ro', uri=True)
    names = {tid: name for tid, name in con.execute('select id,name from topics')}
    rows = []
    for tid, name in names.items():
        cls = TYPES.get(name)
        if cls is None:
            continue
        for ts, data in con.execute(
                'select timestamp,data from messages where topic_id=? order by timestamp',
                (tid,)):
            try:
                rows.append((ts, name, ser.deserialize_message(bytes(data), cls)))
            except Exception:
                pass
    con.close()
    rows.sort(key=lambda r: r[0])
    return rows


def write(path, header, lines):
    with open(path, 'w') as fh:
        fh.write(','.join(header) + '\n')
        fh.writelines(lines)
    return os.path.getsize(path)


def export(bag_dir, out_dir, tag):
    db = os.path.join(bag_dir, 'bag', 'bag_0.db3')
    if not os.path.exists(db):
        print(f'  {tag}: 没有 bag_0.db3，跳过')
        return None
    rows = read_bag(db)
    if not rows:
        print(f'  {tag}: 空 bag')
        return None
    t0 = rows[0][0]
    dur = (rows[-1][0] - t0) / 1e9

    st, odst, sset, odom, ssmap, sec, gnss, gst, clr = ([] for _ in range(9))
    hdr_h = None
    origin = None
    sats = hdop = None
    for ts, name, m in rows:
        t = (ts - t0) / 1e9
        if name == '/a3d/status':
            d = json.loads(m.data)
            h = d.get('h') or []
            if hdr_h is None:
                hdr_h = [f'h{i}' for i in range(len(h))]
            st.append((t, d, h))
        elif name == '/odom/status':
            d = json.loads(m.data)
            mo, g = d.get('motion') or {}, d.get('gnss') or {}
            odst.append((t, d, mo, g))
        elif name == '/a3d/motion_setpoint':
            sset.append((t, m.linear.x, m.angular.z))
        elif name == '/odom':
            odom.append((t, m.pose.pose.position.x, m.pose.pose.position.y,
                         yaw_of(m.pose.pose.orientation),
                         m.twist.twist.linear.x, m.twist.twist.angular.z))
        elif name == '/a3d/ssmap':
            ssmap.append((t, m.width))
        elif name == '/a3d/sectors':
            sec.append((t, list(m.data)))
        elif name == '/gnss/fix':
            if origin is None:
                origin = (m.latitude, m.longitude)
            dn = (m.latitude - origin[0]) * 3.141592653589793 / 180 * R_EARTH
            de = ((m.longitude - origin[1]) * 3.141592653589793 / 180 * R_EARTH
                  * __import__('math').cos(origin[0] * 3.141592653589793 / 180))
            gnss.append((t, m.latitude, m.longitude, de, dn, sats, hdop))
        elif name == '/gnss/status':
            d = json.loads(m.data)
            sats, hdop = int(d.get('sats') or 0), d.get('hdop')
            gst.append((t, d))
        elif name == '/a3d/map_cleared':
            clr.append((t, m.data))

    sizes = {}
    cols = ['t', 'state', 'dist', 'v_ratio', 'theta', 'yaw', 'best_path',
            'cand_n', 'valid_cells', 'x', 'y', 'goal_x', 'goal_y',
            'goal_received', 'recover_count', 'failure_reason']
    sizes['status.csv'] = write(
        os.path.join(out_dir, f'{tag}_status.csv'), cols,
        (f"{t:.3f},{d.get('state')},{d.get('dist')},{d.get('v_ratio')},"
         f"{d.get('theta')},{d.get('yaw')},{d.get('best_path')},"
         f"{sum(d.get('candidates') or [])},{d.get('valid_cells')},"
         f"{d.get('x')},{d.get('y')},{(d.get('goal') or ['', ''])[0]},"
         f"{(d.get('goal') or ['', ''])[1]},{d.get('goal_received')},"
         f"{d.get('recover_count', '')},{d.get('failure_reason', '')}\n"
         for t, d, _h in st))
    if hdr_h:
        sizes['status_h.csv'] = write(
            os.path.join(out_dir, f'{tag}_status_h.csv'), ['t'] + hdr_h,
            (f"{t:.3f}," + ','.join(str(v) for v in h) + '\n'
             for t, _d, h in st))
        sizes['status_flatness.csv'] = write(
            os.path.join(out_dir, f'{tag}_status_flatness.csv'),
            ['t'] + [f'f{i}' for i in range(len(hdr_h))],
            (f"{t:.3f}," + ','.join(str(v) for v in (_d.get('flatness') or []))
             + '\n' for t, _d, _h in st))

    cols = ['t', 'v', 'cmd_src', 'blocked', 'reason', 'turn_fail_s', 'lin_fail_s',
            'slip_suspect', 'acc_lp', 'acc_jitter', 'gyro', 'gnss_state',
            'sats', 'hdop', 'age', 'aligned', 'offset_deg', 'used', 'rejected',
            'jumps', 'innov', 'reanchors', 'pull_x', 'pull_y']
    sizes['odom_status.csv'] = write(
        os.path.join(out_dir, f'{tag}_odom_status.csv'), cols,
        (f"{t:.3f},{d.get('v')},{d.get('cmd_src')},{mo.get('blocked')},"
         f"{mo.get('reason', '')},{mo.get('turn_fail_s')},{mo.get('lin_fail_s')},"
         f"{mo.get('slip_suspect')},{mo.get('acc_lp')},{mo.get('acc_jitter')},"
         f"{mo.get('gyro')},{g.get('state')},{g.get('sats')},{g.get('hdop')},"
         f"{g.get('age')},{g.get('aligned')},{g.get('offset_deg')},"
         f"{g.get('used')},{g.get('rejected')},{g.get('jumps')},"
         f"{g.get('innov')},{g.get('reanchors')},"
         f"{(g.get('last_pull') or ['', ''])[0]},"
         f"{(g.get('last_pull') or ['', ''])[1]}\n"
         for t, d, mo, g in odst))
    sizes['setpoint.csv'] = write(
        os.path.join(out_dir, f'{tag}_setpoint.csv'), ['t', 'v', 'w'],
        (f'{t:.3f},{v},{w}\n' for t, v, w in sset))
    sizes['odom.csv'] = write(
        os.path.join(out_dir, f'{tag}_odom.csv'),
        ['t', 'x', 'y', 'yaw', 'vx', 'wz'],
        (f'{t:.3f},{x:.4f},{y:.4f},{yaw:.5f},{vx:.4f},{wz:.4f}\n'
         for t, x, y, yaw, vx, wz in odom))
    sizes['gnss.csv'] = write(
        os.path.join(out_dir, f'{tag}_gnss.csv'),
        ['t', 'lat', 'lon', 'de', 'dn', 'sats', 'hdop'],
        (f'{t:.3f},{lat:.7f},{lon:.7f},{de:.3f},{dn:.3f},{sa},{hd}\n'
         for t, lat, lon, de, dn, sa, hd in gnss))
    sizes['ssmap.csv'] = write(
        os.path.join(out_dir, f'{tag}_ssmap_cells.csv'), ['t', 'cells'],
        (f'{t:.3f},{n}\n' for t, n in ssmap))
    sizes['events.csv'] = write(
        os.path.join(out_dir, f'{tag}_events.csv'), ['t', 'topic', 'data'],
        (f'{t:.3f},map_cleared,"{d}"\n' for t, d in clr))
    meta = {'bag': tag, 'duration_s': round(dur, 2), 'rows': len(rows),
            't_start_unix': round(t0 / 1e9, 3),
            't_end_unix': round(rows[-1][0] / 1e9, 3),
            'csv_bytes': sizes,
            'counts': {'status': len(st), 'odom': len(odom), 'odom_status': len(odst),
                       'setpoint': len(sset), 'gnss': len(gnss),
                       'ssmap': len(ssmap), 'sectors': len(sec),
                       'map_cleared': len(clr)}}
    with open(os.path.join(out_dir, f'{tag}_meta.json'), 'w') as fh:
        json.dump(meta, fh, indent=1, ensure_ascii=False)
    print(f'  {tag}: {dur:.1f}s, {sum(sizes.values())/1e6:.2f} MB CSV')
    return meta


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    root, out = sys.argv[1], sys.argv[2]
    only = set(sys.argv[3:])
    os.makedirs(out, exist_ok=True)
    metas = []
    for name in sorted(os.listdir(root)):
        if not name.startswith('a3d_'):
            continue
        if only and name not in only:
            continue
        m = export(os.path.join(root, name), out, name)
        if m:
            metas.append(m)
    with open(os.path.join(out, 'index.json'), 'w') as fh:
        json.dump(metas, fh, indent=1, ensure_ascii=False)
    print(f'共 {len(metas)} 个 bag → {out}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
