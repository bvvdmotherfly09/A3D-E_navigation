#!/usr/bin/env python3
"""2026-12-17 五段实车 bag 的指标汇总（bag → data/summary.json|md）。

只读 bag（不需要 ROS 节点，但要 `source /opt/ros/humble/setup.bash` 反序列化消息）：

    python3 analysis/summarize.py [bags_root] [--out data]
    # 默认 bags_root=~/work_space_A3DE/bags，只处理名字以 a3d_20261217_ 开头的包
"""
from __future__ import annotations

import argparse
import glob
import json
import math
import os
import sqlite3

from rclpy.serialization import deserialize_message
from std_msgs.msg import String


def _yaml_dur_counts(meta):
    import yaml
    info = yaml.safe_load(open(meta))['rosbag2_bagfile_information']
    dur = info.get('duration', {}).get('nanoseconds', 0) / 1e9
    counts = {t['topic_metadata']['name']: t['message_count']
              for t in info.get('topics_with_message_count', [])}
    return dur, counts


def one_bag(root, name):
    bag = os.path.join(root, name)
    meta = os.path.join(bag, 'bag', 'metadata.yaml')
    dur, counts = _yaml_dur_counts(meta)
    db = glob.glob(os.path.join(bag, 'bag', '*.db3'))[0]
    con = sqlite3.connect('file:%s?mode=ro' % db, uri=True)
    cur = con.cursor()
    ids = {n: i for i, n in cur.execute('SELECT id, name FROM topics')}

    trail = []
    states = {}
    goal = None
    frame = None
    esc_frames = 0
    scan_frames = 0
    dist_end = float('nan')
    dist_start = float('nan')
    for (b,) in cur.execute(
            'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (ids.get('/a3d/status', -1),)):
        try:
            d = json.loads(deserialize_message(bytes(b), String).data)
        except Exception:                               # noqa: BLE001
            continue
        x, y = d.get('x'), d.get('y')
        if x is not None and y is not None and math.isfinite(x) and math.isfinite(y):
            if not trail or math.hypot(x - trail[-1][0], y - trail[-1][1]) > 0.05:
                trail.append((float(x), float(y)))
        st = str(d.get('state', '')).split()[0][:24]
        states[st] = states.get(st, 0) + 1
        if st == 'SCAN':
            scan_frames += 1
        g = d.get('goal')
        if isinstance(g, (list, tuple)) and len(g) >= 2:
            goal = (float(g[0]), float(g[1]))
        frame = d.get('odom_frame') or frame
        if d.get('escape_mode') == 'ESCAPE':
            esc_frames += 1
        dv = d.get('dist')
        if isinstance(dv, (int, float)) and math.isfinite(dv):
            if dist_start != dist_start:
                dist_start = float(dv)
            dist_end = float(dv)

    # GNSS 质量
    sats, hdop, nfix = [], [], 0
    for (b,) in cur.execute(
            'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp',
            (ids.get('/gnss/status', -1),)):
        try:
            g = json.loads(deserialize_message(bytes(b), String).data)
        except Exception:                               # noqa: BLE001
            continue
        nfix += 1
        if g.get('sats') is not None:
            sats.append(g['sats'])
        if g.get('hdop') is not None:
            hdop.append(g['hdop'])
    con.close()

    path = sum(math.hypot(trail[i][0] - trail[i - 1][0], trail[i][1] - trail[i - 1][1])
               for i in range(1, len(trail)))
    net = (math.hypot(trail[-1][0] - trail[0][0], trail[-1][1] - trail[0][1])
           if len(trail) > 1 else float('nan'))
    d_end = (math.hypot(trail[-1][0] - goal[0], trail[-1][1] - goal[1])
             if goal and trail else float('nan'))
    return {
        'bag': name,
        'duration_s': round(dur, 1),
        'messages': int(sum(counts.values())),
        'topics': len(counts),
        'frame': frame,
        'goal_xy_m': goal,
        'trail_n': len(trail),
        'path_m': round(path, 2),
        'net_m': round(net, 2),
        'dist_from_goal_end_m': round(d_end, 2),
        'states': states,
        'escape_frames': esc_frames,
        'scan_frames': scan_frames,
        'gnss_fixes': nfix,
        'gnss_sats_med': sorted(sats)[len(sats) // 2] if sats else None,
        'gnss_hdop_med': (sorted(hdop)[len(hdop) // 2] if hdop else None),
        'hz': {k: round(counts.get(k, 0) / dur, 2) if dur else 0.0 for k in (
            '/livox/lidar', '/livox/imu', '/a3d/body_odom', '/a3d/odometry',
            '/a3d/status', '/gnss/fix', '/a3d/local_map')},
    }


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('root', nargs='?',
                    default=os.path.expanduser('~/work_space_A3DE/bags'))
    ap.add_argument('--out', default=os.path.join(os.path.dirname(__file__), '..', 'data'))
    ap.add_argument('--prefix', default='a3d_20261217_')
    a = ap.parse_args()
    names = sorted(os.path.basename(p) for p in glob.glob(os.path.join(a.root, a.prefix + '*')))
    rows = [one_bag(a.root, n) for n in names if os.path.isfile(
        os.path.join(a.root, n, 'bag', 'metadata.yaml'))]
    os.makedirs(a.out, exist_ok=True)
    json.dump(rows, open(os.path.join(a.out, 'summary.json'), 'w'), indent=1,
              ensure_ascii=False)

    md = ['# 2026-12-17 五段实车 bag 指标（`analysis/summarize.py` 生成，勿手改）',
          '',
          '| bag | 时长 | 目标 ENU (m) | 到点距离 | 状态分布 | 轨迹长 / 净位移 | ESCAPE/SCAN 帧 | GNSS fix | 星 / hdop |',
          '| --- | ---: | --- | ---: | --- | --- | --- | ---: | --- |']
    for r in rows:
        st = ' / '.join(f'{k} {v}' for k, v in r['states'].items())
        g = r['goal_xy_m']
        gtxt = f'({g[0]:.2f}, {g[1]:.2f})' if g else '—'
        md.append(f"| {r['bag']} | {r['duration_s']} s | {gtxt} | {r['dist_from_goal_end_m']} m | "
                  f"{st} | {r['path_m']} / {r['net_m']} m | {r['escape_frames']} / {r['scan_frames']} | "
                  f"{r['gnss_fixes']} | {r['gnss_sats_med']} / {r['gnss_hdop_med']} |")
    md += ['', '说明：到点距离 = `状态` 报的 `dist` 末值（即末位姿到目标的 ENU 距离）；'
               '「净位移」= 轨迹首末点直线距离；`ESCAPE/SCAN 帧` = `escape_mode=ESCAPE` / `state=SCAN` 的帧数。']
    open(os.path.join(a.out, 'summary.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md))
    print(f'\n→ {a.out}/summary.json|md')


if __name__ == '__main__':
    main()
