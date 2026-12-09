#!/usr/bin/env python3
"""V3 离线冒烟的探针：数 /a3d/status、/a3d/odometry、/a3d/local_map。

必须**先于** bag 回放启动（bag 只有 4.3 s，回放完再订阅什么都收不到）。
用法：``probe_v3_smoke.py [seconds]``
"""
import json
import sys
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 24.0

rclpy.init()
node = Node('v3_smoke_probe')
sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
c = {'status': 0, 'odom': 0, 'map': 0, 'last': '', 'pose': None, 'pts': []}


def on_status(msg):
    c['status'] += 1
    c['last'] = msg.data


def on_odom(msg):
    c['odom'] += 1
    p = msg.pose.pose.position
    c['pose'] = (float(p.x), float(p.y))


def on_map(msg):
    c['map'] += 1
    c['pts'].append(int(msg.width) * int(msg.height))


node.create_subscription(String, '/a3d/status', on_status, 10)
node.create_subscription(Odometry, '/a3d/odometry', on_odom, 10)
node.create_subscription(PointCloud2, '/a3d/local_map', on_map, sensor_qos)

end = time.time() + DUR
while time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.05)

print('status=%d odometry=%d local_map=%d' % (c['status'], c['odom'], c['map']))
if c['pts']:
    print('local_map points: max=%d min=%d n=%d'
          % (max(c['pts']), min(c['pts']), len(c['pts'])))
pose = None if c['pose'] is None else tuple(round(v, 3) for v in c['pose'])
print('pose=%s' % (pose,))
if c['last']:
    j = json.loads(c['last'])
    keys = ['state', 'source', 'dist', 'theta', 'v_ratio', 'valid_cells',
            'map_points', 'gnss_ready', 'x', 'y', 'yaw']
    print('status: %s' % {k: j.get(k) for k in keys if k in j})
node.destroy_node()
rclpy.shutdown()
