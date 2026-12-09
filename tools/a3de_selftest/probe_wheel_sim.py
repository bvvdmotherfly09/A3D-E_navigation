#!/usr/bin/env python3
"""编码器里程计的纯软件闭环探针（不需要雷达/底盘）。

链路：本探针发 /a3d/motion_setpoint → lower_bridge（transport=sim，发 T 轮询）
      → lower_emulator（按固件格式回 TELEM）→ lower_bridge 算出
      /a3d/odom_cmd → a3d_odom（use_wheel=true）→ /a3d/body_odom

判据：v=0.2 m/s 跑 3 s，`/a3d/body_odom` 的 x 应 ≈0.6 m；
      `/a3d/odom_cmd` 的 d 应恒为正；`a3d_odom` 的 cmd_src 应为 wheel。
用法：``probe_wheel_sim.py [seconds]``
"""
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float64MultiArray, String

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 4.0
V = 0.2

rclpy.init()
node = Node('wheel_sim_probe')
state = {'d': [], 'odyaw': [], 'x': 0.0, 'y': 0.0, 'n_odom': 0,
         'status': '', 'wheel_n': 0}
pub_sp = node.create_publisher(Twist, '/a3d/motion_setpoint', 10)


def on_wheel(msg):
    state['wheel_n'] += 1
    if len(msg.data) >= 2:
        state['d'].append(float(msg.data[0]))
        state['odyaw'].append(float(msg.data[1]))


def on_odom(msg):
    state['n_odom'] += 1
    p = msg.pose.pose.position
    state['x'], state['y'] = float(p.x), float(p.y)
    q = msg.pose.pose.orientation
    state['odyaw'].append(0.0)
    state['_yaw'] = math.atan2(2.0 * (q.w * q.z), 1.0 - 2.0 * q.z * q.z)


def on_status(msg):
    state['status'] = msg.data


node.create_subscription(Float64MultiArray, '/a3d/odom_cmd', on_wheel, 20)
node.create_subscription(Odometry, '/a3d/body_odom', on_odom, 20)
node.create_subscription(String, '/odom/status', on_status, 10)

cmd = Twist()
cmd.linear.x = V
end = time.time() + DUR
next_pub = 0.0
while time.time() < end:
    if time.time() >= next_pub:
        pub_sp.publish(cmd)
        next_pub = time.time() + 0.05
    rclpy.spin_once(node, timeout_sec=0.02)

# 停车
stop = Twist()
for _ in range(10):
    pub_sp.publish(stop)
    rclpy.spin_once(node, timeout_sec=0.02)

ds = state['d']
print('odom_cmd samples=%d odom samples=%d' % (state['wheel_n'], state['n_odom']))
if ds:
    print('d: n=%d min=%+.5f max=%+.5f sum=%+.4f (expect ~%.2f)'
          % (len(ds), min(ds), max(ds), sum(ds), V * DUR))
else:
    print('d: NO /a3d/odom_cmd —— 编码器通路没通')
print('body_odom x=%.3f y=%.3f yaw=%.4f (expect x≈%.2f)'
      % (state['x'], state['y'], state.get('_yaw', float('nan')), V * DUR))
if state['status']:
    j = json.loads(state['status'])
    print('odom status: cmd_src=%s wheel_fresh=%s wheel_samples=%s '
          'cmd_fallbacks=%s' % (j.get('cmd_src'), j.get('odom', {}).get('wheel_fresh'),
                                j.get('odom', {}).get('wheel_samples'),
                                j.get('odom', {}).get('cmd_fallbacks')))
node.destroy_node()
rclpy.shutdown()
