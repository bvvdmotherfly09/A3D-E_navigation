#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Print one /odom_true position as 'x y' (for D1 ground-truth scoring)."""
import sys
import time

import rclpy
from nav_msgs.msg import Odometry

rclpy.init()
node = rclpy.create_node('read_odom_true')
holder = {}


def cb(msg):
    holder['m'] = msg


node.create_subscription(Odometry, '/odom_true', cb, 10)
t0 = time.time()
while 'm' not in holder and time.time() - t0 < 6.0:
    rclpy.spin_once(node, timeout_sec=0.2)
if 'm' in holder:
    p = holder['m'].pose.pose.position
    print('%.3f %.3f' % (p.x, p.y))
else:
    print('')
node.destroy_node()
rclpy.shutdown()
sys.exit(0)
