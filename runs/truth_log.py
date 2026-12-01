#!/usr/bin/env python3
"""Record /odom_true and /lio/odometry side by side for one run.

    python3 runs/truth_log.py <out.csv>

Columns: stamp,src,x,y,z,yaw.  Started by run_one.sh when TRUTH_LOG is set.
"""
import math
import sys

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class TruthLog(Node):
    def __init__(self, path):
        super().__init__('truth_log')
        self.f = open(path, 'w')
        self.f.write('stamp,src,x,y,z,yaw\n')
        self.create_subscription(Odometry, '/odom_true',
                                 lambda m: self.cb(m, 'true'), 50)
        self.create_subscription(Odometry, '/lio/odometry',
                                 lambda m: self.cb(m, 'lio'), 50)

    def cb(self, msg, src):
        p = msg.pose.pose
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.f.write(f'{t:.4f},{src},{p.position.x:.4f},{p.position.y:.4f},'
                     f'{p.position.z:.4f},{yaw_of(p.orientation):.5f}\n')
        self.f.flush()


def main():
    rclpy.init()
    node = TruthLog(sys.argv[1])
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
