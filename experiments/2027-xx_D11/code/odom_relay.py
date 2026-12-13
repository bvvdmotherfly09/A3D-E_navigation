#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Publish /odom_true re-expressed in the spawn frame (origin at spawn, yaw 0 = spawn heading).

This keeps the A3D planner's historical assumption (odom origin at the start pose, robot
facing +x) while the simulation still provides ground-truth motion (TrackedVehicle /odom
drifts badly once the real DART 6.13 traction is active).
"""
import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class OdomRelay(Node):
    def __init__(self):
        super().__init__('odom_relay')
        self.sx = float(self.declare_parameter('spawn_x', 0.0).value)
        self.sy = float(self.declare_parameter('spawn_y', 0.0).value)
        self.yaw0 = float(self.declare_parameter('spawn_yaw', 1.57079632679).value)
        self.pub = self.create_publisher(Odometry, '/odom_rel', 10)
        self.create_subscription(Odometry, '/odom_true', self.cb, 20)

    def cb(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        dx = p.x - self.sx
        dy = p.y - self.sy
        c, s = math.cos(-self.yaw0), math.sin(-self.yaw0)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        ryaw = wrap(yaw - self.yaw0)
        out = Odometry()
        out.header = msg.header
        out.header.frame_id = 'odom'
        out.child_frame_id = 'base_link'
        out.pose.pose.position.x = rx
        out.pose.pose.position.y = ry
        out.pose.pose.position.z = 0.0
        out.pose.pose.orientation.z = math.sin(ryaw * 0.5)
        out.pose.pose.orientation.w = math.cos(ryaw * 0.5)
        out.twist = msg.twist
        self.pub.publish(out)


def main():
    rclpy.init()
    node = OdomRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
