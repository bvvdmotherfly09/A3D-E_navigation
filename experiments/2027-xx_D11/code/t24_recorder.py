#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""T-24 per-run recorder: true pose + commanded velocity at ~10 Hz -> run.csv.

Columns: wall_t, sim_t, x, y, z, roll_deg, pitch_deg, yaw_deg, v_cmd, w_cmd
(the pose comes from /odom_true, i.e. the world-truth publisher).
"""
import argparse
import csv
import math
import os
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from rclpy.qos import qos_profile_sensor_data
try:
    from sensor_msgs_py import point_cloud2
except ImportError:  # noqa: BLE001
    from sensor_msgs import point_cloud2


class Recorder(Node):
    def __init__(self, path):
        super().__init__('t24_recorder')
        self.path = path
        self.csv_handle = open(path, 'w', encoding='utf-8', newline='')
        self.writer = csv.writer(self.csv_handle)
        self.writer.writerow(['wall_t', 'sim_t', 'x', 'y', 'z', 'roll_deg', 'pitch_deg',
                              'yaw_deg', 'v_cmd', 'w_cmd', 'min_range_fwd', 'min_range_all'])
        self.pose = None
        self.sim_t = 0.0
        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.min_fwd = -1.0
        self.min_all = -1.0
        self.t0 = time.time()
        self.create_subscription(Odometry, '/odom_true', self.on_odom, 20)
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
        self.create_subscription(PointCloud2, '/livox/lidar/points_raw', self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def on_cloud(self, msg):
        try:
            data = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            raw = __import__('numpy').asarray(list(data))
        except Exception:  # noqa: BLE001
            return
        if raw.size == 0:
            return
        import numpy as np
        if raw.dtype.names:
            xyz = np.stack([raw[name] for name in ('x', 'y', 'z')], axis=1).astype(float)
        else:
            xyz = raw[:, :3].astype(float)
        keep = (xyz[:, 2] >= -0.30) & (xyz[:, 2] <= 1.20)
        xyz = xyz[keep]
        if xyz.shape[0] == 0:
            return
        ranges = np.hypot(xyz[:, 0], xyz[:, 1])
        valid = ranges > 0.10  # drop pure self-returns from the robot body
        if not valid.any():
            return
        xyz = xyz[valid]
        ranges = ranges[valid]
        forward = np.abs(np.arctan2(xyz[:, 1], xyz[:, 0])) <= np.radians(30.0)
        self.min_all = float(ranges.min())
        self.min_fwd = float(ranges[forward].min()) if forward.any() else -1.0

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        sinr = 2.0 * (q.w * q.x + q.y * q.z)
        cosr = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        roll = math.atan2(sinr, cosr)
        pitch = math.asin(max(-1.0, min(1.0, 2.0 * (q.w * q.y - q.z * q.x))))
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny, cosy)
        self.pose = (p.x, p.y, p.z, math.degrees(roll), math.degrees(pitch), math.degrees(yaw))
        self.sim_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def on_cmd(self, msg):
        self.v_cmd = msg.linear.x
        self.w_cmd = msg.angular.z

    def tick(self):
        if self.pose is None:
            return
        x, y, z, roll, pitch, yaw = self.pose
        self.writer.writerow(['%.3f' % (time.time() - self.t0), '%.3f' % self.sim_t,
                              '%.4f' % x, '%.4f' % y, '%.4f' % z,
                              '%.2f' % roll, '%.2f' % pitch, '%.2f' % yaw,
                              '%.4f' % self.v_cmd, '%.4f' % self.w_cmd,
                              '%.3f' % self.min_fwd, '%.3f' % self.min_all])
        self.csv_handle.flush()


def main(argv=None):
    parser = argparse.ArgumentParser()
    parser.add_argument('path')
    args = parser.parse_args(argv)
    rclpy.init()
    node = Recorder(args.path)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.csv_handle.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == '__main__':
    main()
