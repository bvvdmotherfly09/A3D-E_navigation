#!/usr/bin/env python3
"""Relay /livox/lidar/points (sensor frame) -> /livox/lidar/points_odom (odom frame).

Manual xyz transform (avoids tf2_sensor_msgs dtype assertion for Fortress clouds).
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
import tf2_ros


def quat_to_matrix(x, y, z, w):
    n = x * x + y * y + z * z + w * w
    if n < 1e-12:
        return np.eye(3)
    s = 2.0 / n
    xx, yy, zz = x * x * s, y * y * s, z * z * s
    xy, xz, yz = x * y * s, x * z * s, y * z * s
    wx, wy, wz = w * x * s, w * y * s, w * z * s
    return np.array([
        [1.0 - (yy + zz), xy - wz, xz + wy],
        [xy + wz, 1.0 - (xx + zz), yz - wx],
        [xz - wy, yz + wx, 1.0 - (xx + yy)],
    ])


class CloudToOdom(Node):
    def __init__(self):
        super().__init__('cloud_to_odom')
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.sub = self.create_subscription(
            PointCloud2, '/livox/lidar/points', self.cb, qos_profile_sensor_data)
        self.pub = self.create_publisher(PointCloud2, '/livox/lidar/points_odom', 10)
        self.fail = 0
        self.warned = 0

    def cb(self, msg):
        try:
            tr = self.tf_buffer.lookup_transform('odom', msg.header.frame_id, Time())
        except Exception as exc:
            self.fail += 1
            if self.fail % 20 == 1:
                self.get_logger().warn(f'tf odom<-{msg.header.frame_id}: {exc}')
            return
        offsets = {}
        for f in msg.fields:
            if f.name in ('x', 'y', 'z'):
                offsets[f.name] = f.offset
        if set(offsets) != {'x', 'y', 'z'}:
            return
        dt = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [offsets['x'], offsets['y'], offsets['z']],
            'itemsize': msg.point_step,
        })
        arr = np.frombuffer(msg.data, dtype=dt)
        xyz = np.stack([arr['x'], arr['y'], arr['z']], axis=1).astype(np.float64)
        valid = np.isfinite(xyz).all(axis=1)
        xyz = xyz[valid]
        if xyz.shape[0] == 0:
            return
        t = tr.transform.translation
        q = tr.transform.rotation
        rot = quat_to_matrix(q.x, q.y, q.z, q.w)
        out = xyz @ rot.T + np.array([t.x, t.y, t.z])
        cloud = point_cloud2.create_cloud_xyz32(msg.header, out.astype(np.float32))
        cloud.header.frame_id = 'odom'
        self.pub.publish(cloud)


def main():
    rclpy.init()
    node = CloudToOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
