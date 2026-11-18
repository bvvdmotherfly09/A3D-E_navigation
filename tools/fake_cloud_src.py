#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""诊断用：造一份"和真机一样"的数据流，验证 板子→PC 链路。

发布：
  /cloud_registered  sensor_msgs/PointCloud2  10 Hz   （桥接 cloud 模式的数据源）
  /map               nav_msgs/OccupancyGrid   1  Hz
  /a3d/sectors       std_msgs/Float32MultiArray 2 Hz
  /a3d/status        std_msgs/String           2 Hz
  /gnss/status       std_msgs/String           2 Hz
  /gnss/fix          sensor_msgs/NavSatFix     1 Hz
"""
import math
import struct
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from std_msgs.msg import Float32MultiArray, String


def make_cloud(node, n=8000):
    """造一个绕原点一圈的点云（环形墙），坐标 world 系。"""
    rng = np.random.default_rng(7)
    ang = rng.uniform(0, 2 * math.pi, n)
    rad = rng.uniform(4.0, 6.0, n)
    z = rng.uniform(-0.2, 1.5, n)
    pts = np.stack([rad * np.cos(ang), rad * np.sin(ang), z], axis=1).astype(np.float32)

    msg = PointCloud2()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.height = 1
    msg.width = n
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = 12 * n
    msg.is_dense = True
    msg.data = pts.tobytes()
    return msg


def main() -> int:
    rclpy.init(args=sys.argv)
    node = rclpy.create_node('fake_cloud_src')
    log = node.get_logger()

    cloud_pub = node.create_publisher(PointCloud2, '/cloud_registered', qos_profile_sensor_data)
    map_pub = node.create_publisher(OccupancyGrid, '/map', 1)
    sec_pub = node.create_publisher(Float32MultiArray, '/a3d/sectors', 5)
    st_pub = node.create_publisher(String, '/a3d/status', 10)
    gnss_pub = node.create_publisher(String, '/gnss/status', 10)
    fix_pub = node.create_publisher(NavSatFix, '/gnss/fix', 10)

    n_cloud = [0]

    def on_cloud():
        cloud_pub.publish(make_cloud(node))
        n_cloud[0] += 1

    def on_map():
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.info.width, m.info.height = 60, 60
        m.info.resolution = 0.25
        m.info.origin.position.x = -7.5
        m.info.origin.position.y = -7.5
        m.data = [0] * (60 * 60)
        map_pub.publish(m)

    def on_panel():
        secs = Float32MultiArray()
        secs.data = [float(x) for x in range(24)]
        sec_pub.publish(secs)
        s = String(); s.data = 'state=NAVIGATE best=3 theta=+45.0deg vR=0.68 map=4561 icp=0.14'
        st_pub.publish(s)
        g = String(); g.data = 'fix=3 sats=18 hdop=0.8 alive=true'
        gnss_pub.publish(g)

    def on_fix():
        f = NavSatFix()
        f.status.status = 0
        f.latitude, f.longitude, f.altitude = 31.2304, 121.4737, 8.0
        fix_pub.publish(f)

    node.create_timer(0.1, on_cloud)
    node.create_timer(1.0, on_map)
    node.create_timer(0.5, on_panel)
    node.create_timer(1.0, on_fix)

    log.info('fake_cloud_src 已启动：/cloud_registered 10Hz + /map + 面板 + GNSS')
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass
    finally:
        log.info(f'共发点云 {n_cloud[0]} 帧')
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
