#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把累积点云保存成 PCD（体素去重，内存可控）。机器人和 PC 都能用。

用法：
    ros2 run a3d_bringup save_cloud.py                          # 存 /cloud_registered
    ros2 run a3d_bringup save_cloud.py --topic /Laser_map --voxel 0.2
    ros2 run a3d_bringup save_cloud.py --save-every 30 --out ~/map.pcd

默认每 30 秒落盘一次，Ctrl-C 时再存一次。体素去重保证长时间运行内存不爆。
"""

import argparse
import os
import struct
import sys
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2


def write_pcd(path: str, xyz: np.ndarray) -> None:
    """写二进制 PCD（x y z float32）。"""
    xyz = np.ascontiguousarray(xyz, dtype='<f4')
    n = xyz.shape[0]
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z\n"
        "SIZE 4 4 4\n"
        "TYPE F F F\n"
        "COUNT 1 1 1\n"
        f"WIDTH {n}\n"
        "HEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {n}\n"
        "DATA binary\n"
    )
    tmp = path + ".tmp"
    with open(tmp, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(xyz.tobytes())
    os.replace(tmp, path)


class CloudSaver(Node):
    def __init__(self, args):
        super().__init__('save_cloud')
        self.args = args
        self.voxel = float(args.voxel)
        self.chunks: list[np.ndarray] = []
        self.n_in = 0
        self.n_vox = 0
        self.last_save = time.time()
        self.frames = 0
        self.create_subscription(PointCloud2, args.topic, self.cb,
                                 qos_profile_sensor_data)
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f"累积 {args.topic} → {args.out}  voxel={self.voxel}m "
            f"每 {args.save_every}s 落盘（Ctrl-C 结束并存盘）")

    def cb(self, msg: PointCloud2) -> None:
        self.frames += 1
        if self.frames % max(1, self.args.rate_div) != 0:
            return
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"解析点云失败: {exc}") if self.frames < 5 else None
            return
        if pts.size == 0:
            return
        self.chunks.append(np.asarray(pts, dtype=np.float32))
        self.n_in += pts.shape[0]
        if time.time() - self.last_save >= self.args.save_every:
            self.save()

    def merged(self) -> np.ndarray:
        if not self.chunks:
            return np.zeros((0, 3), dtype=np.float32)
        pts = np.concatenate(self.chunks, axis=0)
        # 体素去重：按体素坐标取唯一值
        keys = np.floor(pts / self.voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        out = pts[idx]
        self.n_vox = out.shape[0]
        return out

    def save(self) -> None:
        if not self.chunks:
            return
        t0 = time.time()
        pts = self.merged()
        if pts.shape[0] == 0:
            return
        write_pcd(self.args.out, pts)
        self.last_save = time.time()
        self.chunks = [pts]          # 用去重后的点继续累积，控制内存
        self.get_logger().info(
            f"已保存 {self.args.out}: {pts.shape[0]} 点"
            f"（累计输入 {self.n_in}，去重 {time.time()-t0:.2f}s）")

    def report(self) -> None:
        if self.chunks:
            self.get_logger().info(
                f"累积中：帧 {self.frames}，输入点 {self.n_in}")

    def destroy_node(self) -> bool:
        try:
            self.save()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main() -> int:
    ap = argparse.ArgumentParser(description='累积点云存 PCD')
    ap.add_argument('--topic', default='/cloud_registered')
    ap.add_argument('--voxel', type=float, default=0.1, help='去重体素边长（米）')
    ap.add_argument('--out', default='map.pcd')
    ap.add_argument('--save-every', type=float, default=30.0, help='多少秒落盘一次')
    ap.add_argument('--rate-div', type=int, default=2, help='每 N 帧取 1 帧')
    a = ap.parse_args()
    a.out = os.path.expanduser(a.out)

    rclpy.init(args=sys.argv)
    node = CloudSaver(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
