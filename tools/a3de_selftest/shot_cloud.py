#!/usr/bin/env python3
"""把 `/a3d/local_map` 裁一下再发出来，专供论文截图用。

为什么要裁：户外 2.5D 图里混着树冠/天空/桥下的极端点（实测 z 从 −31 到 +47 m），
直接显示会把视角撑爆、点云也糊成一团。截图的图注里写明裁剪范围即可。

    shot_cloud.py --z-min -1.0 --z-max 4.0 --radius 25
    # 订阅 /a3d/local_map → 发布 /a3d/shot_cloud（同坐标系、2 Hz）
"""
from __future__ import annotations

import argparse

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                       HistoryPolicy)
from sensor_msgs.msg import PointCloud2


def _xyz(msg: PointCloud2) -> np.ndarray:
    n = int(msg.width) * int(msg.height)
    if n == 0 or not msg.data:
        return np.empty((0, 3), dtype=np.float32)
    off = {f.name: f.offset for f in msg.fields}
    if not {'x', 'y', 'z'} <= set(off):
        return np.empty((0, 3), dtype=np.float32)
    step = int(msg.point_step)
    cols = [np.ndarray((n,), dtype=np.float32, buffer=msg.data,
                       offset=off[a], strides=(step,)) for a in 'xyz']
    pts = np.stack(cols, axis=1)
    return pts[np.isfinite(pts).all(axis=1)]


class ShotCloud(Node):
    def __init__(self, a):
        super().__init__('a3d_shot_cloud')
        self.a = a
        self.pub = self.create_publisher(PointCloud2, a.out, 5)
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, a.topic, self.on_cloud, qos)
        self.n_in = self.n_out = 0
        self.get_logger().info(
            f'shot_cloud: {a.topic} → {a.out}  裁 z∈[{a.z_min:g},{a.z_max:g}] '
            f'r≤{a.radius:g} m')

    def on_cloud(self, msg: PointCloud2) -> None:
        pts = _xyz(msg)
        self.n_in = len(pts)
        if self.a.radius > 0:
            pts = pts[np.hypot(pts[:, 0], pts[:, 1]) <= self.a.radius]
        if self.a.z_max > self.a.z_min:
            pts = pts[(pts[:, 2] >= self.a.z_min) & (pts[:, 2] <= self.a.z_max)]
        self.n_out = len(pts)
        out = PointCloud2()
        out.header = msg.header
        out.height = 1
        out.width = int(len(pts))
        out.fields = msg.fields[:3]
        out.is_bigendian = False
        out.point_step = 12
        out.row_step = 12 * out.width
        out.is_dense = True
        out.data = np.ascontiguousarray(pts, dtype='<f4').tobytes()
        self.pub.publish(out)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description='截图用点云裁剪')
    ap.add_argument('--topic', default='/a3d/local_map')
    ap.add_argument('--out', default='/a3d/shot_cloud')
    ap.add_argument('--z-min', type=float, default=-1.0)
    ap.add_argument('--z-max', type=float, default=4.0)
    ap.add_argument('--radius', type=float, default=25.0)
    a = ap.parse_args(argv)
    rclpy.init()
    node = ShotCloud(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:                       # noqa: BLE001
            pass
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
