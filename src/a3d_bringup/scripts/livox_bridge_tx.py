#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板子端：把**已配准的全局点云**（FAST-LIO 的 /cloud_registered）发给 PC。

SLAM 与导航都在板子上跑，PC 只负责接收显示，所以默认发 world 系点云，
PC 端不需要任何配准算法（--mode raw 可改回发原始雷达帧）。

帧格式（小端）： [1B kind][4B 长度][payload]
    kind=2  已配准点云：N×3 个 float32（x y z，world 系）
    kind=0  原始 CustomMsg（--mode raw）
    kind=1  Imu（--mode raw）

    ros2 run a3d_bringup livox_bridge_tx.py --host 10.42.0.2 --port 9099

帧格式（小端）： [1B kind][4B payload 长度][payload]
    kind=0  livox_ros_driver2/msg/CustomMsg
    kind=1  sensor_msgs/msg/Imu
payload 就是 ROS 序列化字节，PC 端用 rclpy.serialization.deserialize_message 还原。

带宽提示：MID360s 点云约 400 KB/帧 × 10 Hz ≈ 4 MB/s（32 Mbps）。
WiFi 吃力时用 --rate-div 2/3 抽帧（FAST-LIO 在 PC 侧仍能跑，只是帧率降低）。
"""

import argparse
import json
import math
import socket
import struct
import sys
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Float32MultiArray, String
from sensor_msgs.msg import Imu, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformListener

try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:
    CustomMsg = None

KIND_LIDAR = 0
KIND_IMU = 1
KIND_POINTS = 2          # 已配准点云：直接是 float32 xyz 数组
KIND_MAP = 3             # 2D 栅格地图（nav_msgs/OccupancyGrid 压缩版）
KIND_NAV = 4             # 机器人位姿 + 规划路径
KIND_PANEL = 5           # A3D 面板：24 相位势场 + 状态机 + GNSS
HEADER = struct.Struct('<BI')


class BridgeTx(Node):
    def __init__(self, args):
        super().__init__('livox_bridge_tx')
        self.args = args
        self.sock = None
        self.queue = deque(maxlen=args.max_queue)
        self.sent_frames = 0
        self.sent_bytes = 0
        self.dropped = 0
        self.lidar_seen = 0
        self.last_connect_try = 0.0

        qos = qos_profile_sensor_data
        self.cloud_seen = 0
        if args.mode == 'cloud':
            self.create_subscription(PointCloud2, args.cloud_topic, self.on_cloud, qos)
            self.get_logger().info(f"发送已配准点云 {args.cloud_topic}（voxel={args.voxel} m）")
        else:
            if CustomMsg is not None:
                self.create_subscription(CustomMsg, args.lidar_topic, self.on_lidar, qos, raw=True)
            else:
                self.get_logger().error('没有 livox_ros_driver2，无法订阅点云')
            self.create_subscription(Imu, args.imu_topic, self.on_imu, qos, raw=True)

        # 2D 地图 + 位姿 + 路径（只在 cloud 模式下一起发，PC 端画俯视图）
        self.map_seen = 0
        self.last_map_send = 0.0
        self.path = np.zeros((0, 2), dtype=np.float32)
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        self.create_subscription(OccupancyGrid, args.map_topic, self.on_map, 1)
        self.create_subscription(Path, args.plan_topic, self.on_plan, 1)
        self.create_timer(0.5, self.send_nav)

        # A3D 面板（24 相位势场 / 状态机 / GNSS），2 Hz 打包成 JSON
        self.panel = {"sectors": [], "a3d_status": "", "gnss_status": "",
                      "gnss_fix": None}
        self.create_subscription(Float32MultiArray, '/a3d/sectors',
                                 self.on_sectors, 5)
        self.create_subscription(String, '/a3d/status', self.on_a3d_status, 10)
        self.create_subscription(String, '/gnss/status', self.on_gnss_status, 10)
        try:
            from sensor_msgs.msg import NavSatFix
            self.create_subscription(NavSatFix, '/gnss/fix', self.on_gnss_fix, 10)
        except ImportError:  # pragma: no cover
            pass
        self.create_timer(0.5, self.send_panel)

        self.create_timer(0.005, self.flush)      # 200 Hz 冲刷队列
        self.create_timer(5.0, self.report)
        self.get_logger().info(
            f"转发 {args.lidar_topic} + {args.imu_topic} → {args.host}:{args.port}"
            f"（rate_div={args.rate_div}）")

    # ------------------------------------------------------------ 订阅
    def on_cloud(self, msg: PointCloud2) -> None:
        self.cloud_seen += 1
        if self.args.rate_div > 1 and self.cloud_seen % self.args.rate_div:
            return
        try:
            pts = point_cloud2.read_points_numpy(
                msg, field_names=('x', 'y', 'z'), skip_nans=True)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"点云解析失败: {exc}", once=True)
            return
        if pts.size == 0:
            return
        arr = np.asarray(pts, dtype=np.float32)
        if self.args.voxel > 0:                      # 板上先抽稀，省带宽
            k = np.floor(arr / self.args.voxel).astype(np.int64)
            _, idx = np.unique(k, axis=0, return_index=True)
            arr = arr[idx]
        self.push(KIND_POINTS, np.ascontiguousarray(arr, dtype='<f4').tobytes())

    def on_map(self, msg: OccupancyGrid) -> None:
        now = time.time()
        if now - self.last_map_send < self.args.map_period:
            return
        self.last_map_send = now
        info = msg.info
        hdr = struct.pack('<HHfffI', info.width, info.height, info.resolution,
                          info.origin.position.x, info.origin.position.y,
                          int(now) & 0xFFFFFFFF)
        data = np.asarray(msg.data, dtype=np.int8).tobytes()
        self.push(KIND_MAP, hdr + data)

    def on_plan(self, msg: Path) -> None:
        if not msg.poses:
            self.path = np.zeros((0, 2), dtype=np.float32)
            return
        self.path = np.array([[p.pose.position.x, p.pose.position.y]
                              for p in msg.poses], dtype=np.float32)

    def send_nav(self) -> None:
        """位姿（map 系）+ 当前规划路径。"""
        if self.sock is None:
            return
        try:
            tf = self.tf_buf.lookup_transform(self.args.map_frame, self.args.base_frame,
                                              rclpy.time.Time())
        except Exception:  # noqa: BLE001 - TF 还没建立
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        n = int(self.path.shape[0])
        payload = struct.pack('<fff', float(t.x), float(t.y), float(yaw))
        payload += struct.pack('<I', n) + self.path.tobytes()
        self.push(KIND_NAV, payload)

    def on_sectors(self, msg: Float32MultiArray) -> None:
        self.panel["sectors"] = [round(float(x), 3) for x in msg.data]

    def on_a3d_status(self, msg: String) -> None:
        self.panel["a3d_status"] = msg.data[:200]

    def on_gnss_status(self, msg: String) -> None:
        self.panel["gnss_status"] = msg.data[:200]

    def on_gnss_fix(self, msg) -> None:
        if msg.status.status < 0 or (msg.latitude == 0.0 and msg.longitude == 0.0):
            return
        self.panel["gnss_fix"] = [round(msg.latitude, 7), round(msg.longitude, 7)]

    def send_panel(self) -> None:
        if self.sock is None:
            return
        payload = json.dumps(self.panel, ensure_ascii=False).encode()
        self.push(KIND_PANEL, payload)

    def on_lidar(self, data: bytes) -> None:
        self.lidar_seen += 1
        if self.args.rate_div > 1 and self.lidar_seen % self.args.rate_div:
            return
        self.push(KIND_LIDAR, data)

    def on_imu(self, data: bytes) -> None:
        self.push(KIND_IMU, data)

    def push(self, kind: int, data: bytes) -> None:
        if len(self.queue) >= self.queue.maxlen:
            self.dropped += 1
            return
        self.queue.append((kind, data))

    # ------------------------------------------------------------ 发送
    def connect(self) -> bool:
        now = time.monotonic()
        if now - self.last_connect_try < 2.0:
            return False
        self.last_connect_try = now
        try:
            s = socket.create_connection((self.args.host, self.args.port), timeout=3)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
            self.sock = s
            self.get_logger().info(f"已连接 PC {self.args.host}:{self.args.port}")
            return True
        except OSError as exc:
            self.get_logger().warn(f"连接失败（重试中）: {exc}", once=True)
            return False

    def flush(self) -> None:
        if not self.queue:
            return
        if self.sock is None and not self.connect():
            self.queue.clear()
            return
        try:
            while self.queue:
                kind, payload = self.queue.popleft()
                self.sock.sendall(HEADER.pack(kind, len(payload)) + payload)
                self.sent_frames += 1
                self.sent_bytes += len(payload) + HEADER.size
        except OSError as exc:
            self.get_logger().warn(f"发送中断，重连: {exc}")
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None
            self.queue.clear()

    def report(self) -> None:
        mb = self.sent_bytes / 1e6
        self.get_logger().info(
            f"已发 {self.sent_frames} 帧 / {mb:.1f} MB，丢 {self.dropped}")
        self.sent_bytes = 0

    def destroy_node(self) -> bool:
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        return super().destroy_node()


def main() -> int:
    ap = argparse.ArgumentParser(description='板子→PC 转发 livox 数据')
    ap.add_argument('--host', required=True, help='PC 的 IP')
    ap.add_argument('--port', type=int, default=9099)
    ap.add_argument('--mode', choices=['cloud', 'raw'], default='cloud',
                    help='cloud=发 FAST-LIO 已配准的 world 系点云（默认）；raw=发原始雷达帧')
    ap.add_argument('--cloud-topic', default='/cloud_registered')
    ap.add_argument('--map-topic', default='/map')
    ap.add_argument('--plan-topic', default='/plan')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--map-period', type=float, default=1.0,
                    help='地图最快多久发一次（秒）')
    ap.add_argument('--voxel', type=float, default=0.10,
                    help='板上点云抽稀体素（米），0=不抽稀')
    ap.add_argument('--lidar-topic', default='/livox/lidar')
    ap.add_argument('--imu-topic', default='/livox/imu')
    ap.add_argument('--rate-div', type=int, default=1,
                    help='点云抽帧：1=每帧都发，2=隔帧发（带宽减半）')
    ap.add_argument('--max-queue', type=int, default=20)
    a = ap.parse_args()

    rclpy.init(args=sys.argv)
    node = BridgeTx(a)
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
