#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""PC 端：接收开发板转发来的 livox 数据，还原成 ROS 2 话题。

    python3 livox_bridge_rx.py --port 9099
    # 板子侧对应：
    ros2 run a3d_bringup livox_bridge_tx.py --host <PC的IP> --port 9099

还原后的话题与直连雷达完全一致，因此 PC 上可以：
    ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false
    python3 webui_pc.py            # 网页看状态 + 3D 点云
    python3 save_cloud.py ...      # 存 PCD

依赖：ROS 2 + livox_ros_driver2（只为 CustomMsg 类型）+ sensor_msgs。
"""

import argparse
import socket
import struct
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu

try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:
    CustomMsg = None

KIND_LIDAR = 0
KIND_IMU = 1
HEADER = struct.Struct('<BI')


class BridgeRx(Node):
    def __init__(self, args):
        super().__init__('livox_bridge_rx')
        self.args = args
        self.lidar = None
        self.imu = None
        if CustomMsg is None:
            self.get_logger().error(
                '没有 livox_ros_driver2：先 source 编好的工作空间（只为 CustomMsg 类型）')
        else:
            self.lidar = self.create_publisher(CustomMsg, args.lidar_topic, 10)
        self.imu = self.create_publisher(Imu, args.imu_topic, 10)

        self.n_lidar = 0
        self.n_imu = 0
        self.bytes_rx = 0
        self.connected = False
        self.create_timer(5.0, self.report)

        threading.Thread(target=self.server_loop, daemon=True).start()

    # ------------------------------------------------------------ 网络
    def server_loop(self) -> None:
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind((self.args.bind, self.args.port))
        srv.listen(1)
        self.get_logger().info(f"监听 {self.args.bind}:{self.args.port}，等板子连接…")
        while rclpy.ok():
            conn, addr = srv.accept()
            conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.get_logger().info(f"板子已连接：{addr[0]}:{addr[1]}")
            self.connected = True
            try:
                self.serve(conn)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f"连接异常：{exc}")
            finally:
                self.connected = False
                try:
                    conn.close()
                except OSError:
                    pass
                self.get_logger().warn("板子断开，继续等待…")

    def serve(self, conn: socket.socket) -> None:
        buf = b''
        while rclpy.ok():
            chunk = conn.recv(1 << 20)
            if not chunk:
                return
            buf += chunk
            self.bytes_rx += len(chunk)
            while len(buf) >= HEADER.size:
                kind, length = HEADER.unpack_from(buf, 0)
                total = HEADER.size + length
                if len(buf) < total:
                    break
                payload = buf[HEADER.size:total]
                buf = buf[total:]
                self.on_frame(kind, payload)

    def on_frame(self, kind: int, payload: bytes) -> None:
        try:
            if kind == KIND_LIDAR and self.lidar is not None:
                msg = deserialize_message(payload, CustomMsg)
                self.lidar.publish(msg)
                self.n_lidar += 1
            elif kind == KIND_IMU:
                msg = deserialize_message(payload, Imu)
                self.imu.publish(msg)
                self.n_imu += 1
        except Exception as exc:  # noqa: BLE001
            self.get_logger().debug(f"反序列化失败 kind={kind}: {exc}")

    def report(self) -> None:
        self.get_logger().info(
            f"lidar {self.n_lidar} 帧 / imu {self.n_imu} 条 / "
            f"{self.bytes_rx / 1e6:.1f} MB (5s)"
            + ('' if self.connected else '  [板子未连接]'))
        self.n_lidar = self.n_imu = 0
        self.bytes_rx = 0


def main() -> int:
    ap = argparse.ArgumentParser(description='PC 端接收板子转发的 livox 数据')
    ap.add_argument('--port', type=int, default=9099)
    ap.add_argument('--bind', default='0.0.0.0')
    ap.add_argument('--lidar-topic', default='/livox/lidar')
    ap.add_argument('--imu-topic', default='/livox/imu')
    a = ap.parse_args()

    rclpy.init()
    node = BridgeRx(a)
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
