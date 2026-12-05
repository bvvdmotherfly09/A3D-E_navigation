"""发热身用的"完全静止场景"：/livox/lidar + /livox/imu 同时灌合成数据。

为什么需要它
------------
1. FAST-LIO 的 IMU 初始化只接受 `|ω|<0.05 rad/s`、`|‖a‖−9.81|<0.8` 的样本；
2. 而初始化的**推进是由雷达帧回调驱动的**（`imu_cbk` 只攒样本，`Process()` 在
   每帧点云里才跑），所以光灌静止 IMU 不够，必须同时有点云帧。

本机实测：板上 bag 里即使机器人"没在走"，`|ω|` 中位数也有 0.22–0.52 rad/s
（履带怠速振动 + 自愈自转），10 s 窗口门限通过率只有 0–27% —— 直接拿 bag 喂 LIO，
初始化成不成是**彩票**（同一段 bag 实测 3 次里成 1–2 次）。

所以自检先用本脚本灌 6–8 s "完全静止的地面"，把初始化喂过去，再切到真实 bag。
这与实车规程一致：**上电后必须让车完全静止**再起步。

单位与坐标系
------------
* 加速度用 **g**（跟 Livox 驱动一致；中继 `a3d_imu_si` 会乘 9.80665）
* 地面在雷达下方 195 mm（`/livox_frame` 系），与实车安装一致
"""
from __future__ import annotations

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

# Humble 的 create_cloud 要 PointField 对象（字符串写法是更新版本才有）
FIELDS = [
    PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
    PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
    PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
]


class FakeStaticScene(Node):
    def __init__(self) -> None:
        super().__init__('a3de_fake_static_scene')
        self.lidar_topic = str(self.declare_parameter('lidar_topic', '/livox/lidar').value)
        self.imu_topic = str(self.declare_parameter('imu_topic', '/livox/imu').value)
        self.lidar_hz = float(self.declare_parameter('lidar_hz', 10.0).value)
        self.imu_hz = float(self.declare_parameter('imu_hz', 200.0).value)
        self.ground_z = float(self.declare_parameter('ground_z', -0.195).value)
        # 关键：时间戳必须与后面要放的 bag **单调衔接**。若这里用"当前时钟"，
        # 切到 bag（几小时甚至几天前录的）时时间倒流，FAST-LIO 的时间线会乱掉、
        # 直接不再出位姿。所以从 start_stamp 起排；start_stamp 给 bag 首帧之前。
        self.start_stamp = float(self.declare_parameter('start_stamp', 0.0).value)
        self._stamp = self.start_stamp if self.start_stamp > 0.0 else None
        self._dt_step = 0.0

        qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        self.lidar_pub = self.create_publisher(PointCloud2, self.lidar_topic, qos)
        self.imu_pub = self.create_publisher(Imu, self.imu_topic, qos)

        # 一块 1–10 m 的同心圆地面（3000 点），足够 LIO 建初始地图
        self.points = []
        n_ring, n_az = 30, 100
        for i in range(n_ring):
            r = 1.0 + 9.0 * i / (n_ring - 1)
            for j in range(n_az):
                a = 2.0 * math.pi * j / n_az
                self.points.append((r * math.cos(a), r * math.sin(a),
                                    self.ground_z, 50.0))

        self.create_timer(1.0 / self.lidar_hz, self.tick_lidar)
        self.create_timer(1.0 / self.imu_hz, self.tick_imu)
        self.get_logger().info(
            f'静止场景热身：{self.lidar_topic} {self.lidar_hz:.0f} Hz × {len(self.points)} 点，'
            f'{self.imu_topic} {self.imu_hz:.0f} Hz（acc=+1 g）')

    def _now_stamp(self) -> float:
        if self._stamp is None:                    # 没给 start_stamp：退回墙钟
            return self.get_clock().now().nanoseconds * 1e-9
        self._stamp += 1.0 / self.lidar_hz
        return self._stamp

    def _to_msg(self, sec: float):
        from builtin_interfaces.msg import Time
        t = Time()
        t.sec = int(sec)
        t.nanosec = int(round((sec - int(sec)) * 1e9)) % 1000000000
        return t

    def tick_lidar(self) -> None:
        h = Header()
        h.stamp = self._to_msg(self._now_stamp())
        h.frame_id = 'livox_frame'
        self.lidar_pub.publish(
            point_cloud2.create_cloud(h, FIELDS, self.points))

    def tick_imu(self) -> None:
        m = Imu()
        if self._stamp is None:
            m.header.stamp = self.get_clock().now().to_msg()
        else:                                      # 跟着雷达的时间轴走
            m.header.stamp = self._to_msg(self._stamp)
        m.header.frame_id = 'livox_frame'
        m.orientation.w = 1.0
        m.linear_acceleration.z = 1.0          # g 单位
        self.imu_pub.publish(m)


def main() -> None:
    rclpy.init()
    node = FakeStaticScene()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
