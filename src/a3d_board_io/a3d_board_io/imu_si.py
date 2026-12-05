"""把 Lebov Mid-360 的 IMU 加速度从 g 换成 m/s^2（`/livox/imu` → `/livox/imu_si`）。

为什么必须做
------------
板上实测（`bags/a3d_20261130_144606`，3000 条 `/livox/imu`）：
    |a| 均值 = 1.006，a 均值向量 = (-0.091, 0.002, 0.989)
即加速度是 **g 单位**。而 FAST-LIO 的静态初始化门限是
    if (fabs(cur_acc.norm() - G_m_s2) > 0.8) continue;      // IMU_Processing.hpp
喂 g 单位样本时一个都进不去 → `mean_acc` 永远算不出来 → `imu_need_init_` 永真
→ LIO 不出任何位姿（日志里只有 `No point, skip this scan!`）。

陀螺不需要缩放：实测 3 次自愈自转的 ∫gyro_z dt ≈ 1055° ≈ 3×360°，确认是 rad/s。

做法上故意用"中继"而不是改 C++：这样 Host 的算法文件保持逐字节不变，
只需要把 `lio_real.yaml` 的 `imu_topic` 指到 `/livox/imu_si`。
"""
from __future__ import annotations

import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import Imu

G = 9.80665


class ImuSi(Node):
    def __init__(self) -> None:
        super().__init__('a3d_imu_si')
        self.scale = float(self.declare_parameter('acc_scale', G).value)
        self.in_topic = str(self.declare_parameter('in_topic', '/livox/imu').value)
        self.out_topic = str(self.declare_parameter('out_topic', '/livox/imu_si').value)
        # ★ 输出必须是 RELIABLE：FAST-LIO 用默认 QoS（reliable）订阅 IMU，
        #   发 BEST_EFFORT 会报 "incompatible policy: RELIABILITY" 然后**一条都收不到**
        #   （本机实测踩过）。输入保持传感器侧的 best-effort。
        out_qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE,
                             history=HistoryPolicy.KEEP_LAST)
        in_qos = QoSProfile(depth=200, reliability=ReliabilityPolicy.BEST_EFFORT,
                            durability=DurabilityPolicy.VOLATILE,
                            history=HistoryPolicy.KEEP_LAST)
        self.pub = self.create_publisher(Imu, self.out_topic, out_qos)
        self.sub = self.create_subscription(Imu, self.in_topic, self.cb, in_qos)
        self.n = 0
        self.get_logger().info(
            f'IMU 加速度缩放 {self.scale:.5f}: {self.in_topic} (g) -> {self.out_topic} (m/s^2)')

    def cb(self, msg: Imu) -> None:
        a = msg.linear_acceleration
        a.x *= self.scale
        a.y *= self.scale
        a.z *= self.scale
        self.pub.publish(msg)
        self.n += 1
        if self.n % 2000 == 0:            # 约每 10 s 一次
            self.get_logger().info(
                f'#{self.n} |a|={math_sqrt(a):.2f} m/s^2')


def math_sqrt(a) -> float:
    return (a.x * a.x + a.y * a.y + a.z * a.z) ** 0.5


def main() -> None:
    rclpy.init()
    node = ImuSi()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
