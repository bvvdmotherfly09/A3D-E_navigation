#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A3D 里程计：GNSS + IMU 融合，GNSS 失效时退回 IMU + 履带里程计。

发布 ``/odom``（nav_msgs/Odometry）与 TF ``odom -> base_link``，供 a3d_node 使用。

数据源
-----
* ``/livox/imu``      IMU（200 Hz）：yaw 用陀螺 z 积分（启动静止 1 s 校准零偏）
* ``/gnss/fix``       GNSS（可选）：首帧定原点，之后给出局部 ENU 位置 + 航迹角
* ``/a3d/odom_cmd``   履带里程计（可选）：底盘执行动作后的位移/转角（std_msgs/Float64MultiArray: [d_m, d_theta_rad]）

工作模式（自动切换）
--------------------
* GNSS 有效（fix_status>=0 且 3 s 内有更新）: 位置用 GNSS，姿态用 IMU
* GNSS 失效                              : 位置/姿态都由 IMU + 履带里程计推算

参数
----
    imu_topic   /livox/imu
    gnss_topic  /gnss/fix
    wheel_topic /a3d/odom_cmd
    odom_topic  /odom
    frame_id    odom
    base_frame  base_link
    gnss_timeout  3.0      # GNSS 多久没更新算失效
    use_gnss       true
"""

import math
import time

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64MultiArray
from tf2_ros import TransformBroadcaster

try:
    from sensor_msgs.msg import NavSatStatus
except ImportError:  # pragma: no cover
    NavSatStatus = None

EARTH_R = 6378137.0


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


def wrap_pi(a: float) -> float:
    while a > math.pi:
        a -= 2.0 * math.pi
    while a < -math.pi:
        a += 2.0 * math.pi
    return a


class A3dOdom(Node):
    def __init__(self):
        super().__init__('a3d_odom')
        p = self.declare_parameter
        self.imu_topic = p('imu_topic', '/livox/imu').value
        self.gnss_topic = p('gnss_topic', '/gnss/fix').value
        self.wheel_topic = p('wheel_topic', '/a3d/odom_cmd').value
        self.odom_topic = p('odom_topic', '/odom').value
        self.frame_id = p('frame_id', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.gnss_timeout = float(p('gnss_timeout', 3.0).value)
        self.use_gnss = bool(p('use_gnss', True).value)
        self.publish_rate = float(p('publish_rate', 50.0).value)

        # 状态
        self.bias_z = 0.0
        self.bias_n = 0
        self.bias_sum = 0.0
        self.yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.v = 0.0
        self.w = 0.0
        self.last_imu_t = None
        self.last_stamp = None

        # GNSS
        self.gnss = None           # (lat, lon, status)
        self.gnss_t = 0.0
        self.origin = None         # 第一个有效 fix
        self.gnss_xy = None        # 局部 ENU

        self.odo_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.tf_bc = TransformBroadcaster(self)

        self.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
        self.create_subscription(NavSatFix, self.gnss_topic, self.on_gnss, 10)
        self.create_subscription(Float64MultiArray, self.wheel_topic,
                                 self.on_wheel, 50)
        # 没有真实轮速反馈时，用下发速度做死航推算（/cmd_vel）
        self.create_subscription(Twist, '/cmd_vel', self.on_cmd, 20)
        self.last_cmd_t = 0.0
        self.create_timer(1.0 / max(1.0, self.publish_rate), self.publish)

        self.get_logger().info(
            f'A3D 里程计：IMU={self.imu_topic} GNSS={self.gnss_topic}'
            f'（use_gnss={self.use_gnss}）履带={self.wheel_topic} → {self.odom_topic}')

    # ------------------------------------------------------------------ IMU
    def on_imu(self, msg: Imu) -> None:
        now = time.time()
        if self.last_imu_t is None:
            self.last_imu_t = now
            return
        dt = now - self.last_imu_t
        self.last_imu_t = now
        if dt <= 0 or dt > 0.2:
            return

        gz = msg.angular_velocity.z
        ax = msg.linear_acceleration.x
        # 启动前 1 秒认为静止，累计陀螺零偏
        if self.bias_n < 200:
            self.bias_sum += gz
            self.bias_n += 1
            self.bias_z = self.bias_sum / self.bias_n
            return

        rate = gz - self.bias_z
        self.w = rate
        self.yaw = wrap_pi(self.yaw + rate * dt)

        # 没有 GNSS 时：用 IMU 速度（对加速度积分会漂，只做短时兜底）
        if not self.gnss_ok():
            self.v += ax * dt * 0.05          # 很弱的补偿，靠履带里程计主导
            self.v *= 0.995

    # ----------------------------------------------------------------- GNSS
    def on_gnss(self, msg: NavSatFix) -> None:
        if not self.use_gnss:
            return
        alive = True
        if NavSatStatus is not None and hasattr(msg, 'status'):
            alive = msg.status.status >= NavSatStatus.STATUS_FIX
        if not alive or (msg.latitude == 0.0 and msg.longitude == 0.0):
            return
        self.gnss = (msg.latitude, msg.longitude)
        self.gnss_t = time.time()
        if self.origin is None:
            self.origin = (msg.latitude, msg.longitude)
            self.get_logger().info(
                f'GNSS 原点已设定: ({msg.latitude:.7f}, {msg.longitude:.7f})')
        lat0, lon0 = self.origin
        dn = (msg.latitude - lat0) * math.pi / 180.0 * EARTH_R
        de = ((msg.longitude - lon0) * math.pi / 180.0 * EARTH_R
              * math.cos(lat0 * math.pi / 180.0))
        self.gnss_xy = (de, dn)
        # GNSS 也能修正位置（缓慢拉回，避免跳变）
        self.x += (de - self.x) * 0.15
        self.y += (dn - self.y) * 0.15

    def gnss_ok(self) -> bool:
        return (self.use_gnss and self.gnss_xy is not None
                and (time.time() - self.gnss_t) < self.gnss_timeout)

    def on_cmd(self, msg: Twist) -> None:
        """按下发速度做短时死航推算（真实轮速反馈优先）。"""
        now = time.time()
        dt = now - self.last_cmd_t if self.last_cmd_t else 0.0
        self.last_cmd_t = now
        if not (0.0 < dt < 0.4):
            return
        v, w = msg.linear.x, msg.angular.z
        mid = self.yaw + 0.5 * w * dt
        self.x += v * dt * math.cos(mid)
        self.y += v * dt * math.sin(mid)
        self.yaw = wrap_pi(self.yaw + w * dt)
        self.v, self.w = v, w

    # ------------------------------------------------------- 履带里程计
    def on_wheel(self, msg: Float64MultiArray) -> None:
        """[d_forward(m), d_yaw(rad)] —— 底盘完成动作后的实际位移/转角。"""
        if len(msg.data) < 2:
            return
        d, dth = float(msg.data[0]), float(msg.data[1])
        mid = self.yaw + 0.5 * dth
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.yaw = wrap_pi(self.yaw + dth)
        self.v = d / 0.5 if abs(d) > 1e-6 else 0.0

    # ------------------------------------------------------------- 发布
    def publish(self) -> None:
        now = self.get_clock().now()
        if self.last_stamp is not None:
            dt = (now - self.last_stamp).nanoseconds / 1e9
        else:
            dt = 0.0
        self.last_stamp = now

        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id = self.frame_id
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation = yaw_to_quat(self.yaw)
        od.twist.twist.linear.x = self.v
        od.twist.twist.angular.z = self.w
        for i, var in enumerate((0.05, 0.05, 1e3, 1e3, 1e3, 0.5)):
            od.pose.covariance[i * 7] = var
        od.twist.covariance[0] = 0.05
        od.twist.covariance[35] = 0.1
        self.odo_pub.publish(od)

        tf = TransformStamped()
        tf.header.stamp = od.header.stamp
        tf.header.frame_id = self.frame_id
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = od.pose.pose.orientation
        self.tf_bc.sendTransform(tf)


def main() -> None:
    rclpy.init()
    node = A3dOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 正常退出，别打 traceback（见 a3d_node.main 注释）
        if type(exc).__name__ not in ('ExternalShutdownException', 'RCLError'):
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
