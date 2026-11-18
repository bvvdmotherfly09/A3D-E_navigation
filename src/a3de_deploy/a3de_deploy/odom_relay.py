#!/usr/bin/env python3
"""Command-level odometry for the A3D-E vehicle.

Why this node exists
--------------------
A3D needs ``/odom``: a body twist (and, for RViz, a pose) in a fixed frame.
The STM32 lower controller speaks an action protocol over UART1 and does not
publish odometry, so this relay integrates the *commanded* setpoint together
with the Livox IMU heading:

    v, w   <- /a3d/motion_setpoint  (what the planner asked for)
    yaw    <- /livox/imu            (the only absolute-ish heading available)
    x, y   <- midpoint integration

That is dead reckoning and it drifts (track slip, no lateral velocity).  It is
deliberately isolated here: when the chassis exposes wheel encoders or when a
LIO runs on the Mid-360, replace this node's source and keep A3D unchanged
(A3D with ``use_odom_twist=true`` only consumes ``twist.twist.linear.x`` plus
the IMU yaw).

Calibration
-----------
``v_scale`` and ``w_scale`` are the measured(command->actual) factors.  Measure
them with ``ros2 run a3de_deploy a3de_bench_turn`` and put the results in
``config/robot.yaml``.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from tf2_ros import TransformBroadcaster

from .odom_math import integrate_pose, wrap_angle


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_from_yaw(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(0.5 * yaw)
    q.w = math.cos(0.5 * yaw)
    return q


class CommandOdom(Node):
    def __init__(self) -> None:
        super().__init__('a3de_odom')

        self.twist_topic = str(self.declare_parameter(
            'twist_topic', '/a3d/motion_setpoint').value)
        self.imu_topic = str(self.declare_parameter('imu_topic', '/livox/imu').value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/odom').value)
        self.frame_id = str(self.declare_parameter('frame_id', 'odom').value)
        self.child_frame = str(self.declare_parameter(
            'child_frame_id', 'base_link').value)
        self.rate = float(self.declare_parameter('rate', 30.0).value)
        self.v_scale = float(self.declare_parameter('v_scale', 1.0).value)
        self.w_scale = float(self.declare_parameter('w_scale', 1.0).value)
        self.command_timeout = float(
            self.declare_parameter('command_timeout', 0.4).value)
        self.use_imu_yaw = bool(self.declare_parameter('use_imu_yaw', True).value)
        self.publish_tf = bool(self.declare_parameter('publish_tf', False).value)
        self.max_v = float(self.declare_parameter('max_v', 0.5).value)
        self.max_w = float(self.declare_parameter('max_w', 1.5).value)

        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.last_cmd = None
        self.imu_yaw = None
        self.yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.last_t = self.get_clock().now()

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, self.twist_topic, self.on_twist, 20)
        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(1.0 / max(self.rate, 1.0), self.tick)

        self.get_logger().info(
            f'a3de_odom: {self.twist_topic} + {self.imu_topic} -> {self.odom_topic} '
            f'@ {self.rate:.0f} Hz (v_scale={self.v_scale:.2f}, '
            f'w_scale={self.w_scale:.2f}, tf={self.publish_tf})')

    # -------------------------------------------------------------- callbacks
    def on_twist(self, msg: Twist) -> None:
        self.v_cmd = max(-self.max_v, min(self.max_v, float(msg.linear.x)))
        self.w_cmd = max(-self.max_w, min(self.max_w, float(msg.angular.z)))
        self.last_cmd = self.now()

    def on_imu(self, msg: Imu) -> None:
        self.imu_yaw = yaw_of(msg.orientation)

    # ------------------------------------------------------------------ loop
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self) -> None:
        now_t = self.get_clock().now()
        dt = (now_t - self.last_t).nanoseconds * 1e-9
        self.last_t = now_t
        if dt <= 0.0 or dt > 0.5:          # clock jump / stall: do not integrate
            dt = 0.0

        stale = self.last_cmd is None or (self.now() - self.last_cmd) > self.command_timeout
        v = 0.0 if stale else self.v_cmd * self.v_scale
        w = 0.0 if stale else self.w_cmd * self.w_scale

        if self.use_imu_yaw and self.imu_yaw is not None:
            self.yaw = self.imu_yaw
            # position advances along the measured heading
            yaw_mid = wrap_angle(self.yaw + 0.5 * w * dt)
            self.x += v * math.cos(yaw_mid) * dt
            self.y += v * math.sin(yaw_mid) * dt
        else:
            self.x, self.y, self.yaw = integrate_pose(self.x, self.y, self.yaw, v, w, dt)

        msg = Odometry()
        msg.header.stamp = now_t.to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = quat_from_yaw(self.yaw)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = w
        # A3D only needs the twist; the pose is for RViz/CSV.
        for i in range(9):
            msg.pose.covariance[i * 4] = 1e-2
            msg.twist.covariance[i * 4] = 1e-2
        self.odom_pub.publish(msg)

        if self.tf_pub is not None:
            t = TransformStamped()
            t.header.stamp = msg.header.stamp
            t.header.frame_id = self.frame_id
            t.child_frame_id = self.child_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_pub.sendTransform(t)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CommandOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
