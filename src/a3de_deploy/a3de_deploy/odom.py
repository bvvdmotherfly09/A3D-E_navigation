#!/usr/bin/env python3
"""V3 command/gyro odometry for the real vehicle.

The STM32 lower controller speaks an action/setpoint protocol over UART1 and
does not publish odometry.  V3 therefore needs a local ``/odom`` for the V1.5
2.5D LocalMap:

    v      <- /a3d/motion_setpoint.linear.x   (what the planner asked for)
    yaw    <- /livox/imu.angular_velocity.z   (or orientation, if the driver
                                                provides a valid AHRS quaternion)
    x, y   <- midpoint dead reckoning

This is deliberately the same interface the simulator exposes, so
``SourceV15`` / A3D-E do not need a vehicle-specific branch.  It is dead
reckoning: track slip and lateral motion are not observed.  Use it for the
first tens of metres; replace the source with wheel encoders or a LIO when one
is available.

The node also publishes ``odom -> base_link`` because V3's ``SourceV15``
publishes the global ``enu -> odom`` transform, and tf2 must be able to compose
``enu -> base_link`` for preflight/RViz.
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

from .odom_math import wrap_angle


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
        self.imu_topic = str(self.declare_parameter(
            'imu_topic', '/livox/imu').value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/odom').value)
        self.frame_id = str(self.declare_parameter('frame_id', 'odom').value)
        self.child_frame = str(self.declare_parameter(
            'child_frame_id', 'base_link').value)
        self.rate = float(self.declare_parameter('rate', 30.0).value)
        self.v_scale = float(self.declare_parameter('v_scale', 1.0).value)
        self.w_scale = float(self.declare_parameter('w_scale', 1.0).value)
        self.gyro_scale = float(self.declare_parameter(
            'gyro_scale', 1.0).value)
        self.command_timeout = float(
            self.declare_parameter('command_timeout', 0.4).value)
        self.imu_timeout = float(
            self.declare_parameter('imu_timeout', 0.25).value)
        self.use_imu_orientation = bool(self.declare_parameter(
            'use_imu_orientation', False).value)
        self.publish_tf = bool(self.declare_parameter(
            'publish_tf', True).value)
        self.max_v = float(self.declare_parameter('max_v', 0.5).value)
        self.max_w = float(self.declare_parameter('max_w', 1.5).value)

        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.last_cmd = None
        self.gyro_z = 0.0
        self.imu_yaw = None
        self.imu_wall = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_t = self.get_clock().now()

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, self.twist_topic, self.on_twist, 20)
        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(1.0 / max(self.rate, 1.0), self.tick)

        self.get_logger().info(
            f'a3de_odom: {self.twist_topic} + {self.imu_topic} -> '
            f'{self.odom_topic} @ {self.rate:.0f} Hz '
            f'(v_scale={self.v_scale:.2f}, w_scale={self.w_scale:.2f}, '
            f'gyro_scale={self.gyro_scale:.3f}, '
            f'orientation={self.use_imu_orientation}, tf={self.publish_tf})')

    # ------------------------------------------------------------- callbacks
    def on_twist(self, msg: Twist) -> None:
        self.v_cmd = max(-self.max_v, min(self.max_v,
                                         float(msg.linear.x) * self.v_scale))
        self.w_cmd = max(-self.max_w, min(self.max_w,
                                         float(msg.angular.z) * self.w_scale))
        self.last_cmd = self.now()

    def on_imu(self, msg: Imu) -> None:
        self.imu_wall = self.now()
        self.gyro_z = float(msg.angular_velocity.z)
        q = msg.orientation
        if q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.25:
            self.imu_yaw = yaw_of(q)
        else:
            self.imu_yaw = None

    # ------------------------------------------------------------------ loop
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def tick(self) -> None:
        now_t = self.get_clock().now()
        dt = (now_t - self.last_t).nanoseconds * 1e-9
        self.last_t = now_t
        if dt <= 0.0 or dt > 0.5:
            dt = 0.0

        stale = (self.last_cmd is None
                 or (self.now() - self.last_cmd) > self.command_timeout)
        v = 0.0 if stale else self.v_cmd
        w_cmd = 0.0 if stale else self.w_cmd

        imu_fresh = (self.now() - self.imu_wall) <= self.imu_timeout
        yaw_rate = 0.0
        if (self.use_imu_orientation and self.imu_yaw is not None
                and imu_fresh):
            # A real AHRS quaternion, if the driver provides one.
            self.yaw = wrap_angle(self.imu_yaw)
            yaw_rate = w_cmd
            yaw_mid = self.yaw
        elif imu_fresh:
            yaw_rate = self.gyro_z * self.gyro_scale
            yaw_mid = wrap_angle(self.yaw + 0.5 * yaw_rate * dt)
            self.yaw = wrap_angle(self.yaw + yaw_rate * dt)
        else:
            # No IMU: fall back to the commanded yaw rate.  This is a
            # degraded mode; preflight should catch a missing IMU.
            yaw_rate = w_cmd
            yaw_mid = wrap_angle(self.yaw + 0.5 * yaw_rate * dt)
            self.yaw = wrap_angle(self.yaw + yaw_rate * dt)

        self.x += v * math.cos(yaw_mid) * dt
        self.y += v * math.sin(yaw_mid) * dt

        msg = Odometry()
        msg.header.stamp = now_t.to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation = quat_from_yaw(self.yaw)
        msg.twist.twist.linear.x = v
        msg.twist.twist.angular.z = yaw_rate
        for i in range(6):
            msg.pose.covariance[i * 7] = 1e-2
            msg.twist.covariance[i * 7] = 1e-2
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
