#!/usr/bin/env python3
"""V3 odometry for the tracked vehicle: measured track speed + gyro yaw.

V3 dropped FAST-LIO, so ``SourceV15`` needs a ``/odom`` it can trust.  This
node is the board port of ``a3de_deploy/a3de_odom`` (V3 upstream) with one
local upgrade: the STM32 lower controller *does* report measured track speed
(``T`` -> ``TELEM l= r= sl= sr= lp= rp=``), so the forward distance can come
from the wheels instead of from the commanded setpoint.

Two modes, selected by ``use_wheel``:

* ``use_wheel=true`` (board default, recommended)
    translation <- ``/a3d/odom_cmd`` = ``[d_forward_m, d_yaw_rad]`` increments
                   published by ``lower_bridge`` from the encoder telemetry;
    yaw          <- IMU ``angular_velocity.z`` (integrated here).
* ``use_wheel=false`` (V3 upstream behaviour)
    translation <- the *commanded* body twist, dead reckoning.

In both modes yaw comes from the gyro: track slip corrupts forward distance but
does not rotate the robot, so the gyro is the better heading source.  When the
wheel stream goes stale the node falls back to the commanded twist and says so
(throttled) instead of silently freezing.

Also publishes ``TF odom -> base_link``: V3's ``SourceV15`` publishes
``enu -> odom`` and tf2 must be able to compose ``enu -> base_link`` for
preflight/RViz.
"""
from __future__ import annotations

from collections import deque
import math

import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import TransformBroadcaster

from .odom_math import (gyro_yaw_integral, integrate_pose, integrate_wheel,
                        validate_track_delta, wrap_angle)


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
        super().__init__('a3d_odom')

        self.twist_topic = str(self.declare_parameter(
            'twist_topic', '/a3d/motion_setpoint').value)
        self.imu_topic = str(self.declare_parameter(
            'imu_topic', '/livox/imu').value)
        self.wheel_topic = str(self.declare_parameter(
            'wheel_topic', '/a3d/odom_cmd').value)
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
        self.use_wheel = bool(self.declare_parameter('use_wheel', True).value)
        self.wheel_timeout = float(
            self.declare_parameter('wheel_timeout', 0.4).value)
        # Encoder distance is already metres; v_scale still applies so the
        # track-radius calibration can correct wheel wear in one place.
        self.wheel_dist_scale = float(self.declare_parameter(
            'wheel_dist_scale', 1.0).value)
        self.use_imu_orientation = bool(self.declare_parameter(
            'use_imu_orientation', False).value)
        self.publish_tf = bool(self.declare_parameter(
            'publish_tf', True).value)
        self.max_v = float(self.declare_parameter('max_v', 0.5).value)
        self.max_w = float(self.declare_parameter('max_w', 1.5).value)
        # ---- 履带增量校验：IMU 短窗积分（原地打滑时不增加里程）-----------
        # 履带给的是 raw delta（左右履带 rps → d / dyaw）；陀螺短窗积分是
        # "机器到底转了没有"的独立观测。履带说转了、陀螺说没转 → 这一条增量
        # 不入里程。没有 IMU / 样本不足 / IMU 时间戳太旧（驱动排队）→ 不拦。
        self.slip_check = bool(self.declare_parameter(
            'slip_check', True).value)
        self.slip_gyro_window = float(self.declare_parameter(
            'slip_gyro_window', 0.3).value)
        self.slip_gyro_ratio = float(self.declare_parameter(
            'slip_gyro_ratio', 0.4).value)
        self.slip_yaw_eps = float(self.declare_parameter(
            'slip_yaw_eps', 0.01).value)
        # IMU 的 header.stamp 落后墙钟超过这个值 → 当作"旧数据"，不参与校验
        self.slip_max_lag = float(self.declare_parameter(
            'slip_max_lag', 0.25).value)

        self.v_cmd = 0.0
        self.w_cmd = 0.0
        self.last_cmd = None
        self.gyro_z = 0.0
        self.imu_yaw = None
        self.imu_wall = 0.0
        self.wheel_wall = 0.0
        self.wheel_d = 0.0
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_t = self.get_clock().now()
        self._wheel_used = 0
        self._wheel_fallback = 0
        self._slip_rejects = 0
        self._slip_log = 0.0
        self.gyro_hist = deque(maxlen=400)   # (墙钟秒, gyro_z)，短窗积分用
        self.imu_lag = 0.0                   # header.stamp 落后墙钟多少秒

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Twist, self.twist_topic, self.on_twist, 20)
        self.create_subscription(Imu, self.imu_topic, self.on_imu, qos)
        self.create_subscription(Float64MultiArray, self.wheel_topic,
                                 self.on_wheel, 20)
        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.status_pub = self.create_publisher(String, '/odom/status', 10)
        self.tf_pub = TransformBroadcaster(self) if self.publish_tf else None
        self.create_timer(1.0 / max(self.rate, 1.0), self.tick)
        self.create_timer(1.0, self.publish_status)

        self.get_logger().info(
            f'a3d_odom: {self.twist_topic} + {self.imu_topic}'
            f'{(" + " + self.wheel_topic) if self.use_wheel else ""} -> '
            f'{self.odom_topic} @ {self.rate:.0f} Hz '
            f'(wheel={self.use_wheel}, v_scale={self.v_scale:.2f}, '
            f'w_scale={self.w_scale:.2f}, gyro_scale={self.gyro_scale:.3f}, '
            f'orientation={self.use_imu_orientation}, tf={self.publish_tf})')

    # ------------------------------------------------------------- callbacks
    def on_twist(self, msg: Twist) -> None:
        self.v_cmd = max(-self.max_v, min(self.max_v,
                                         float(msg.linear.x) * self.v_scale))
        self.w_cmd = max(-self.max_w, min(self.max_w,
                                         float(msg.angular.z) * self.w_scale))
        self.last_cmd = self.now()

    def on_imu(self, msg: Imu) -> None:
        now = self.now()
        self.imu_wall = now
        self.gyro_z = float(msg.angular_velocity.z)
        # 短窗口积分用墙钟时刻；header.stamp 只用来判断"这条 IMU 是不是旧数据"
        # （12-10 bag2 实测驱动曾把 IMU 攒了 1.27 s 才发出来，那时数值是过期的，
        #  拿它校验当前这一条履带增量会误判）。
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.imu_lag = (now - st) if st > 0.0 else 0.0
        self.gyro_hist.append((now, self.gyro_z))
        q = msg.orientation
        if q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w > 0.25:
            self.imu_yaw = yaw_of(q)
        else:
            self.imu_yaw = None

    def on_wheel(self, msg: Float64MultiArray) -> None:
        """``[d_forward_m, d_yaw_rad, v, w]`` measured since the previous message."""
        if len(msg.data) < 2:
            return
        d_raw = float(msg.data[0])
        dyaw_raw = float(msg.data[1])
        yaw_rate_hint = float(msg.data[2]) if len(msg.data) > 2 else 0.0
        if not (math.isfinite(d_raw) and math.isfinite(dyaw_raw)
                and math.isfinite(yaw_rate_hint)):
            return
        now = self.now()
        self.wheel_wall = now          # 流是活的（即使这一条被拒）
        self.wheel_d = 0.0
        if self.slip_check:
            dyaw_gyro = None
            if ((now - self.imu_wall) <= self.imu_timeout
                    and self.imu_lag <= self.slip_max_lag):
                dyaw_gyro = gyro_yaw_integral(
                    self.gyro_hist, now, self.slip_gyro_window)
            ok, why = validate_track_delta(
                dyaw_raw, dyaw_gyro,
                gyro_ratio=self.slip_gyro_ratio,
                yaw_eps=self.slip_yaw_eps)
            if not ok:
                self._slip_rejects += 1
                if now - self._slip_log > 2.0:
                    self._slip_log = now
                    self.get_logger().warning(
                        f'履带打滑拒收（{why}）：履带 dyaw={math.degrees(dyaw_raw):+.1f}deg '
                        f'陀螺短窗={math.degrees(dyaw_gyro or 0.0):+.1f}deg，'
                        f'这一条 d={d_raw:+.3f}m 不入里程（累计拒 {self._slip_rejects} 次）')
                return
        d = d_raw * self.wheel_dist_scale
        self.wheel_d = d
        # Translation only.  Heading stays on the gyro (V3 upstream): the tracks
        # slide, the gyro does not.  Integration uses the current heading, which
        # is at most one IMU period behind the encoder sample.
        if abs(d) > 0.0:
            self.x, self.y = integrate_wheel(self.x, self.y, self.yaw, d)
            self._wheel_used += 1

    # ------------------------------------------------------------------ loop
    def now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _wheel_fresh(self) -> bool:
        return (self.wheel_wall > 0.0
                and (self.now() - self.wheel_wall) <= self.wheel_timeout)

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
        if (self.use_imu_orientation and self.imu_yaw is not None
                and imu_fresh):
            # A real AHRS quaternion, if the driver provides one.
            self.yaw = wrap_angle(self.imu_yaw)
            yaw_rate = w_cmd
        elif imu_fresh:
            yaw_rate = self.gyro_z * self.gyro_scale
            self.yaw = wrap_angle(self.yaw + yaw_rate * dt)
        else:
            # No IMU: fall back to the commanded yaw rate.  Degraded mode;
            # preflight should catch a missing IMU.
            yaw_rate = w_cmd
            self.yaw = wrap_angle(self.yaw + yaw_rate * dt)

        # Translation: encoder metres when the stream is alive, commanded twist
        # otherwise (same dead reckoning as V3 upstream).
        if self.use_wheel and self._wheel_fresh():
            pass                       # already integrated in on_wheel()
        else:
            if self.use_wheel:
                self._wheel_fallback += 1
            self.x, self.y, _ = integrate_pose(self.x, self.y, self.yaw,
                                               v, 0.0, dt)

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

    def publish_status(self) -> None:
        fresh = self._wheel_fresh()
        payload = {
            # 前三个键沿用旧 /odom/status 口径，页面/文档不用改
            'gnss': {'state': 'n/a'},      # GNSS ENU 由 a3d_e_node/SourceV15 管
            'motion': {'blocked': False},
            'cmd_src': 'wheel' if (self.use_wheel and fresh) else 'setpoint',
            'odom': {
                'x': round(self.x, 3), 'y': round(self.y, 3),
                'yaw': round(self.yaw, 4),
                'wheel': self.use_wheel,
                'wheel_fresh': fresh,
                'wheel_samples': self._wheel_used,
                'cmd_fallbacks': self._wheel_fallback,
                'slip_rejects': self._slip_rejects,
                'imu_lag': round(self.imu_lag, 3),
            },
        }
        import json
        self.status_pub.publish(String(data=json.dumps(payload,
                                                      ensure_ascii=False)))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CommandOdom()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
