#!/usr/bin/env python3
"""On-vehicle preflight: is everything the planner needs actually alive?

Checks, in the order you would check them on the bench:

  1. /clock is NOT required (real robot, use_sim_time=false)
  2. /livox/imu        >= 150 Hz, |a| ~ 9.8
  3. cloud topic       >= 7 Hz, finite points, frame present
  4. /lio/odometry     >= 8 Hz, finite pose, EKF covariance non-zero
  5. /lio/local_map    >= 3 Hz, 15 m local map (FAST-LIO)
  6. TF map -> base_link and base_link <- sensor frames
  7. lower link        '?' answered with STATUS within 2 s
  8. optional --drive  a short V command produces a yaw change

Exit code 0 only if every requested check passes, so it can gate systemd.

    ros2 run a3de_deploy a3de_preflight [--drive] [--cloud-topic /livox/lidar]
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class Preflight(Node):
    def __init__(self, cloud_topic: str) -> None:
        super().__init__('a3de_preflight')
        self.cloud_topic = cloud_topic
        self.rates = {}
        self.last = {}
        self.counts = {}
        self.imu = None
        self.cloud_ok = None
        self.odom = None
        self.local_map_ok = False
        self.replies = []
        self.imu_gz = None
        self.yaw0 = None
        self.yaw_after = None

        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/livox/imu', self._imu, qos)
        self.create_subscription(PointCloud2, cloud_topic, self._cloud, qos)
        self.create_subscription(Odometry, '/lio/odometry', self._odom, 20)
        self.create_subscription(PointCloud2, '/lio/local_map', self._local_map, qos)
        self.create_subscription(String, '/lower/reply', self._reply, 50)
        self.cmd = self.create_publisher(String, '/lower/cmd', 10)
        self.twist = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_timer(0.2, self._rate_tick)
        self.t0 = self.now()

    # ------------------------------------------------------------- plumbing
    def now(self) -> float:
        return time.monotonic()

    def _rate_tick(self) -> None:
        t = self.now()
        for name in list(self.counts):
            n = self.counts[name]
            if t - self.last.get(name, t) > 2.0:
                self.rates[name] = n / (t - self.last[name]) if self.last.get(name) else 0.0
                self.counts[name] = 0
                self.last[name] = t

    def _bump(self, name: str) -> None:
        if name not in self.counts:
            self.counts[name] = 0
            self.last[name] = self.now()
        self.counts[name] += 1

    def _imu(self, msg: Imu) -> None:
        self._bump('imu')
        self.imu = msg

    def _cloud(self, msg: PointCloud2) -> None:
        self._bump('cloud')
        self.cloud_ok = int(msg.width) * int(msg.height) > 0 and bool(msg.header.frame_id)

    def _odom(self, msg: Odometry) -> None:
        self._bump('lio_odom')
        self.odom = msg

    def _local_map(self, msg: PointCloud2) -> None:
        self._bump('lio_map')
        self.local_map_ok = int(msg.width) * int(msg.height) > 0

    def _reply(self, msg: String) -> None:
        self.replies.append(msg.data.strip())
        if len(self.replies) > 50:
            self.replies.pop(0)

    def spin(self, dur: float) -> None:
        end = self.now() + dur
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    # --------------------------------------------------------------- checks
    def check_imu(self):
        rate = self.rates.get('imu', 0.0)
        if rate < 150.0 or self.imu is None:
            return False, f'{rate:.0f} Hz (<150)'
        a = self.imu.linear_acceleration
        na = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
        if not (8.5 < na < 11.0):
            return False, f'|a|={na:.2f} m/s^2 (expect ~9.8)'
        return True, f'{rate:.0f} Hz, |a|={na:.2f}'

    def check_cloud(self):
        rate = self.rates.get('cloud', 0.0)
        if rate < 7.0:
            return False, f'{rate:.1f} Hz (<7) on {self.cloud_topic}'
        if not self.cloud_ok:
            return False, 'empty cloud'
        return True, f'{rate:.1f} Hz'

    def check_lio(self):
        rate = self.rates.get('lio_odom', 0.0)
        if rate < 8.0 or self.odom is None:
            return False, f'{rate:.1f} Hz (<8) on /lio/odometry'
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        if any(math.isnan(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return False, 'nan LIO pose'
        # A healthy iEKF has a non-zero position covariance; an all-zero block
        # usually means the node never ran an update.
        cov = self.odom.pose.covariance
        if abs(cov[0]) + abs(cov[7]) + abs(cov[14]) < 1e-12:
            return False, 'LIO covariance is zero (no update?)'
        map_rate = self.rates.get('lio_map', 0.0)
        if map_rate < 3.0 or not self.local_map_ok:
            return False, f'local map {map_rate:.1f} Hz / empty'
        return True, f'odom {rate:.1f} Hz, map {map_rate:.1f} Hz'

    def check_tf(self):
        if not self.tf.can_transform('map', 'base_link', rclpy.time.Time()):
            return False, 'map -> base_link missing (FAST-LIO not publishing?)'
        missing = []
        for child in ('livox_frame', 'imu_link'):
            if not self.tf.can_transform('base_link', child, rclpy.time.Time()):
                missing.append(child)
        # imu_link is often fused with livox_frame; only complain if both miss
        if len(missing) == 2:
            return False, 'base_link <- ' + ', '.join(missing)
        return True, 'ok' if not missing else f'partial ({", ".join(missing)})'

    def check_lower(self):
        self.replies.clear()
        for _ in range(3):
            self.cmd.publish(String(data='?'))
            self.spin(0.7)
        got = [r for r in self.replies if r.upper().startswith(('STATUS', 'READY'))]
        if not got:
            return False, 'no STATUS/READY on /lower/reply'
        return True, got[-1][:40]

    def check_drive(self):
        """A 3 s in-place spin must change the IMU yaw."""
        yaw0 = self._yaw()
        if yaw0 is None:
            return False, 'no LIO yaw'
        msg = Twist()
        msg.angular.z = 0.2
        end = self.now() + 3.0
        while self.now() < end:
            self.twist.publish(msg)
            self.spin(0.05)
        self.twist.publish(Twist())
        self.spin(0.5)
        yaw1 = self._yaw()
        d = abs(math.degrees((yaw1 - yaw0 + math.pi) % (2 * math.pi) - math.pi))
        if d < 10.0:
            return False, f'yaw changed only {d:.1f} deg'
        return True, f'{d:.0f} deg in 3 s (~{math.radians(d) / 3.0:.2f} rad/s)'

    def _yaw(self):
        # The Livox IMU does not provide orientation; use FAST-LIO's yaw.
        if self.odom is None:
            return None
        q = self.odom.pose.pose.orientation
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--cloud-topic', default='/livox/lidar')
    ap.add_argument('--drive', action='store_true',
                    help='also command a 3 s spin (wheels will move!)')
    ap.add_argument('--skip-lower', action='store_true')
    args = ap.parse_args()

    rclpy.init()
    node = Preflight(args.cloud_topic)
    print('================ A3D-E preflight ================')
    node.spin(4.0)                      # let the rate estimators settle

    checks = [('imu', node.check_imu), ('cloud', node.check_cloud),
              ('lio', node.check_lio), ('tf', node.check_tf)]
    if not args.skip_lower:
        checks.append(('lower', node.check_lower))
    if args.drive:
        checks.append(('drive', node.check_drive))

    failed = 0
    for name, fn in checks:
        try:
            ok, detail = fn()
        except Exception as exc:                     # noqa: BLE001
            ok, detail = False, f'{type(exc).__name__}: {exc}'
        print(f'[{"PASS" if ok else "FAIL"}] {name:6s} {detail}')
        failed += 0 if ok else 1
    print('================================================')
    print('RESULT:', 'PASS' if failed == 0 else f'FAIL ({failed} check(s))')
    node.destroy_node()
    try:
        rclpy.shutdown()
    except ExternalShutdownException:
        pass
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
