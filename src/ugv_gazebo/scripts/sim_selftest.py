#!/usr/bin/env python3
"""Quick health check for the tracked UGV simulation.

Subscribes to the bridged topics, drives the robot forward for a few seconds
and verifies that odometry, TF, and all three sensors behave as expected.

Usage:
    ros2 run ugv_gazebo sim_selftest.py
    ros2 run ugv_gazebo sim_selftest.py --speed 0.6 --drive-seconds 5
"""

import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from tf2_ros import Buffer, TransformListener


class Check:
    def __init__(self, name: str) -> None:
        self.name = name
        self.ok = False
        self.detail = ''


class SelfTest(Node):
    def __init__(self, args) -> None:
        super().__init__('sim_selftest')
        self.args = args

        self.clock = None
        self.cloud = None
        self.cloud_count = 0
        self.imu = None
        self.imu_count = 0
        self.fix = None
        self.odom = None
        self.odom_count = 0

        self.create_subscription(Clock, '/clock', self._clock_cb, 10)
        self.create_subscription(PointCloud2, '/livox/lidar/points', self._cloud_cb, 10)
        self.create_subscription(Imu, '/livox/imu', self._imu_cb, 100)
        self.create_subscription(NavSatFix, '/gnss/fix', self._fix_cb, 10)
        self.create_subscription(Odometry, '/odom', self._odom_cb, 50)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

    def _clock_cb(self, msg):
        self.clock = msg

    def _cloud_cb(self, msg):
        self.cloud = msg
        self.cloud_count += 1

    def _imu_cb(self, msg):
        self.imu = msg
        self.imu_count += 1

    def _fix_cb(self, msg):
        self.fix = msg

    def _odom_cb(self, msg):
        self.odom = msg
        self.odom_count += 1

    def spin_for(self, seconds: float) -> None:
        end = time.time() + seconds
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.02)

    def wait_for(self, predicate, timeout: float) -> bool:
        end = time.time() + timeout
        while time.time() < end and rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def run(self) -> list:
        checks = []
        timeout = self.args.timeout

        # 1. Simulation clock
        ok = self.wait_for(lambda: self.clock is not None, timeout)
        detail = (f'sim_time={self.clock.clock.sec}.{self.clock.clock.nanosec:09d}'
                  if ok else 'no /clock received (is the bridge up?)')
        checks.append(self._result('clock', ok, detail))

        # 2. Point cloud
        ok = self.wait_for(lambda: self.cloud is not None, timeout)
        if ok:
            c = self.cloud
            n = c.width * c.height
            names = {f.name for f in c.fields}
            finite = None
            try:
                import numpy as np
                from sensor_msgs_py import point_cloud2
                pts = np.array(
                    [(float(p[0]), float(p[1]), float(p[2]))
                     for p in point_cloud2.read_points(
                         c, field_names=('x', 'y', 'z'), skip_nans=False)],
                    dtype=np.float32)
                finite = bool(np.isfinite(pts).all())
            except Exception as exc:  # noqa: BLE001 - optional deep check
                finite = f'check-failed: {type(exc).__name__}: {exc}'[:80]
            detail = (f'{c.width}x{c.height} = {n} points, fields={sorted(names)}, '
                      f'frame={c.header.frame_id}, all_finite={finite}')
            ok = n > 1000 and {'x', 'y', 'z'} <= names and finite is not False
            checks.append(self._result('lidar', ok, detail))
        else:
            checks.append(self._result('lidar', False, 'no /livox/lidar/points received'))

        # 3. IMU
        ok = self.wait_for(lambda: self.imu is not None, timeout)
        if ok:
            a = self.imu.linear_acceleration
            g = self.imu.angular_velocity
            mag = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
            detail = (f'|a|={mag:.2f} m/s^2 (a.z={a.z:.2f}), '
                      f'gyro=({g.x:.3f},{g.y:.3f},{g.z:.3f}) rad/s, frame={self.imu.header.frame_id}')
            checks.append(self._result('imu', 8.0 < mag < 11.5, detail))
        else:
            checks.append(self._result('imu', False, 'no /livox/imu received'))

        # 4. GNSS
        ok = self.wait_for(lambda: self.fix is not None, timeout)
        if ok:
            f = self.fix
            detail = (f'status={f.status.status}, lat={f.latitude:.7f}, lon={f.longitude:.7f}, '
                      f'alt={f.altitude:.2f} m, frame={f.header.frame_id}')
            ok = f.status.status >= 0 and abs(f.latitude) > 1e-6
            checks.append(self._result('gnss', ok, detail))
        else:
            checks.append(self._result('gnss', False, 'no /gnss/fix received'))

        # 5. TF odom -> base_link
        self.spin_for(1.0)
        try:
            t = self.tf_buffer.lookup_transform('odom', 'base_link', rclpy.time.Time())
            detail = (f'odom->base_link = ({t.transform.translation.x:.2f}, '
                      f'{t.transform.translation.y:.2f}, {t.transform.translation.z:.2f})')
            checks.append(self._result('tf', True, detail))
        except Exception as exc:  # noqa: BLE001 - report whatever TF failed with
            checks.append(self._result('tf', False, str(exc)))

        # 6. Drive forward and check that odometry moves.
        start = self.odom.pose.pose.position if self.odom else None
        n_odom0 = self.odom_count
        cmd = Twist()
        cmd.linear.x = self.args.speed
        end = time.time() + self.args.drive_seconds
        while time.time() < end and rclpy.ok():
            self.cmd_pub.publish(cmd)
            self.spin_for(0.1)

        moved = 0.0
        if start is not None and self.odom is not None:
            p = self.odom.pose.pose.position
            moved = math.hypot(p.x - start.x, p.y - start.y)

        detail = (f'commanded {self.args.speed} m/s for {self.args.drive_seconds:.0f}s, '
                  f'odometry moved {moved:.2f} m')
        checks.append(self._result('drive', moved > 0.5 * self.args.speed * self.args.drive_seconds,
                                   detail))

        # Stop the robot.
        self.cmd_pub.publish(Twist())
        self.spin_for(0.3)
        return checks

    @staticmethod
    def _result(name: str, ok: bool, detail: str) -> Check:
        c = Check(name)
        c.ok = bool(ok)
        c.detail = detail
        return c


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument('--timeout', type=float, default=25.0,
                        help='seconds to wait for each topic')
    parser.add_argument('--speed', type=float, default=0.5)
    parser.add_argument('--drive-seconds', type=float, default=5.0)
    args, _ = parser.parse_known_args()

    rclpy.init()
    node = SelfTest(args)
    try:
        results = node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()

    print('\n================ UGV simulation self-test ================')
    for c in results:
        print(f'[{"PASS" if c.ok else "FAIL"}] {c.name:<6} {c.detail}')
    failed = [c.name for c in results if not c.ok]
    print('=========================================================')
    print('RESULT:', 'PASS' if not failed else 'FAIL (' + ', '.join(failed) + ')')
    return 0 if not failed else 1


if __name__ == '__main__':
    raise SystemExit(main())
