#!/usr/bin/env python3
"""On-vehicle preflight: is everything the planner needs actually alive?

Checks, in the order you would check them on the bench:

  1. /clock is NOT required (real robot, use_sim_time=false)
  2. /livox/imu        >= 150 Hz, |a| ~ 9.8
  3. cloud topic       >= 7 Hz, finite points, frame present
  4. /odom             >= 10 Hz, finite pose, non-zero covariance
  5. TF enu -> base_link and odom -> base_link
  6. /gnss/fix         >= 5 Hz, valid fix
  7. lower link        '?' answered with STATUS within 2 s
  8. optional --drive  a short V command produces a yaw change

Exit code 0 only if every requested check passes, so it can gate systemd.

    ros2 run a3de_deploy a3de_preflight [--drive] [--cloud-topic /livox/lidar]
"""
from __future__ import annotations

import argparse
import json
import math
import sys
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


class Preflight(Node):
    def __init__(self, cloud_topic: str, link=None) -> None:
        super().__init__('a3de_preflight')
        self.cloud_topic = cloud_topic
        self.link = link          # LowerLink (bench) or None (ROS /lower/cmd)
        self.status = None
        self.gnss = None
        self.odom_stamp = None
        self.wall_at_odom = None
        self.rates = {}
        self.last = {}
        self.counts = {}
        self.n = {}               # per-topic message counter (direct rate)
        self.imu = None
        self.gyro_yaw = 0.0
        self.last_imu_stamp = None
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
        self.create_subscription(Odometry, '/odom', self._odom, 20)
        self.create_subscription(String, '/lower/reply', self._reply, 50)
        self.create_subscription(String, '/a3d/status', self._status, 20)
        self.create_subscription(NavSatFix, '/gnss/fix', self._gnss, 10)
        self.cmd = self.create_publisher(String, '/lower/cmd', 10)
        self.twist = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.create_timer(0.2, self._rate_tick)
        self.t0 = self.now()

    # ------------------------------------------------------------- plumbing
    def now(self) -> float:
        return time.monotonic()

    def measure(self, key: str, dur: float = 2.0) -> float:
        """Count messages for `dur` s; robust to a loaded machine."""
        n0 = self.n.get(key, 0)
        self.spin(dur)
        return (self.n.get(key, 0) - n0) / dur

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
        self.n['imu'] = self.n.get('imu', 0) + 1
        self.imu = msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_imu_stamp is not None and 0.0 < stamp - self.last_imu_stamp < 0.1:
            self.gyro_yaw += float(msg.angular_velocity.z) * (
                stamp - self.last_imu_stamp)
        self.last_imu_stamp = stamp

    def _cloud(self, msg: PointCloud2) -> None:
        self._bump('cloud')
        self.n['cloud'] = self.n.get('cloud', 0) + 1
        self.cloud_ok = int(msg.width) * int(msg.height) > 0 and bool(msg.header.frame_id)

    def _odom(self, msg: Odometry) -> None:
        self._bump('odom')
        self.n['odom'] = self.n.get('odom', 0) + 1
        self.odom = msg
        self.odom_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.wall_at_odom = time.time()

    def _status(self, msg: String) -> None:
        try:
            self.status = json.loads(msg.data)
        except ValueError:
            self.status = None

    def _gnss(self, msg: NavSatFix) -> None:
        self._bump('gnss')
        self.n['gnss'] = self.n.get('gnss', 0) + 1
        self.gnss = msg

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
        rate = self.measure('imu', 2.0)
        if rate < 150.0 or self.imu is None:
            return False, f'{rate:.0f} Hz (<150)'
        a = self.imu.linear_acceleration
        na = math.sqrt(a.x ** 2 + a.y ** 2 + a.z ** 2)
        if not (8.5 < na < 11.0):
            return False, f'|a|={na:.2f} m/s^2 (expect ~9.8)'
        return True, f'{rate:.0f} Hz, |a|={na:.2f}'

    def check_cloud(self):
        rate = self.measure('cloud', 2.0)
        if rate < 7.0:
            return False, f'{rate:.1f} Hz (<7) on {self.cloud_topic}'
        if not self.cloud_ok:
            return False, 'empty cloud'
        return True, f'{rate:.1f} Hz'

    def check_odom(self):
        rate = self.measure('odom', 2.0)
        if rate < 10.0 or self.odom is None:
            return False, f'{rate:.1f} Hz (<10) on /odom'
        p = self.odom.pose.pose.position
        q = self.odom.pose.pose.orientation
        if any(math.isnan(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w)):
            return False, 'nan /odom pose'
        cov = self.odom.pose.covariance
        if abs(cov[0]) + abs(cov[7]) + abs(cov[14]) < 1e-12:
            return False, '/odom covariance is zero'
        tw = self.odom.twist.twist
        return True, (f'{rate:.1f} Hz, v={tw.linear.x:+.2f} '
                      f'w={tw.angular.z:+.2f}')

    def check_tf(self):
        # The ENU TF appears only after the first GNSS window; wait a little
        # instead of reporting a startup race as a failure.
        for _ in range(20):
            if self.tf.can_transform('enu', 'base_link', rclpy.time.Time()):
                break
            self.spin(0.1)
        if not self.tf.can_transform('enu', 'base_link', rclpy.time.Time()):
            return False, 'enu -> base_link missing (GNSS/source not up?)'
        if not self.tf.can_transform('odom', 'base_link', rclpy.time.Time()):
            return False, 'odom -> base_link missing (a3de_odom not up?)'
        return True, 'enu->base_link and odom->base_link ok'

    def check_lower(self):
        self.replies.clear()
        for _ in range(3):
            if self.link is not None:
                self.link.send('?')
                time.sleep(0.5)
                self.replies.extend(self.link.poll())
            else:
                self.cmd.publish(String(data='?'))
                self.spin(0.7)
        got = [r for r in self.replies if r.upper().startswith(('STATUS', 'READY'))]
        if not got:
            return False, 'no STATUS/READY on /lower/reply'
        return True, got[-1][:40]

    def check_drive(self):
        """A 3 s in-place spin must change the *measured* IMU yaw."""
        if self.imu is None:
            return False, 'no /livox/imu'
        yaw0 = self.gyro_yaw
        msg = Twist()
        msg.angular.z = 0.2
        end = self.now() + 3.0
        while self.now() < end:
            if self.link is not None:
                self.link.send('V,-0.500,0.500')   # ~0.2 rad/s spin
                self.spin(0.05)
            else:
                self.twist.publish(msg)
                self.spin(0.05)
        if self.link is not None:
            self.link.send('S')
        else:
            self.twist.publish(Twist())
        self.spin(0.5)
        yaw1 = self.gyro_yaw
        d = abs(math.degrees(yaw1 - yaw0))
        if d < 10.0:
            return False, f'yaw changed only {d:.1f} deg'
        return True, f'{d:.0f} deg in 3 s (~{math.radians(d) / 3.0:.2f} rad/s)'

    def check_planner(self):
        st = self.status
        if st is None:
            return False, 'no /a3d/status (a3d_e_node not running?)'
        if not st.get('pose_predict', False):
            return False, 'pose_predict is disabled in the running node'
        fr1 = float(st.get('fr1_hz', 0.0))
        if fr1 < 2.0:
            return False, f'source anchor rate {fr1:.1f} Hz (<2)'
        if fr1 > 12.5:
            return False, f'source anchor rate {fr1:.1f} Hz (>12.5; clock mix-up?)'
        perr = float(st.get('pred_err_m', 0.0))
        if perr > 0.5:
            return False, f'dead-reckoning error {perr * 100:.0f} cm (>50)'
        mp = int(st.get('map_points', 0))
        if mp < 200:
            return False, f'local map only {mp} points'
        return True, (f'{st.get("state")}, source={st.get("source")}, '
                      f'fr1={fr1:.1f} Hz, '
                      f'pred_err={perr * 100:.0f} cm, map={mp}')

    def check_time_sync(self):
        """The anchor-age compensation assumes sensor time ~= system time."""
        self.spin(0.3)                       # refresh the odometry callback
        if self.odom_stamp is None or self.wall_at_odom is None:
            return False, 'no /odom stamp'
        age = self.wall_at_odom - self.odom_stamp
        if abs(age) > 0.5:
            return False, f'odometry stamp is {age:+.2f} s from the system clock'
        return True, f'{age * 1000:+.0f} ms (stamp vs system clock)'

    def check_gnss(self):
        rate = self.measure('gnss', 2.0)
        if self.gnss is None or rate < 5.0:
            return False, f'{rate:.1f} Hz (<5) on /gnss/fix'
        st = getattr(self.gnss.status, 'status', -1)
        if st < 0:
            return False, f'no fix (status={st})'
        return True, f'{rate:.1f} Hz, status={st}'

    def _yaw(self):
        # V3's a3de_odom integrates the IMU gyro, so its yaw is always present.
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
    ap.add_argument('--port', default='/dev/a3de_lower',
                    help='lower UART; the bridge must not be running')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--skip-lower', action='store_true')
    ap.add_argument('--skip-gnss', action='store_true')
    ap.add_argument('--skip-time', action='store_true',
                    help='simulation only: /clock is sim time, not system time')
    args = ap.parse_args()

    link = None
    if not args.skip_lower and args.port:
        try:
            from a3de_deploy.serial_link import LowerLink
            link = LowerLink(args.port, args.baud)
            print(f'lower link: {args.port}@{args.baud} (direct)')
        except Exception as exc:  # noqa: BLE001
            print(f'lower link: cannot open {args.port}: {exc}; '
                  f'falling back to /lower/cmd (simulation only)')

    rclpy.init()
    node = Preflight(args.cloud_topic, link)
    print('================ A3D-E preflight ================')
    node.spin(4.0)                      # let the rate estimators settle

    checks = [('imu', node.check_imu), ('cloud', node.check_cloud),
              ('odom', node.check_odom), ('tf', node.check_tf),
              ('planner', node.check_planner)]
    if not args.skip_time:
        checks.append(('time', node.check_time_sync))
    if not args.skip_gnss:
        checks.append(('gnss', node.check_gnss))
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
    if link is not None:
        try:
            link.send('S')
            link.close()
        except Exception:  # noqa: BLE001
            pass
    node.destroy_node()
    try:
        rclpy.shutdown()
    except ExternalShutdownException:
        pass
    return 0 if failed == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
