#!/usr/bin/env python3
"""On-vehicle turn-gain calibration.

Sends a sequence of ``V,<l>,<r>`` lines to the lower controller (20 Hz) and
measures the *actual* yaw rate from the Livox IMU.  The ratio
``w_measured / w_commanded`` is the number that goes into
``config/robot.yaml`` as ``w_scale`` (and its inverse into the A3D tuning if
you prefer to change the controller instead).

Forward speed cannot be measured from the command stream itself, so it is NOT
reported here: run a 2 m straight line and time it, or point ``--pose-topic``
at an independent source (/odom, RTK).

    ros2 run a3de_deploy a3de_bench_turn            # in-place spins only
    ros2 run a3de_deploy a3de_bench_turn --pose-topic /odom

Keep ~1.5 m of clearance around the vehicle: it will spin.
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
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String

WHEEL_R = 0.025
GAUGE = 0.15
MAX_RPS_L = 2.0
MAX_RPS_R = 1.9

CASES = [
    ("spin w=0.20", 0.2, 4.0),
    ("spin w=0.40", 0.4, 4.0),
    ("spin w=-0.40", -0.4, 4.0),
]
SETTLE = 0.8
SKIP = 0.8


def wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Bench(Node):
    def __init__(self, pose_topic: str | None, link=None) -> None:
        super().__init__('a3de_bench_turn')
        self.link = link
        self.imu = []
        self.pose = []
        self.pose_xy = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/livox/imu', self._imu, qos)
        if pose_topic:
            self.create_subscription(Odometry, pose_topic, self._pose, 20)
        self.low = self.create_publisher(String, '/lower/cmd', 10)
        # Also feed the V3 command/gyro odometry so /odom moves during the
        # calibration (the serial link drives the wheels, this topic drives
        # a3de_odom).
        self.setpoint = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)
        self.t_end = None

    def _imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.imu.append((t, yaw_of(msg.orientation),
                         float(msg.angular_velocity.z)))

    def _pose(self, msg: Odometry) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.pose.append((t, p.x, p.y, yaw_of(q)))

    def now(self) -> float:
        return time.monotonic()

    def spin(self, dur: float) -> None:
        end = self.now() + dur
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.02)

    def send_line(self, line: str) -> None:
        if self.link is not None:
            self.link.send(line)
        else:
            self.low.publish(String(data=line))
        if line.strip().upper() in ('S', 'STOP'):
            self.setpoint.publish(Twist())

    def send(self, v: float, w: float) -> tuple[float, float]:
        vl = v - 0.5 * w * GAUGE
        vr = v + 0.5 * w * GAUGE
        k = 2.0 * math.pi * WHEEL_R
        sl = max(-MAX_RPS_L, min(MAX_RPS_L, vl / k))
        sr = max(-MAX_RPS_R, min(MAX_RPS_R, vr / k))
        self.send_line(f'V,{sl:.3f},{sr:.3f}')
        tw = Twist()
        tw.linear.x = float(v)
        tw.angular.z = float(w)
        self.setpoint.publish(tw)
        return sl, sr

    def run(self) -> int:
        self.spin(3.0)
        if len(self.imu) < 20:
            print('no /livox/imu; is the lidar driver running?', file=sys.stderr)
            return 1
        print()
        print('| case | cmd w | track L/R [rps] | w_measured | gain |')
        print('|---|---:|---|---:|---:|')
        gains = []
        for label, w, dur in CASES:
            self.send_line('S')
            self.spin(SETTLE)
            self.imu.clear()
            self.pose.clear()
            # publish at 20 Hz while spinning
            t_end = self.now() + dur
            rps = self.send(0.0, w)
            while self.now() < t_end:
                self.send(0.0, w)
                self.spin(0.05)
            self.send_line('S')
            self.spin(0.4)
            m = self.measure(dur)
            if m is None:
                print(f'| {label} | {w:+.2f} | {rps[0]:+.2f}/{rps[1]:+.2f} | no data | — |')
                continue
            wm, _ = m
            gain = wm / w if abs(w) > 1e-6 else float('nan')
            gains.append(gain)
            print(f'| {label} | {w:+.2f} | {rps[0]:+.2f}/{rps[1]:+.2f} | '
                  f'{wm:+.3f} | {gain:.2f} |')
        if gains:
            g = sum(gains) / len(gains)
            print(f'\nmean |gain| = {abs(g):.2f}  ->  odom_w_scale: '
                  f'{abs(g):.2f} (a3de_odom fallback) and predict_w_scale: '
                  f'{abs(g):.2f} (A3D inter-anchor)')

        # ---- forward scale for the dead-reckoning predictor ----------------
        if self.pose:
            self.send_line('S')
            self.spin(SETTLE)
            self.pose.clear()
            v_cmd = 0.15
            print('\n| forward | cmd v | v_measured | gain |')
            print('|---|---:|---:|---:|')
            self.send(v_cmd, 0.0)
            t_end = self.now() + 4.0
            while self.now() < t_end:
                self.send(v_cmd, 0.0)
                self.spin(0.05)
            self.send_line('S')
            self.spin(0.4)
            m = self.measure(4.0)
            if m is not None:
                v_meas = m[1]
                print(f'| V=1.0 | {v_cmd:.2f} | {v_meas:.3f} | '
                      f'{v_meas / v_cmd:.2f} |')
                print(f'\n-> put odom_v_scale: {v_meas / v_cmd:.2f} '
                      f'(a3de_odom) and predict_v_scale: '
                      f'{v_meas / v_cmd:.2f} (A3D)')
            else:
                print('| V=1.0 | no pose data | — | — |')
        else:
            print('\nforward scale not measured (run with --pose-topic '
                  '/odom on the vehicle)')
        return 0

    def measure(self, dur: float):
        # Prefer /odom yaw when available (V3 a3de_odom integrates the gyro).
        if len(self.pose) > 5:
            t0 = self.pose[0][0]
            pts = [p for p in self.pose if p[0] >= t0 + SKIP]
            if len(pts) < 5:
                pts = self.pose
            dyaw = 0.0
            for a, b in zip(pts, pts[1:]):
                dyaw += wrap(b[3] - a[3])
            dt = pts[-1][0] - pts[0][0]
            if dt <= 1e-6:
                return None
            p0, p1 = self.pose[0], self.pose[-1]
            v = math.hypot(p1[1] - p0[1], p1[2] - p0[2]) / max(p1[0] - p0[0], 1e-6)
            return dyaw / dt, v
        if len(self.imu) < 10:
            return None
        t0 = self.imu[0][0]
        pts = [p for p in self.imu if p[0] >= t0 + SKIP]
        if len(pts) < 5:
            pts = self.imu
        dyaw = 0.0
        for a, b in zip(pts, pts[1:]):
            # V3: the Livox driver has no AHRS orientation, so use gyro z.
            dt_i = b[0] - a[0]
            if 0.0 < dt_i < 0.2:
                dyaw += 0.5 * (a[2] + b[2]) * dt_i
        dt = pts[-1][0] - pts[0][0]
        if dt <= 1e-6:
            return None
        v = None
        if len(self.pose) > 5:
            p0, p1 = self.pose[0], self.pose[-1]
            v = math.hypot(p1[1] - p0[1], p1[2] - p0[2]) / max(p1[0] - p0[0], 1e-6)
        return dyaw / dt, v


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--pose-topic', default='/odom',
                    help='a3de_odom /odom for the yaw/speed cross-check')
    ap.add_argument('--port', default='/dev/a3de_lower',
                    help='lower UART; the bridge must not be running')
    ap.add_argument('--baud', type=int, default=115200)
    args = ap.parse_args()

    link = None
    if args.port:
        try:
            from a3de_deploy.serial_link import LowerLink
            link = LowerLink(args.port, args.baud)
            print(f'lower link: {args.port}@{args.baud} (direct)')
        except Exception as exc:  # noqa: BLE001
            print(f'lower link: cannot open {args.port}: {exc}; '
                  f'falling back to /lower/cmd (simulation only)')

    rclpy.init()
    node = Bench(args.pose_topic, link)
    try:
        rc = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        rc = 130
    finally:
        node.send_line('S')
        if link is not None:
            link.close()
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
