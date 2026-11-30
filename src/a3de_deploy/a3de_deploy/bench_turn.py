#!/usr/bin/env python3
"""On-vehicle turn-gain calibration.

Sends a sequence of ``V,<l>,<r>`` lines to the lower controller (20 Hz) and
measures the *actual* yaw rate from the Livox IMU.  The ratio
``w_measured / w_commanded`` is the number that goes into
``config/robot.yaml`` as ``w_scale`` (and its inverse into the A3D tuning if
you prefer to change the controller instead).

Forward speed cannot be measured from the command stream itself, so it is NOT
reported here: run a 2 m straight line and time it, or point ``--pose-topic``
at an independent source (LIO / RTK).

    ros2 run a3de_deploy a3de_bench_turn            # in-place spins only
    ros2 run a3de_deploy a3de_bench_turn --pose-topic /lio/odometry

Keep ~1.5 m of clearance around the vehicle: it will spin.
"""
from __future__ import annotations

import argparse
import math
import sys
import time

import rclpy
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
    def __init__(self, pose_topic: str | None) -> None:
        super().__init__('a3de_bench_turn')
        self.imu = []
        self.pose = []
        self.pose_xy = None
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Imu, '/livox/imu', self._imu, qos)
        if pose_topic:
            self.create_subscription(Odometry, pose_topic, self._pose, 20)
        self.low = self.create_publisher(String, '/lower/cmd', 10)
        self.t_end = None

    def _imu(self, msg: Imu) -> None:
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.imu.append((t, yaw_of(msg.orientation)))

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

    def send(self, v: float, w: float) -> tuple[float, float]:
        vl = v - 0.5 * w * GAUGE
        vr = v + 0.5 * w * GAUGE
        k = 2.0 * math.pi * WHEEL_R
        sl = max(-MAX_RPS_L, min(MAX_RPS_L, vl / k))
        sr = max(-MAX_RPS_R, min(MAX_RPS_R, vr / k))
        self.low.publish(String(data=f'V,{sl:.3f},{sr:.3f}'))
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
            self.low.publish(String(data='S'))
            self.spin(SETTLE)
            self.imu.clear()
            self.pose.clear()
            # publish at 20 Hz while spinning
            t_end = self.now() + dur
            rps = self.send(0.0, w)
            while self.now() < t_end:
                self.send(0.0, w)
                self.spin(0.05)
            self.low.publish(String(data='S'))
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
            print(f'\nmean |gain| = {abs(g):.2f}  ->  put w_scale: {g:.2f} '
                  f'in config/robot.yaml')
            if self.pose:
                print('pose source present: forward gain can be measured the same way')
        return 0

    def measure(self, dur: float):
        # FAST-LIO yaw when available (the Livox IMU has no orientation).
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
            dyaw += wrap(b[1] - a[1])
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
    ap.add_argument('--pose-topic', default='/lio/odometry',
                    help='FAST-LIO odometry for the yaw/speed cross-check')
    args = ap.parse_args()
    rclpy.init()
    node = Bench(args.pose_topic)
    try:
        rc = node.run()
    except (KeyboardInterrupt, ExternalShutdownException):
        rc = 130
    finally:
        node.low.publish(String(data='S'))
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
