#!/usr/bin/env python3
"""Steering gain calibration for the Gazebo tracked vehicle.

Commands a fixed (v, w) for a few seconds per case and measures what the model
actually does, from /odom_true (ground truth) and /odom (the plugin's own
integration of the track commands).

Three command paths are tested, because they are different layers:

  cmd_vel : Twist straight to /cmd_vel -> TrackedVehicle only
  lower20 : "V,<l>,<r>" at 20 Hz -> lower_emulator -> /cmd_vel  (what the
            bridge+emulator chain does during an experiment)
  lower5  : same at 5 Hz (the bridge's steady heartbeat rate)

Usage:  python3 runs/calib_steer.py [--modes cmd_vel,lower20,lower5]
"""
import argparse
import math
import sys

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import String

WHEEL_R = 0.025
GAUGE = 0.15
MAX_RPS_L = 2.0
MAX_RPS_R = 1.9

# (label, v [m/s], w [rad/s], duration [s])
CASES = [
    ("turn w=0.20", 0.0, 0.2, 4.0),
    ("turn w=0.40", 0.0, 0.4, 4.0),
    ("turn w=0.80", 0.0, 0.8, 4.0),
    ("fwd  v=0.20", 0.20, 0.0, 4.0),
    ("fwd  v=0.28", 0.28, 0.0, 4.0),
    ("both 0.20/0.20", 0.20, 0.2, 4.0),
]
SETTLE = 1.0     # zero command before each case
SKIP = 0.8       # ignore the ramp-in when averaging

PUB_HZ = {'cmd_vel': 20.0, 'lower20': 20.0, 'lower5': 5.0}


def wrap(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Calib(Node):
    def __init__(self, modes):
        super().__init__('calib_steer')
        self.modes = modes
        self.mode = 'cmd_vel'
        self.truth = []
        self.plugin = []
        self.create_subscription(Odometry, '/odom_true', self._truth, 50)
        self.create_subscription(Odometry, '/odom', self._plugin, 50)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.low_pub = self.create_publisher(String, '/lower/cmd', 10)
        self.setpoint = Twist()
        self.low_line = None
        self.tick_i = 0
        # Sim-time base taken from the odometry stamps: the node is started
        # without use_sim_time, so its own clock is wall time and cannot be
        # compared with the message stamps.
        self.last_stamp = None
        self.create_timer(1.0 / 20.0, self._tick)

    # -------------------------------------------------------------- callbacks
    def _truth(self, msg):
        p = msg.pose.pose
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.last_stamp = stamp
        self.truth.append((stamp, p.position.x, p.position.y, yaw_of(p.orientation)))

    def _plugin(self, msg):
        p = msg.pose.pose
        self.plugin.append((msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                            p.position.x, p.position.y, yaw_of(p.orientation)))

    def _tick(self):
        self.tick_i += 1
        if abs(self.setpoint.linear.x) < 1e-4 and abs(self.setpoint.angular.z) < 1e-4:
            return
        if self.mode == 'cmd_vel':
            self.cmd_pub.publish(self.setpoint)
            return
        every = max(1, int(round(20.0 / PUB_HZ.get(self.mode, 20.0))))
        if self.tick_i % every == 0 and self.low_line is not None:
            self.low_pub.publish(String(data=self.low_line))

    def now_s(self):
        if self.last_stamp is not None:
            return self.last_stamp
        return self.get_clock().now().nanoseconds * 1e-9

    def spin(self, dur):
        t_end = self.now_s() + dur
        while rclpy.ok() and self.now_s() < t_end:
            rclpy.spin_once(self, timeout_sec=0.01)

    # ------------------------------------------------------------------ drive
    def _stop(self):
        self.setpoint = Twist()
        self.low_line = None
        if self.mode == 'cmd_vel':
            self.cmd_pub.publish(Twist())
        else:
            self.low_pub.publish(String(data='S'))

    def _set_control(self, v, w):
        self.setpoint = Twist()
        self.setpoint.linear.x = float(v)
        self.setpoint.angular.z = float(w)
        vl = v - 0.5 * w * GAUGE                      # what lower_bridge sends
        vr = v + 0.5 * w * GAUGE
        sl = max(-MAX_RPS_L, min(MAX_RPS_L, vl / (2.0 * math.pi * WHEEL_R)))
        sr = max(-MAX_RPS_R, min(MAX_RPS_R, vr / (2.0 * math.pi * WHEEL_R)))
        self.low_line = f'V,{sl:.3f},{sr:.3f}'
        return sl, sr

    def run_case(self, v, w, dur):
        self._stop()
        self.spin(SETTLE)
        rps = self._set_control(v, w)
        t_cmd = self.now_s()
        self.spin(dur)
        self._stop()
        self.spin(0.3)
        return rps, t_cmd

    # ------------------------------------------------------------- evaluation
    def measure(self, t0, dur, series):
        pts = [s for s in series if t0 + SKIP <= s[0] <= t0 + dur]
        if len(pts) < 3:
            return None
        path = 0.0
        dyaw = 0.0
        for a, b in zip(pts, pts[1:]):
            d = math.hypot(b[1] - a[1], b[2] - a[2])
            if d < 2.0:
                path += d
            dyaw += wrap(b[3] - a[3])
        dt = pts[-1][0] - pts[0][0]
        if dt <= 1e-6:
            return None
        return path / dt, dyaw / dt

    def main(self):
        t_wait = self.now_s() + 40.0
        while rclpy.ok() and len(self.truth) < 20:
            if self.now_s() > t_wait:
                print('no /odom_true; is the simulation running?', file=sys.stderr)
                return 1
            rclpy.spin_once(self, timeout_sec=0.05)
        print(f'# {len(self.truth)} truth samples before calibration\n')

        for mode in self.modes:
            self.mode = mode
            print(f'## mode {mode}\n')
            print('| case | cmd v | cmd w | track L/R [rps] | v_true | w_true | '
                  'w_true/w_cmd | w_odom | w_odom/w_cmd |')
            print('|---|---:|---:|---|---:|---:|---:|---:|---:|')
            for label, v, w, dur in CASES:
                self.truth.clear()
                self.plugin.clear()
                self.spin(0.3)
                rps, t_cmd = self.run_case(v, w, dur)
                mt = self.measure(t_cmd, dur, self.truth)
                mp = self.measure(t_cmd, dur, self.plugin)
                if mt is None:
                    print(f'| {label} | {v:.2f} | {w:.2f} | — | no data | | | | |')
                    continue
                vt, wt = mt
                wp = mp[1] if mp else float('nan')
                if abs(w) > 1e-6:
                    ratio = f'{wt / w:.2f}'
                    ratio_p = f'{wp / w:.2f}'
                else:
                    ratio = ratio_p = '—'
                print(f'| {label} | {v:.2f} | {w:.2f} | {rps[0]:+.2f}/{rps[1]:+.2f} | '
                      f'{vt:.3f} | {wt:+.3f} | {ratio} | {wp:+.3f} | {ratio_p} |')
            print()
        return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--modes', default='cmd_vel,lower20,lower5')
    args = ap.parse_args()
    modes = [m.strip() for m in args.modes.split(',') if m.strip()]
    rclpy.init()
    node = Calib(modes)
    rc = 1
    try:
        rc = node.main()
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()
    return rc


if __name__ == '__main__':
    sys.exit(main())
