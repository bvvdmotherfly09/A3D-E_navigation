"""A3D-E node: A3DNode subclass that adds the escape layer.

Version isolation:
  * A3D baseline: a3d_node.py + a3d_core.py + a3d_demo.launch.py
  * A3D-E:       a3d_e_node.py + a3d_e_core.py + a3d_e_params.yaml
The base node only gains a single `evaluate_planning` hook (behaviourally
identical when A3D-E is not used).
"""
from __future__ import annotations

import csv
import json
import math
import os
import time

from rclpy.node import Node  # noqa: F401
from std_msgs.msg import String

from .a3d_node import A3DNode, main as a3d_main
from .a3d_e_core import A3DEscape, EscapeParams


class A3DENode(A3DNode):
    def __init__(self) -> None:
        super().__init__()
        self.escape = A3DEscape(self.params, self._escape_params())
        self.escape_status_pub = self.create_publisher(String, '/a3d_e/status', 10)
        self.escape_csv_path = str(self.declare_parameter('escape_csv', '').value)
        self.escape_csv_file = None
        self.escape_csv_writer = None
        self._last_mode = None
        if self.escape_csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.escape_csv_path)),
                        exist_ok=True)
            self.escape_csv_file = open(self.escape_csv_path, 'w', newline='')
            self.escape_csv_writer = csv.writer(self.escape_csv_file)
            self.escape_csv_writer.writerow([
                't', 'mode', 'reason', 'virtual', 'real_goal', 'dist',
                'v_ratio', 'theta_deg', 'h_forward', 'escape_time'])
        self.get_logger().info(
            f'A3D-E enabled={self.escape.p.enabled} selector={self.escape.p.selector} '
            f'D1={self.escape.p.d1_v_ratio}/{self.escape.p.d1_time}s '
            f'D2={self.escape.p.d2_window}s/{self.escape.p.d2_displacement}m '
            f'D3={self.escape.p.d3_count}x{self.escape.p.d3_angle_deg}deg '
            f'D4={self.escape.p.d4_forward_h}/{self.escape.p.d4_time}s')

    def _escape_params(self) -> EscapeParams:
        def f(name, default):
            return float(self.declare_parameter(name, default).value)

        def i(name, default):
            return int(self.declare_parameter(name, default).value)

        def b(name, default):
            return bool(self.declare_parameter(name, default).value)

        return EscapeParams(
            enabled=b('escape_enabled', True),
            selector=str(self.declare_parameter('escape_selector', 'sa').value).lower(),
            d1_v_ratio=f('d1_v_ratio', 0.05), d1_time=f('d1_time', 3.0),
            d2_enabled=b('d2_enabled', False),
            d2_window=f('d2_window', 10.0), d2_displacement=f('d2_displacement', 0.5),
            d3_window=f('d3_window', 10.0), d3_angle_deg=f('d3_angle_deg', 90.0),
            d3_count=i('d3_count', 3), d3_stall_time=f('d3_stall_time', 15.0),
            d4_forward_h=f('d4_forward_h', 0.25),
            d4_time=f('d4_time', 1.0), d4_v_ratio=f('d4_v_ratio', 0.10),
            detect_grace=f('detect_grace', 3.0), h_min=f('h_min', 0.20),
            h_free=f('h_free', 0.30), exit_time=f('exit_time', 2.0),
            max_escape_time=f('max_escape_time', 120.0),
            replan_interval=f('replan_interval', 5.0),
            fail_max=i('fail_max', 3),
            w_h=f('w_h', 1.0), w_goal=f('w_goal', 2.0), w_rear=f('w_rear', 2.5),
            w_fail=f('w_fail', 0.5), w_stability=f('w_stability', 0.5),
            sa_iterations=i('sa_iterations', 40), sa_gamma=f('sa_gamma', 0.90),
            sa_p0=f('sa_p0', 0.80), sa_seed=i('sa_seed', 7))

    # ------------------------------------------------------------- planning
    def evaluate_planning(self, points, bearing):
        result = super().evaluate_planning(points, bearing)
        # The base node's timer can fire once before the subclass finishes
        # __init__; guard the very first tick.
        if not hasattr(self, 'escape'):
            return result
        x, y = float(self.pose[0]), float(self.pose[1])
        dist = math.hypot(self.goal_x - x, self.goal_y - y)
        now = time.monotonic()
        self.escape.tick_debug_time(now)
        result = self.escape.update(result, self.pose, dist, now)
        result.escape_mode = self.escape.mode
        result.escape_reason = self.escape.reason
        result.escape_virtual = int(self.escape.virtual_sector)
        result.escape_real_goal = int(self.escape.real_goal_sector)

        if self.escape.mode != self._last_mode:
            self.get_logger().warning(
                f'A3D-E state -> {self.escape.mode}: {self.escape.reason}')
            self._last_mode = self.escape.mode
        if self.escape_csv_writer is not None:
            d = self.escape.debug
            self.escape_csv_writer.writerow([
                f'{self.get_clock().now().nanoseconds * 1e-9:.3f}',
                self.escape.mode, self.escape.reason,
                int(self.escape.virtual_sector), int(self.escape.real_goal_sector),
                f'{dist:.3f}', f'{float(result.v_ratio):.3f}',
                f'{math.degrees(float(result.theta)):.1f}',
                f'{d.h_forward:.3f}', f'{d.escape_time:.2f}'])
            self.escape_csv_file.flush()
        return result

    # --------------------------------------------------------------- status
    def _publish_status(self, result, dist: float, yaw: float) -> None:
        super()._publish_status(result, dist, yaw)
        if not hasattr(self, 'escape_status_pub'):
            return
        payload = {
            'mode': self.escape.mode,
            'reason': self.escape.reason,
            'virtual_sector': int(self.escape.virtual_sector),
            'real_goal_sector': int(self.escape.real_goal_sector),
            'escape_count': int(self.escape.escape_count),
            'best_dist': float(self.escape.best_dist),
            'd1_since': self.escape.d1_since,
            'd4_since': self.escape.d4_since,
            'fail_counts': self.escape.fail_counts.tolist(),
            'h_forward': float(self.escape.debug.h_forward),
        }
        self.escape_status_pub.publish(String(data=json.dumps(payload)))

    def destroy_node(self):
        if getattr(self, 'escape_csv_file', None) is not None:
            self.escape_csv_file.close()
        super().destroy_node()


def main(args=None):
    from rclpy import init, shutdown, spin
    init(args=args)
    node = A3DENode()
    try:
        spin(node)
    finally:
        node.destroy_node()
        shutdown()


if __name__ == '__main__':
    main()
