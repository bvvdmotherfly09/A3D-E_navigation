#!/usr/bin/env python3
"""Mission-level waypoint router for the concave simulation.

This is deliberately a *mission layer*, not part of A3D-E: the local planner
still consumes M1/M2 and does all obstacle avoidance.  The route below is the
V1.5 successful concave path (3/3 arrivals, 0.37-0.43 m truth error): go west
out of the pocket, north around the ridge, then east/down to the goal.

The router publishes ``/goal_pose`` in ENU and advances when the robot is
within ``wp_tolerance`` of the current waypoint.  The A3D-E node resets its
ESCAPE state on every new goal (``on_goal`` override), so a waypoint switch
never leaves stale virtual points behind.
"""
from __future__ import annotations

import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node


class GoalRouter(Node):
    def __init__(self) -> None:
        super().__init__('goal_router')
        raw = str(self.declare_parameter(
            'waypoints',
            '5.0,2.0;5.0,8.0;7.0,13.0;9.0,15.0;13.0,13.0;'
            '17.0,11.0;21.0,8.0;24.0,5.0;26.0,0.0').value)
        self.wps = []
        for item in raw.split(';'):
            item = item.strip()
            if not item:
                continue
            xs, ys = item.split(',')
            self.wps.append((float(xs), float(ys)))
        self.wp_tol = float(self.declare_parameter('wp_tolerance', 6.0).value)
        self.start_delay = float(self.declare_parameter(
            'start_delay', 4.0).value)
        self.goal_topic = str(self.declare_parameter(
            'goal_topic', '/goal_pose').value)
        self.odom_topic = str(self.declare_parameter(
            'odom_topic', '/odom_enu').value)

        self.index = 0
        self.started = False
        self.start_wall = self.get_clock().now().nanoseconds * 1e-9
        self.pose = None

        self.pub = self.create_publisher(PoseStamped, self.goal_topic, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 10)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'goal_router: {len(self.wps)} waypoints, '
            f'tol={self.wp_tol:.1f} m, start_delay={self.start_delay:.1f}s')

    def tick(self) -> None:
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.started:
            if now - self.start_wall >= self.start_delay:
                self.started = True
                self.publish_current()
            return

    def on_odom(self, msg: Odometry) -> None:
        self.pose = (float(msg.pose.pose.position.x),
                     float(msg.pose.pose.position.y))
        if not self.started or self.index >= len(self.wps):
            return
        wx, wy = self.wps[self.index]
        if math.hypot(self.pose[0] - wx, self.pose[1] - wy) <= self.wp_tol:
            self.index += 1
            if self.index < len(self.wps):
                self.publish_current()
            else:
                self.get_logger().info('goal_router: final waypoint reached')

    def publish_current(self) -> None:
        if self.index >= len(self.wps):
            return
        x, y = self.wps[self.index]
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'enu'
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0
        self.pub.publish(msg)
        self.get_logger().info(
            f'goal_router: waypoint {self.index + 1}/{len(self.wps)} '
            f'-> ({x:.1f}, {y:.1f})')


def main(args=None) -> None:
    from rclpy import init, shutdown, spin
    init(args=args)
    node = GoalRouter()
    try:
        spin(node)
    finally:
        node.destroy_node()
        shutdown()


if __name__ == '__main__':
    main()
