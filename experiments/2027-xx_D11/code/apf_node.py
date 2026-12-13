#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Classic artificial-potential-field baseline for the D11 external comparison.

Same observation pipeline and same 24-sector discretisation as the A3D nodes:
the local cloud in the odom frame is reduced to the closest obstacle per sector,
and the repulsive force is computed per sector from that closest point.

Interface (identical to a3d_node for the harness):
  params : goal_x, goal_y, v_max, control_rate_hz, goal_tolerance, odom_topic,
           cloud_topic, n_sectors, max_range, d0, k_att, eta, z_min, z_max,
           k_yaw, w_max, log_period
  inputs : sensor_msgs/PointCloud2  (cloud_topic, odom frame)
           nav_msgs/Odometry        (odom_topic, planned pose)
  outputs: geometry_msgs/Twist     (/cmd_vel, drive_mode=velocity semantics)

Log lines (parsed by the T-24 harness):
  [APF] frame=<n> dist=<m> v=<m/s> w=<rad/s> sectors=<n_sectors_hit> dmin=<m>
  [APF] ARRIVED dist=<m>
  [APF] TIMEOUT dist=<m>
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
try:
    from sensor_msgs_py import point_cloud2
except ImportError:  # ROS2 distributions that still ship the helper in sensor_msgs
    from sensor_msgs import point_cloud2
from rclpy.qos import qos_profile_sensor_data


def wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class ApfNode(Node):
    def __init__(self):
        super().__init__('apf_node')
        self.declare_parameter('goal_x', 0.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('v_max', 0.28)
        self.declare_parameter('control_rate_hz', 16.0)
        self.declare_parameter('goal_tolerance', 0.5)
        self.declare_parameter('odom_topic', '/odom_rel')
        self.declare_parameter('cloud_topic', '/livox/lidar/points_odom')
        self.declare_parameter('n_sectors', 24)
        self.declare_parameter('max_range', 6.0)
        self.declare_parameter('d0', 1.2)
        self.declare_parameter('k_att', 1.0)
        self.declare_parameter('eta', 0.6)
        self.declare_parameter('z_min', -0.35)
        self.declare_parameter('z_max', 1.6)
        self.declare_parameter('k_yaw', 1.6)
        self.declare_parameter('w_max', 0.8)
        self.declare_parameter('log_period', 0.5)
        self.declare_parameter('timeout_s', 0.0)

        gp = self.get_parameter
        self.goal = np.array([float(gp('goal_x').value), float(gp('goal_y').value)])
        self.v_max = float(gp('v_max').value)
        self.goal_tol = float(gp('goal_tolerance').value)
        self.n_sectors = int(gp('n_sectors').value)
        self.max_range = float(gp('max_range').value)
        self.d0 = float(gp('d0').value)
        self.k_att = float(gp('k_att').value)
        self.eta = float(gp('eta').value)
        self.z_min = float(gp('z_min').value)
        self.z_max = float(gp('z_max').value)
        self.k_yaw = float(gp('k_yaw').value)
        self.w_max = float(gp('w_max').value)
        self.log_period = float(gp('log_period').value)
        self.timeout_s = float(gp('timeout_s').value)

        self.points = np.zeros((0, 3), dtype=np.float64)
        self.cloud_count = 0
        self.pose = None
        self.yaw = 0.0
        self.frame = 0
        self.arrived = False
        self.timed_out = False
        self._last_log = 0.0
        self._t0 = self.get_clock().now()

        self.create_subscription(PointCloud2, gp('cloud_topic').value, self.on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, gp('odom_topic').value, self.on_odom, 20)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        rate = max(1.0, float(gp('control_rate_hz').value))
        self.create_timer(1.0 / rate, self.control_step)
        self.get_logger().info('APF ready goal=(%.2f, %.2f) v_max=%.2f' % (self.goal[0], self.goal[1], self.v_max))

    # ---------------------------------------------------------------- inputs
    def on_cloud(self, msg):
        self.cloud_count += 1
        if self.cloud_count <= 2:
            self.get_logger().info('[APF] cloud msg=%d frame=%s w=%d h=%d'
                                   % (self.cloud_count, msg.header.frame_id,
                                      int(msg.width), int(msg.height)))
        try:
            data = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            raw = np.asarray(list(data))
            if raw.dtype.names:
                points = np.stack([raw[name] for name in ('x', 'y', 'z')], axis=1).astype(np.float64)
            elif raw.ndim == 2:
                points = raw[:, :3].astype(np.float64)
            else:
                points = np.zeros((0, 3), dtype=np.float64)
        except Exception as error:  # noqa: BLE001
            self.cloud_errors = getattr(self, 'cloud_errors', 0) + 1
            if self.cloud_errors <= 3:
                self.get_logger().warn('[APF] cloud parse error: %r' % (error,))
            return
        if points.size == 0:
            self.points = points.reshape(0, 3)
            return
        keep = (points[:, 2] >= self.z_min) & (points[:, 2] <= self.z_max)
        keep &= np.hypot(points[:, 0], points[:, 1]) <= self.max_range
        self.points = points[keep]
        self.cloud_count += 0  # count already incremented in the entry log
        if self.cloud_count in (1, 10, 50) or self.cloud_count % 200 == 0:
            self.get_logger().info(
                '[APF] clouds=%d raw=%d kept=%d zmin=%.2f zmax=%.2f'
                % (self.cloud_count, points.shape[0], self.points.shape[0],
                   float(points[:, 2].min()), float(points[:, 2].max())))

    def on_odom(self, msg):
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        self.pose = np.array([position.x, position.y])
        siny = 2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        cosy = 1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        self.yaw = math.atan2(siny, cosy)

    # --------------------------------------------------------------- control
    def control_step(self):
        cmd = Twist()
        now = self.get_clock().now()
        if self.timeout_s > 0.0:
            elapsed = (now - self._t0).nanoseconds / 1e9
            if elapsed > self.timeout_s and not self.arrived:
                self.timed_out = True
        if self.pose is None:
            self.cmd_pub.publish(cmd)
            return

        delta = self.goal - self.pose
        dist_goal = float(np.hypot(delta[0], delta[1]))
        if dist_goal <= self.goal_tol and not self.arrived:
            self.arrived = True
            self.cmd_pub.publish(cmd)
            self.get_logger().info('[APF] ARRIVED dist=%.3f' % dist_goal)
            return
        if self.arrived or self.timed_out:
            self.cmd_pub.publish(cmd)
            return

        # attractive force (unit)
        force = self.k_att * delta / max(dist_goal, 1e-6)

        # sector-wise repulsive force from the closest point of each sector
        sector_min = np.full(self.n_sectors, np.inf)
        sectors_hit = 0
        dmin = float('inf')
        if self.points.shape[0] > 0:
            rel = self.points[:, :2] - self.pose
            distances = np.hypot(rel[:, 0], rel[:, 1])
            valid = distances > 0.05
            if valid.any():
                rel = rel[valid]
                distances = distances[valid]
                bearings = np.arctan2(rel[:, 1], rel[:, 0])
                step = 2.0 * math.pi / self.n_sectors
                indices = (np.floor((bearings + math.pi) / step).astype(int)) % self.n_sectors
                np.minimum.at(sector_min, indices, distances)
                dmin = float(sector_min.min())
                sectors_hit = int(np.isfinite(sector_min).sum())
                for index in range(self.n_sectors):
                    distance = sector_min[index]
                    if not np.isfinite(distance) or distance >= self.d0:
                        continue
                    angle = -math.pi + (index + 0.5) * step
                    away = -np.array([math.cos(angle), math.sin(angle)])  # point -> robot
                    magnitude = self.eta * (1.0 / max(distance, 1e-3) - 1.0 / self.d0) / max(distance, 1e-3) ** 2
                    force = force + magnitude * away

        theta_desired = math.atan2(force[1], force[0])
        heading_error = wrap_angle(theta_desired - self.yaw)
        angular = max(-self.w_max, min(self.w_max, self.k_yaw * heading_error))

        clearance = 1.0 if dmin > 0.9 else max(0.0, dmin / 0.9)
        linear = self.v_max * max(0.0, math.cos(heading_error)) * clearance

        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)

        self.frame += 1
        elapsed = (now - self._t0).nanoseconds / 1e9
        if elapsed - self._last_log >= self.log_period:
            self._last_log = elapsed
            self.get_logger().info(
                '[APF] frame=%d dist=%.3f v=%.3f w=%.3f sectors=%d dmin=%.2f'
                % (self.frame, dist_goal, linear, angular, sectors_hit,
                   dmin if math.isfinite(dmin) else -1.0))
            if self.timed_out:
                self.get_logger().info('[APF] TIMEOUT dist=%.3f' % dist_goal)


def main(args=None):
    rclpy.init(args=args)
    node = ApfNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
