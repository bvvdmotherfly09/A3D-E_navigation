"""V1.5 localmap + /odom/IMU source for the common A3D planner.

This file is the *only* V1.5 code used by the unified comparison planner.  The
A3D/A3D-E algorithm lives in the common node; this source only produces:

    pose = (x, y, z, yaw)          in the odom frame
    world_points = Nx3             in the odom frame, gravity aligned

The map is the V1.5 robot-centric 2.5D LocalMap (0.15 m, R=15 m, distance
window 10 m).  Its ``extract()`` returns body-frame points; they are rotated
back into odom with the same pose so the common planner can call
``map_to_level_body`` exactly like it does for M2.
"""
from __future__ import annotations

import math
import time
from collections import deque

import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import Imu, PointCloud2

from .a3d_core import align_up_to_z, quat_to_matrix, up_from_imu_quaternion
from .local_map_v15 import LocalMap
from .yaw_fusion import YawFusion, YawFusionParams, wrap_angle


def _quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    n = int(msg.width) * int(msg.height)
    if n == 0 or not msg.data:
        return np.empty((0, 3))
    offsets = {f.name: f.offset for f in msg.fields}
    if not {'x', 'y', 'z'} <= set(offsets):
        return np.empty((0, 3))
    step = int(msg.point_step)
    buf = msg.data

    def column(name: str) -> np.ndarray:
        return np.ndarray((n,), dtype=np.float32, buffer=buf,
                          offset=offsets[name], strides=(step,)).astype(np.float64)

    pts = np.stack([column('x'), column('y'), column('z')], axis=1)
    return pts[np.isfinite(pts).all(axis=1)]




def body_to_world(points: np.ndarray, pose) -> np.ndarray:
    """Rotate gravity-aligned body points into the odom map frame.

    LocalMap.extract() returns (bx, by, bz) relative to the robot.  The common
    planner consumes world-frame points, exactly like it consumes M2, so this
    is the only place the V1.5 source changes representation.
    """
    pts = np.asarray(points, dtype=float)
    if pts.size == 0:
        return pts.reshape(0, 3)
    c, s = math.cos(float(pose[3])), math.sin(float(pose[3]))
    bx, by, bz = pts[:, 0], pts[:, 1], pts[:, 2]
    wx = c * bx - s * by + float(pose[0])
    wy = s * bx + c * by + float(pose[1])
    wz = bz + float(pose[2])
    return np.stack([wx, wy, wz], axis=1)


class SourceV15:
    """V1.5 local map + odometry source adapter."""

    name = 'localmap_v15'
    frame = 'odom'

    def __init__(self, node) -> None:
        self.node = node
        self.cloud_topic = str(node.declare_parameter(
            'cloud_topic', '/livox/lidar/points').value)
        self.imu_topic = str(node.declare_parameter(
            'imu_topic', '/livox/imu').value)
        self.odom_topic = str(node.declare_parameter(
            'odom_topic', '/odom').value)
        self.use_odom_twist = bool(node.declare_parameter(
            'use_odom_twist', True).value)
        self.base_frame = str(node.get_parameter('base_frame').value)

        self.map_enabled = bool(node.declare_parameter(
            'map_enabled', True).value)
        self.use_map_for_a3d = bool(node.declare_parameter(
            'use_map_for_a3d', True).value)
        self.map_res = float(node.declare_parameter('map_res', 0.15).value)
        self.map_half_extent = float(node.declare_parameter(
            'map_half_extent', 60.0).value)
        self.map_radius = float(node.declare_parameter(
            'map_radius', 15.0).value)
        self.map_window = float(node.declare_parameter(
            'map_window', 40.0).value)
        self.map_window_mode = str(node.declare_parameter(
            'map_window_mode', 'distance').value).lower()
        self.map_window_dist = float(node.declare_parameter(
            'map_window_dist', 10.0).value)
        self.map_window_ticks = int(node.declare_parameter(
            'map_window_ticks', 400).value)
        self.icp_iters = int(node.declare_parameter('icp_iters', 6).value)
        self.icp_mode = str(node.declare_parameter('icp_mode', 'none').value)
        self.max_point_range = float(node.declare_parameter(
            'max_point_range', 13.0).value)
        self.min_point_range = float(node.declare_parameter(
            'min_point_range', 0.5).value)
        self.source_warmup_frames = int(node.declare_parameter(
            'source_warmup_frames', 10).value)

        # ---- yaw source (P0) ------------------------------------------------
        # 'imu'    : legacy behaviour, pose[3] = IMU yaw every frame.
        # 'fused'  : bias-corrected absolute yaw + ZARU.  Opt-in for the P0
        #            validation runs; 'imu' remains the default so the 36-run
        #            paper comparison stays reproducible.
        # 'odom'   : integrate /odom twist.angular.z only (diagnostic).
        self.yaw_source = str(node.declare_parameter(
            'yaw_source', 'imu').value).lower()
        if self.yaw_source not in ('imu', 'fused', 'odom'):
            raise ValueError(f'unknown yaw_source {self.yaw_source!r}')
        self.yaw_imu_offset = float(node.declare_parameter(
            'yaw_imu_offset', 0.0).value)
        self.yaw_imu_scale = float(node.declare_parameter(
            'yaw_imu_scale', 1.0).value)
        self.yaw_odom_scale = float(node.declare_parameter(
            'yaw_odom_scale', 1.0).value)
        self.yaw_static_lin = float(node.declare_parameter(
            'yaw_static_lin', 0.02).value)
        self.yaw_static_ang = float(node.declare_parameter(
            'yaw_static_ang', 0.03).value)
        self.yaw_static_hold = float(node.declare_parameter(
            'yaw_static_hold', 1.0).value)
        self.yaw_bias_tau = float(node.declare_parameter(
            'yaw_bias_tau', 5.0).value)
        self.yaw_est = YawFusion(YawFusionParams(
            mode=self.yaw_source,
            imu_yaw_offset=self.yaw_imu_offset,
            imu_yaw_scale=self.yaw_imu_scale,
            odom_yaw_scale=self.yaw_odom_scale,
            static_lin=self.yaw_static_lin,
            static_ang=self.yaw_static_ang,
            static_hold=self.yaw_static_hold,
            bias_tau=self.yaw_bias_tau,
        ))

        self.imu_q = None
        self.imu_acc = None
        self.imu_gyro = None
        self.imu_hist = deque(maxlen=600)
        self.cloud_imu_q = None
        self.cloud_imu_acc = None
        self.odom = None
        self.odom_xy = np.zeros(2)
        self.last_odom_stamp = None
        self.map = (LocalMap(res=self.map_res, half_extent=self.map_half_extent,
                             radius=self.map_radius, window=self.map_window,
                             window_mode=self.map_window_mode,
                             window_dist=self.map_window_dist,
                             window_ticks=self.map_window_ticks)
                    if self.map_enabled else None)
        self.pose = np.zeros(4)
        self.stamp = 0.0
        self.world = np.empty((0, 3))
        self.frames = 0
        self.latest_wall = 0.0

        sensor_qos = QoSProfile(depth=5,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST)
        node.create_subscription(PointCloud2, self.cloud_topic,
                                 self.on_cloud, sensor_qos)
        node.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
        node.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        node.get_logger().info(
            f'SourceV15: cloud={self.cloud_topic} odom={self.odom_topic} '
            f'map_res={self.map_res:.2f} window={self.map_window_dist:.0f}m '
            f'icp={self.icp_mode} yaw={self.yaw_source}')

    # ------------------------------------------------------------- interface
    def pose_and_stamp(self):
        return self.pose.copy(), float(self.stamp)

    def world_points(self) -> np.ndarray:
        return self.world

    def fresh(self) -> bool:
        return time.monotonic() - self.latest_wall <= 0.8

    def status(self) -> dict:
        cells = int((self.map.cnt > 0).sum()) if self.map is not None else 0
        return {
            'source': self.name,
            'frame': self.frame,
            'map_cells': cells,
            'icp_rmse': (float(self.map.stats.icp_rmse)
                         if self.map is not None else float('nan')),
            'frames': self.frames,
            'map_points': int(len(self.world)),
            **self.yaw_est.status(),
        }

    # ------------------------------------------------------------- callbacks
    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.imu_q = (q.x, q.y, q.z, q.w)
        a = msg.linear_acceleration
        self.imu_acc = np.array([a.x, a.y, a.z])
        g = msg.angular_velocity
        self.imu_gyro = np.array([g.x, g.y, g.z])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0.0:
            self.imu_hist.append((stamp, self.imu_q, self.imu_acc,
                                  self.imu_gyro))

    def _imu_at(self, stamp: float):
        if not self.imu_hist or stamp <= 0.0:
            return self.imu_q, self.imu_acc, self.imu_gyro
        best = min(self.imu_hist, key=lambda item: abs(item[0] - stamp))
        return best[1], best[2], best[3]

    def _yaw_inputs(self, msg: Odometry, stamp: float):
        """IMU yaw and gyro z at the *odometry* time stamp.

        Using the latest IMU sample instead of the one belonging to the odom
        stamp adds a heading error proportional to yaw rate and transport
        delay; it is small per frame but systematic while turning.
        """
        if self.yaw_source == 'imu':
            # Exact legacy path: the latest IMU sample, not the time-aligned
            # one, so the 36-run comparison remains reproducible.
            q, gyro = self.imu_q, self.imu_gyro
        else:
            q, _, gyro = self._imu_at(stamp)
        if q is not None and np.linalg.norm(q) > 0.5:
            yaw_imu = _quat_yaw(*q)
            wz_gyro = float(gyro[2]) if gyro is not None else None
        else:
            q = msg.pose.pose.orientation
            yaw_imu = _quat_yaw(q.x, q.y, q.z, q.w)
            wz_gyro = None
        return yaw_imu, wz_gyro

    def on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.node.get_clock().now().nanoseconds * 1e-9
        dt = 0.0
        if self.last_odom_stamp is None:
            self.last_odom_stamp = stamp
        else:
            dt = stamp - self.last_odom_stamp
            self.last_odom_stamp = stamp
            if dt <= 0.0 or dt > 0.2:
                return

        yaw_imu, wz_gyro = self._yaw_inputs(msg, stamp)
        wz_odom = float(msg.twist.twist.angular.z)
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        self.yaw_est.update(stamp, vx, wz_gyro, wz_odom, yaw_imu)

        if not self.use_odom_twist:
            return
        yaw = self.yaw_est.yaw
        c, s = math.cos(yaw), math.sin(yaw)
        self.odom_xy[0] += (c * vx - s * vy) * dt
        self.odom_xy[1] += (s * vx + c * vy) * dt

    def _gravity_up(self):
        q = self.cloud_imu_q if self.cloud_imu_q is not None else self.imu_q
        if q is not None and np.linalg.norm(q) > 0.5:
            try:
                return up_from_imu_quaternion(*q)
            except Exception:  # noqa: BLE001
                pass
        acc = (self.cloud_imu_acc if self.cloud_imu_acc is not None
               else self.imu_acc)
        if acc is not None:
            if acc[2] < 0:
                acc = -acc
            n = np.linalg.norm(acc)
            if n > 1e-3:
                return acc / n
        return None

    def on_cloud(self, msg: PointCloud2) -> None:
        if self.odom is None:
            return
        pts = _cloud_to_xyz(msg)
        if pts.shape[0] < 50:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.cloud_imu_q, self.cloud_imu_acc, _ = self._imu_at(stamp)

        frame = msg.header.frame_id or 'livox_frame'
        if frame != self.base_frame:
            try:
                tr = self.node.tf_buffer.lookup_transform(
                    self.base_frame, frame, Time())
            except Exception as exc:  # noqa: BLE001
                self.node.get_logger().warn(
                    f'SourceV15 TF {self.base_frame}<-{frame} failed: {exc}',
                    throttle_duration_sec=2.0)
                return
            t = tr.transform.translation
            q = tr.transform.rotation
            R = quat_to_matrix(q.x, q.y, q.z, q.w)
            pts = pts @ R.T + np.array([t.x, t.y, t.z])

        up = self._gravity_up()
        if up is not None:
            pts = pts @ align_up_to_z(up).T

        pose_msg = self.odom.pose.pose
        if self.use_odom_twist:
            odom_xy = self.odom_xy.copy()
        else:
            odom_xy = np.array([pose_msg.position.x, pose_msg.position.y])
        if (self.yaw_source == 'fused' and self.yaw_est.valid
                and abs(stamp - self.yaw_est.stamp) < 0.5):
            # Use the IMU yaw at the cloud stamp (not the odom-stamp value) so
            # the map pose does not lag by one odom period, and add the slow
            # bias correction from the estimator.
            if (self.cloud_imu_q is not None
                    and np.linalg.norm(self.cloud_imu_q) > 0.5):
                yaw = wrap_angle(_quat_yaw(*self.cloud_imu_q)
                                 + self.yaw_imu_offset
                                 + self.yaw_est.yaw_corr)
            else:
                yaw = self.yaw_est.yaw
        elif self.yaw_source == 'odom':
            yaw = _quat_yaw(pose_msg.orientation.x,
                            pose_msg.orientation.y,
                            pose_msg.orientation.z,
                            pose_msg.orientation.w)
        elif (self.cloud_imu_q is not None
              and np.linalg.norm(self.cloud_imu_q) > 0.5):
            yaw = wrap_angle(_quat_yaw(*self.cloud_imu_q)
                             + self.yaw_imu_offset)
        else:
            yaw = _quat_yaw(pose_msg.orientation.x,
                            pose_msg.orientation.y,
                            pose_msg.orientation.z,
                            pose_msg.orientation.w)
        rr = np.hypot(pts[:, 0], pts[:, 1])
        scan = pts[(rr <= self.max_point_range) & (rr >= self.min_point_range)]

        if self.map is not None:
            if self.frames < self.source_warmup_frames:
                self.map.predict(odom_xy, yaw)
                self.map.pose[2] = 0.0
                self.map.pose[3] = yaw
                pose = self.map.pose.copy()
                pts_body = scan
            else:
                self.map.predict(odom_xy, yaw)
                if int((self.map.cnt > 0).sum()) >= 60:
                    pose, _ = self.map.register(scan, self.map.pose.copy(),
                                                iters=self.icp_iters,
                                                mode=self.icp_mode)
                else:
                    pose = self.map.pose.copy()
                self.map.pose = pose
                self.map.insert(scan, pose, stamp)
                if self.frames % 5 == 0:
                    self.map.prune(stamp)
                if self.use_map_for_a3d:
                    pts_body = self.map.extract(pose, self.node.params.r_max + 1.0)
                else:
                    pts_body = scan
        else:
            pose = np.array([odom_xy[0], odom_xy[1], 0.0, yaw])
            pts_body = scan
        if len(pts_body) < 40:
            pts_body = scan
        self.pose = np.asarray(pose, dtype=float)
        self.stamp = float(stamp)

        # body -> odom, so the common planner can treat this exactly like M2
        self.world = body_to_world(pts_body, pose)
        self.latest_wall = time.monotonic()
        self.frames += 1
        self.node.latest_map_world = self.world
        self.node.latest_wall = self.latest_wall
        self.node.latest_stamp = stamp
        self.node.source_pose = self.pose
        self.node.source_stamp = stamp
        self.node.source_map_points = int(len(self.world))
