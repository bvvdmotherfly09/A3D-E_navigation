#!/usr/bin/env python3
"""ROS 2 node: M1 (FAST-LIO 15 m 3D map) -> M2 (2.5D ground surface).

M1 stays untouched for FAST-LIO.  This node keeps the latest M1 point cloud
and the latest M2 surface in memory at the same time, and republishes M2 in
the output frame for A3D/A3D-E:

    /lio/local_map  (M1, map)  --+
                                  +--> surface_map.build_surface() --> M2 grid
    TF map <- base_link ----------+                                   |
                                                                       v
                                              TF enu <- map --> /a3d/local_surface (ENU)

A3D is configured with ``local_map_topic:=/a3d/local_surface``; it no longer
sees the raw 3D map.  Everything else in A3D/A3D-E is unchanged.
"""
from __future__ import annotations

import json
import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from .surface_map import SurfaceParams, build_surface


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


def _make_cloud(pts: np.ndarray, frame_id: str, stamp) -> PointCloud2:
    arr = np.asarray(pts, dtype=np.float32)
    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.header.stamp = stamp
    msg.height = 1
    msg.width = int(arr.shape[0])
    msg.fields = [
        PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 12
    msg.row_step = msg.point_step * msg.width
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class SurfaceBuilder(Node):
    def __init__(self) -> None:
        super().__init__('surface_builder')

        self.input_topic = str(self.declare_parameter(
            'input_topic', '/lio/local_map').value)
        self.input_frame = str(self.declare_parameter(
            'input_frame', 'map').value)
        self.output_topic = str(self.declare_parameter(
            'output_topic', '/a3d/local_surface').value)
        self.output_frame = str(self.declare_parameter(
            'output_frame', 'enu').value)
        self.base_frame = str(self.declare_parameter(
            'base_frame', 'base_link').value)
        self.rate_hz = float(self.declare_parameter('rate_hz', 5.0).value)
        # Stop publishing when M1 is stale; A3D's own map_timeout then stops
        # planning instead of planning on an old surface.
        self.map_timeout = float(self.declare_parameter('map_timeout', 1.5).value)
        self.log_period = int(self.declare_parameter('log_period', 50).value)
        # Key-frame dump: M1 + M2 + robot pose in ENU, for offline figures.
        self.dump_dir = str(self.declare_parameter('dump_dir', '').value)
        self.dump_every = int(self.declare_parameter('dump_every', 50).value)
        self.dump_max = int(self.declare_parameter('dump_max', 30).value)
        # Freeze M2 while the ENU bridge reports a degraded LIO: rebuilding
        # from a drifted map would move the A3D field with the drift.
        self.health_topic = str(self.declare_parameter(
            'health_topic', '/gnss/align').value)
        self.freeze_on_degraded = bool(self.declare_parameter(
            'freeze_on_degraded', True).value)
        # Keep the last healthy surface for a few seconds after health returns
        # GOOD, instead of rebuilding/freezing every 10 s (30 cycles observed).
        self.freeze_hold = float(self.declare_parameter(
            'freeze_hold', 5.0).value)

        self.params = SurfaceParams(
            resolution=float(self.declare_parameter('resolution', 0.20).value),
            radius=float(self.declare_parameter('radius', 15.0).value),
            max_height_above_robot=float(self.declare_parameter(
                'max_height_above_robot', 3.0).value),
            max_depth_below_robot=float(self.declare_parameter(
                'max_depth_below_robot', 3.0).value),
            min_cell_points=int(self.declare_parameter(
                'min_cell_points', 1).value),
            despike_threshold=float(self.declare_parameter(
                'despike_threshold', 0.20).value),
            despike_std=float(self.declare_parameter(
                'despike_std', 0.12).value),
            despike_passes=int(self.declare_parameter(
                'despike_passes', 1).value),
            min_neighbours=int(self.declare_parameter(
                'min_neighbours', 1).value),
            smooth_passes=int(self.declare_parameter(
                'smooth_passes', 2).value),
            smooth_min_neighbours=int(self.declare_parameter(
                'smooth_min_neighbours', 7).value),
            connect_slope_deg=float(self.declare_parameter(
                'connect_slope_deg', 90.0).value),
            min_component_cells=int(self.declare_parameter(
                'min_component_cells', 15).value),
            keep_disconnected_components=bool(self.declare_parameter(
                'keep_disconnected_components', True).value),
            wall_extent=float(self.declare_parameter('wall_extent', 0.50).value),
        )

        sensor_qos = QoSProfile(
            depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(
            PointCloud2, self.input_topic, self.on_map, sensor_qos)
        self.cloud_pub = self.create_publisher(
            PointCloud2, self.output_topic, sensor_qos)
        self.status_pub = self.create_publisher(
            String, '/a3d/surface_status', 10)
        self.create_subscription(String, self.health_topic, self.on_health, 10)
        self.create_subscription(Bool, '/lio/reset', self.on_lio_reset, 10)
        self.create_timer(1.0 / max(1.0, self.rate_hz), self.tick)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # M1 and M2 both stay resident: M1 as the latest raw cloud, M2 as the
        # latest SurfaceResult (grid + cell-centre points).
        self.m1_points = None
        self.m1_stamp = None
        self.m1_wall = 0.0
        self.m2 = None
        self.pose_map = None
        self.last_build_stamp = None
        self.builds = 0
        self.dumps = 0
        self.health = 'GOOD'
        self.health_wall = 0.0
        self.frozen = False
        self.freeze_until = 0.0
        self._logged_build = -1
        self.tf_warned = False

        self.get_logger().info(
            f'surface_builder: {self.input_topic} ({self.input_frame}) -> '
            f'{self.output_topic} ({self.output_frame}), '
            f'res={self.params.resolution:.2f} m, rate={self.rate_hz:.1f} Hz')

    # ------------------------------------------------------------------ input
    def on_map(self, msg: PointCloud2) -> None:
        pts = _cloud_to_xyz(msg)
        if pts.shape[0] < 20:
            return
        self.m1_points = pts
        self.m1_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.m1_wall = time.monotonic()

    # ------------------------------------------------------------------- TF
    def _lookup(self, target: str, source: str):
        try:
            tr = self.tf_buffer.lookup_transform(target, source, Time())
        except Exception as exc:  # noqa: BLE001
            if not self.tf_warned:
                self.tf_warned = True
                self.get_logger().warning(
                    f'TF {target}<-{source} unavailable: {exc}')
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        return (float(t.x), float(t.y), float(t.z),
                _yaw_from_quat(q.x, q.y, q.z, q.w))

    @staticmethod
    def _transform(pts: np.ndarray, tr) -> np.ndarray:
        if pts.shape[0] == 0:
            return pts
        x, y, z, yaw = tr
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.empty_like(pts)
        out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + x
        out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + y
        out[:, 2] = pts[:, 2] + z
        return out

    def on_lio_reset(self, msg: Bool) -> None:
        if not msg.data:
            return
        # FAST-LIO restarted: the old M1/M2 are in a dead map frame.
        self.m1_points = None
        self.m1_stamp = None
        self.m2 = None
        self.pose_map = None
        self.last_build_stamp = None
        self.frozen = False
        self.health = 'GOOD'
        self.health_wall = time.monotonic()
        self.get_logger().warning('LIO reset: dropped M1/M2; waiting for new map')

    def on_health(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        self.health = str(d.get('health', 'GOOD'))
        self.health_wall = time.monotonic()

    # ------------------------------------------------------------------ tick
    def tick(self) -> None:
        if self.m1_points is None:
            return
        now = time.monotonic()
        m1_stale = now - self.m1_wall > self.map_timeout
        if m1_stale and self.m2 is None:
            return
        # Freeze M2 while the ENU bridge says the LIO is degraded.  The last
        # healthy surface is still republished so A3D does not time out.
        freeze = (self.freeze_on_degraded and self.m2 is not None
                  and now - self.health_wall < 1.5
                  and self.health in ('DEGRADED', 'REANCHOR'))
        if freeze:
            self.freeze_until = now + self.freeze_hold
        freeze = freeze or (self.frozen and now < self.freeze_until)
        # If M1 itself stopped arriving (FAST-LIO lost track), keep the cached
        # M2 alive instead of letting A3D's map_timeout stop the planner: the
        # escape state machine must still be able to act on the last map.
        if m1_stale:
            freeze = True
        if freeze != self.frozen:
            self.frozen = freeze
            self.get_logger().warning(
                f'M2 {"frozen" if freeze else "unfrozen"} '
                f'(LIO health={self.health}, m1_stale={m1_stale})')
        # Rebuild only on a new M1 frame (5 Hz); republish the cached M2 in
        # between so A3D's 16 Hz loop always has a fresh-enough cloud.
        new_frame = (self.m2 is None
                     or self.m1_stamp != self.last_build_stamp)
        if new_frame and not freeze:
            pose = self._lookup(self.input_frame, self.base_frame)
            if pose is None:
                return
            self.pose_map = pose
            t0 = time.perf_counter()
            self.m2 = build_surface(
                self.m1_points, (pose[0], pose[1]), self.params,
                robot_z=pose[2])
            self.last_build_stamp = self.m1_stamp
            self.last_build_ms = (time.perf_counter() - t0) * 1e3
            self.builds += 1
            self.tf_warned = False

        if self.m2 is None or len(self.m2) == 0:
            return

        pts = self.m2.points
        if self.output_frame != self.input_frame:
            tr = self._lookup(self.output_frame, self.input_frame)
            if tr is None:
                return
            pts = self._transform(pts, tr)
        else:
            tr = (0.0, 0.0, 0.0, 0.0)

        if (self.dump_dir and self.dump_every > 0
                and self.dumps < self.dump_max
                and self.builds % max(1, self.dump_every) == 0):
            if self.pose_map is not None:
                self._dump_keyframe(pts, tr, self.pose_map)

        stamp = self.get_clock().now().to_msg()
        self.cloud_pub.publish(_make_cloud(pts, self.output_frame, stamp))
        self.publish_status()

    def _dump_keyframe(self, m2_enu: np.ndarray, tr, pose_map) -> None:
        """Save the 15 m M1, the M2 surface and the robot pose in ENU."""
        import os
        os.makedirs(self.dump_dir, exist_ok=True)
        m1_enu = self._transform(self.m1_points, tr)
        robot = self._transform(np.asarray([pose_map[:3]], dtype=float), tr)[0]
        yaw = float(pose_map[3]) + float(tr[3])
        path = os.path.join(self.dump_dir,
                            f'keyframe_{self.dumps:03d}_t{self.m1_stamp:.1f}.npz')
        np.savez_compressed(
            path, m1=m1_enu, m2=m2_enu,
            pose=np.array([robot[0], robot[1], robot[2], yaw]),
            stamp=float(self.m1_stamp),
            stats=json.dumps(self.m2.stats))
        self.dumps += 1
        self.get_logger().info(
            f'keyframe {self.dumps}/{self.dump_max}: {path} '
            f'(M1={len(m1_enu)}, M2={len(m2_enu)})')

    # ---------------------------------------------------------------- status
    def publish_status(self) -> None:
        s = dict(self.m2.stats)
        s.update({
            'builds': self.builds,
            'build_ms': round(float(getattr(self, 'last_build_ms', 0.0)), 2),
            'm1_stamp': None if self.m1_stamp is None else round(self.m1_stamp, 3),
            'input_frame': self.input_frame,
            'output_frame': self.output_frame,
            'frozen': bool(self.frozen),
            'lio_health': self.health,
        })
        self.status_pub.publish(String(data=json.dumps(s)))
        if (self.log_period > 0 and self.builds % self.log_period == 1
                and self._logged_build != self.builds):
            self._logged_build = self.builds
            self.get_logger().info(
                f'M2: in={s["n_in"]} out={s["n_out"]} cells={s["n_cells"]} '
                f'comp={s["components"]}/{s["kept_components"]} '
                f'spikes={s["n_spikes"]} iso={s["n_isolated"]} '
                f'walls={s["wall_cells"]} build={s["build_ms"]:.1f}ms')


def main(args=None) -> None:
    from rclpy import init, shutdown, spin
    init(args=args)
    node = SurfaceBuilder()
    try:
        spin(node)
    finally:
        node.destroy_node()
        shutdown()


if __name__ == '__main__':
    main()
