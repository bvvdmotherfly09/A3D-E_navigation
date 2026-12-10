#!/usr/bin/env python3
"""ROS 2 wrapper for the A3D attractive free-space field.

A3DE data flow (V2, FAST-LIO2 based):

    /livox/lidar/points ──► fast_lio (iEKF, tight coupling)
                                 ├─ TF  map -> lio_body -> base_link
                                 ├─ /lio/odometry
                                 └─ /lio/local_map   (15 m sphere, map frame)
                                              │
    A3D node: TF pose + local map ──► crop 6 m ──► level body frame
                                              │
              SS-Map → DBSCAN → SVD → TFSI/TFSH/TFSF → λ → v_R/θ_R
                                              │
                              /a3d/motion_setpoint → lower_bridge

There is deliberately no wheel-odometry / IMU-leveling / height-ICP code here:
the pose comes from FAST-LIO's tightly-coupled iEKF, and the map is FAST-LIO's
ikd-Tree (15 m sphere) transformed into the gravity-aligned base frame.
"""

import json
import math
import os
import pickle
import time
from collections import deque
from dataclasses import asdict

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Bool, Float32, String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .a3d_core import A3DParams, evaluate, map_to_level_body, motion_command
from .pose_predictor import PosePredictor, PredictorParams
from .scan import ScanController, ScanParams


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    """Fast PointCloud2 -> (P,3) float64, dropping non-finite points."""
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


class A3DNode(Node):
    def __init__(self) -> None:
        super().__init__('a3d_node')

        # ---- source / frames ------------------------------------------------
        # The unified comparison keeps one A3D/A3D-E implementation and swaps
        # only the low-level source: V1.5 LocalMap+/odom or FAST-LIO2+M2+ENU.
        self.source_name = str(self.declare_parameter(
            'source', 'fastlio_m2').value).lower()
        if self.source_name not in ('fastlio_m2', 'localmap_v15'):
            raise ValueError(f'unknown source {self.source_name!r}')
        # FAST-LIO owns the point cloud map; A3D only consumes its 15 m sphere.
        self.local_map_topic = self.declare_parameter(
            'local_map_topic', '/lio/local_map').value
        self.map_frame = self.declare_parameter('map_frame', 'map').value
        if self.source_name == 'localmap_v15':
            # V1.5 LocalMap is built in odom.  V3 optionally re-expresses the
            # pose and the map in ENU via the GNSS EKF inside SourceV15.
            self.localmap_frame = str(self.declare_parameter(
                'localmap_frame', 'odom').value).lower()
            if self.localmap_frame not in ('odom', 'enu'):
                raise ValueError(
                    f'unknown localmap_frame {self.localmap_frame!r}')
            self.map_frame = self.localmap_frame
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        self.map_timeout = float(
            self.declare_parameter('map_timeout', 1.0).value)
        # Optional absolute goal geometry: LIO drifts on featureless planes, so
        # a smoothed GNSS position corrects only the goal bearing/distance.
        # The local map and the pose used for the map transform stay LIO.
        self.use_gnss_goal = bool(
            self.declare_parameter('use_gnss_goal', True).value)
        self.gnss_topic = self.declare_parameter('gnss_topic', '/gnss/fix').value
        self.gnss_offset = np.zeros(2)
        self.gnss_xy = None
        self.gnss_stamp = 0.0
        self.gnss_origin = None

        # ---- pose decoupling (fr1 = LIO anchor, fr2 = control) --------------
        # Between two FAST-LIO frames the pose is dead-reckoned from the last
        # track command; every LIO frame hard-overwrites it.  See
        # docs/A3DE_POSE_DECOUPLING.md.
        self.predictor = PosePredictor(PredictorParams(
            enabled=bool(self.declare_parameter('pose_predict', True).value),
            max_dt=float(self.declare_parameter('predict_max_dt', 0.25).value),
            v_scale=float(self.declare_parameter('predict_v_scale', 1.0).value),
            w_scale=float(self.declare_parameter('predict_w_scale', 1.0).value),
            reset_blend=float(
                self.declare_parameter('predict_reset_blend', 1.0).value),
            pose_rate_hz=float(
                self.declare_parameter('pose_update_hz', 0.0).value),
            max_correction=float(
                self.declare_parameter('predict_max_correction', 0.0).value),
        ))
        self._last_tick = time.monotonic()
        self._last_cmd_v = 0.0
        self._last_cmd_w = 0.0
        self._lio_stamp = 0.0

        # ---- task -----------------------------------------------------------
        self.goal_x = float(self.declare_parameter('goal_x', 25.0).value)
        self.goal_y = float(self.declare_parameter('goal_y', 0.0).value)
        self.goal_tol = float(self.declare_parameter('goal_tolerance', 1.0).value)

        # ---- controller -----------------------------------------------------
        self.v_max = float(self.declare_parameter('v_max', 0.28).value)
        self.v_min = float(self.declare_parameter('v_min', 0.18).value)
        self.yaw_gain = float(self.declare_parameter('yaw_gain', 1.6).value)
        self.max_yaw_rate = float(self.declare_parameter('max_yaw_rate', 0.8).value)
        self.turn_in_place = float(self.declare_parameter('turn_in_place_angle', 1.1).value)
        self.deadlock_v = float(self.declare_parameter('deadlock_v_ratio', 0.02).value)
        self.lookahead = float(self.declare_parameter('lookahead', 1.0).value)
        self.theta_lpf = float(self.declare_parameter('theta_lpf', 0.6).value)
        self.goal_envelope = float(self.declare_parameter('goal_envelope', 0.0).value)
        # 'velocity' = direct /cmd_vel (simulation track controller)
        # 'angle'    = stream small F/L/R actions to the real lower controller
        self.drive_mode = str(self.declare_parameter('drive_mode', 'angle').value).lower()
        # Legacy lower-bridge action spin (off: the node-level SCAN below is used)
        self.startup_spin = bool(self.declare_parameter('startup_spin', False).value)
        self.startup_spin_timeout = float(
            self.declare_parameter('startup_spin_timeout', 60.0).value)
        # In-place 360 deg scan (fills the LIO map before navigation / escape).
        self.scan = ScanController(ScanParams(
            enabled=bool(self.declare_parameter('scan_enabled', True).value),
            rate=float(self.declare_parameter('scan_rate', 0.6).value),
            angle_deg=float(self.declare_parameter('scan_angle_deg', 360.0).value),
            timeout=float(self.declare_parameter('scan_timeout', 45.0).value),
            before_escape=bool(
                self.declare_parameter('scan_before_escape', True).value),
        ))
        self.scan_done = not self.scan.params.enabled
        # 上电即自转 360° 在我们这台车上不安全（没有目标、操作员未必在旁边）。
        # ``scan_startup=false`` 只跳过**启动**那一次；逃逸前扫描
        # （``scan_before_escape``）仍然生效 —— 那时候一定已经有目标了。
        self.scan_startup = bool(
            self.declare_parameter('scan_startup', True).value)
        if self.scan.params.enabled and not self.scan_startup:
            self.scan_done = True
        self._scan_escape_id = -1
        self.last_result = None

        # ---- A3D parameters -------------------------------------------------
        self.params = A3DParams(
            n_sectors=int(self.declare_parameter('n_sectors', 24).value),
            robot_width=float(self.declare_parameter('robot_width', 0.57).value),
            robot_length=float(self.declare_parameter('robot_length', 0.28).value),
            r_min=float(self.declare_parameter('r_min', 1.0).value),
            r_max=float(self.declare_parameter('r_max', 6.0).value),
            cell_size=float(self.declare_parameter('cell_size', 1.0).value),
            r_pitch_up_deg=float(
                self.declare_parameter('r_pitch_up_deg', 10.0).value),
            r_pitch_down_deg=float(
                self.declare_parameter('r_pitch_down_deg', 5.0).value),
            r_roll_deg=float(self.declare_parameter('r_roll_deg', 5.0).value),
            min_points=int(self.declare_parameter('min_points', 6).value),
            max_cell_height_range=float(
                self.declare_parameter('max_cell_height_range', 0.45).value),
            slope_mode=str(self.declare_parameter('slope_mode', 'directional').value),
            steering_mode=str(self.declare_parameter('steering_mode', 'sigmoid').value),
            lambda_min=float(self.declare_parameter('lambda_min', 0.20).value),
            lambda_max=float(self.declare_parameter('lambda_max', 2.00).value),
            sigmoid_k=float(self.declare_parameter('sigmoid_k', 1.2).value),
            sigmoid_center_frac=float(self.declare_parameter('sigmoid_center_frac', 0.06).value),
            flatness_threshold=float(
                self.declare_parameter('flatness_threshold', 0.93).value),
            goal_envelope=self.goal_envelope,
            min_path_cells=int(self.declare_parameter('min_path_cells', 2).value),
            require_near_cell=bool(
                self.declare_parameter('require_near_cell', True).value),
            h_mode=str(self.declare_parameter('h_mode', 'valid_mean').value),
        )

        # ---- local map (owned by FAST-LIO, 15 m sphere) ---------------------
        self.a3d_voxel = float(self.declare_parameter('a3d_voxel', 0.20).value)
        self.params.dbscan_enabled = bool(self.declare_parameter('dbscan_enabled', True).value)
        self.params.dbscan_eps = float(self.declare_parameter('dbscan_eps', 0.35).value)
        self.params.dbscan_min_samples = int(
            self.declare_parameter('dbscan_min_samples', 3).value)
        self.params.gap_threshold = float(self.declare_parameter('gap_threshold', 0.40).value)

        self.debug_dir = str(self.declare_parameter('debug_dir', '').value)
        self.dump_every = int(self.declare_parameter('dump_every', 50).value)
        self.dump_max = int(self.declare_parameter('dump_max', 4).value)

        self.log_csv = os.path.expanduser(str(self.declare_parameter('log_csv', '').value))
        self.marker_z = float(self.declare_parameter('marker_z', -0.35).value)
        self.debug_period = int(self.declare_parameter('debug_period', 20).value)
        self.dump_npy = self.declare_parameter('dump_npy', '').value
        self.warmup_frames = int(self.declare_parameter('warmup_frames', 60).value)

        # ---- state ----------------------------------------------------------
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.frames = 0
        self.dumps = 0
        self.latest_stamp = 0.0
        self.latest_wall = 0.0
        self.latest_map_world = None
        self.pose = np.zeros(4)
        # Source anchor (V15 fills these in its cloud callback; V2 uses TF).
        self.source = None
        self.source_pose = None
        self.source_stamp = 0.0
        self.source_map_points = 0
        self.control_rate_hz = float(
            self.declare_parameter('control_rate_hz', 16.0).value)
        # Navigation-failure watchdog (A3D baseline only; A3D-E disables it).
        self.failure_watchdog = bool(
            self.declare_parameter('failure_watchdog', True).value)
        self.failure_window = float(
            self.declare_parameter('failure_window', 10.0).value)
        self.failure_displacement = float(
            self.declare_parameter('failure_displacement', 0.5).value)
        self.failure_v_ratio = float(
            self.declare_parameter('failure_v_ratio', 0.005).value)
        self.failure_hold = float(
            self.declare_parameter('failure_hold', 10.0).value)
        self.failure_osc_count = int(
            self.declare_parameter('failure_osc_count', 3).value)
        self.failure_osc_angle_deg = float(
            self.declare_parameter('failure_osc_angle_deg', 90.0).value)
        self.failure_grace = float(
            self.declare_parameter('failure_grace', 5.0).value)
        self.failed = False
        self.failure_reason = ''
        self.nav_start = None
        self.failure_low_since = None
        self.failure_pose_hist = deque()
        self.failure_theta_hist = deque()
        self.theta_filt = None
        self.proc_ms = 0.0
        self.state = 'NAVIGATE'
        self.low_v_count = 0
        self.spin_done = not (self.drive_mode == 'angle' and self.startup_spin)
        self.spin_start = None
        self.csv_file = None
        self.csv_writer = None

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST)

        if self.source_name == 'localmap_v15':
            from .source_v15 import SourceV15
            self.source = SourceV15(self)
        else:
            self.create_subscription(PointCloud2, self.local_map_topic,
                                     self.on_local_map, sensor_qos)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        if self.use_gnss_goal:
            self.create_subscription(NavSatFix, self.gnss_topic, self.on_gnss, 20)
        spin_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/a3d/startup_spin_done',
                                 self.on_spin_done, spin_qos)
        self.create_timer(1.0 / max(1.0, self.control_rate_hz), self._control_step)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.motion_pub = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)
        # Predicted (fr2) pose for diagnostics; the map itself stays LIO's.
        self.odom_pub = self.create_publisher(Odometry, '/a3d/odometry', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/a3d/markers', 10)
        self.status_pub = self.create_publisher(String, '/a3d/status', 10)
        self.theta_pub = self.create_publisher(Float32, '/a3d/theta', 10)
        self.vratio_pub = self.create_publisher(Float32, '/a3d/v_ratio', 10)

        if self.log_csv:
            directory = os.path.dirname(os.path.abspath(self.log_csv))
            os.makedirs(directory, exist_ok=True)
            # append across a LIO/A3D reset; the runner's path check must
            # keep the pre-reset trajectory.
            need_header = (not os.path.exists(self.log_csv)
                           or os.path.getsize(self.log_csv) == 0)
            self.csv_file = open(self.log_csv,
                                 'w' if need_header else 'a', buffering=1)
            if need_header:
                header = ['t', 'x', 'y', 'yaw', 'dist', 'theta', 'v_ratio', 'v',
                          'state', 'i_goal', 'z', 'map_points'] + \
                         [f'h{i}' for i in range(self.params.n_sectors)]
                self.csv_file.write(','.join(header) + '\n')

        if self.debug_dir:
            os.makedirs(self.debug_dir, exist_ok=True)
            with open(os.path.join(self.debug_dir, 'params.json'), 'w') as f:
                json.dump(self._params_dict(), f, indent=2)
            self.get_logger().info(f'debug snapshots -> {self.debug_dir}')

        self.get_logger().info(
            f'A3D ready: source={self.source_name} N={self.params.n_sectors} '
            f'M={self.params.n_cells} '
            f'r=[{self.params.r_min:.1f},{self.params.r_max:.1f}] '
            f'goal=({self.goal_x:.1f},{self.goal_y:.1f}) '
            f'frame={self.map_frame} local_map={self.local_map_topic}')

    # ------------------------------------------------------------------ callbacks
    def on_local_map(self, msg: PointCloud2) -> None:
        pts = cloud_to_xyz(msg)
        if pts.shape[0] < 20:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        # The low-level A3D-E point sampler needs the raw map (world frame).
        self.latest_map_world = pts
        self.latest_stamp = stamp
        self.latest_wall = time.monotonic()

    def on_gnss(self, msg: NavSatFix) -> None:
        if not math.isfinite(msg.latitude) or not math.isfinite(msg.longitude):
            return
        if self.gnss_origin is None:
            self.gnss_origin = (msg.latitude, msg.longitude)
        lat0, lon0 = self.gnss_origin
        # Local ENU around the first fix; Gazebo +x is east, +y is north.
        # Degrees -> metres (do NOT call radians() here: the difference is in
        # degrees already, and 111320 m is the length of one degree).
        east = (msg.longitude - lon0) * 111320.0 * math.cos(math.radians(lat0))
        north = (msg.latitude - lat0) * 110540.0
        if self.gnss_xy is None:
            self.gnss_xy = np.array([east, north])
        else:
            # 10 Hz -> ~0.6 s smoothing; the raw sigma is ~0.9 m.
            self.gnss_xy = 0.85 * self.gnss_xy + 0.15 * np.array([east, north])
        self.gnss_stamp = time.monotonic()
        if not getattr(self, '_gnss_logged', False):
            self._gnss_logged = True
            self.get_logger().info(
                f'GNSS first fix lat={msg.latitude:.7f} lon={msg.longitude:.7f} '
                f'enu=({east:.2f},{north:.2f})')

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        # A mission-level waypoint may arrive while ARRIVED/ESCAPE; a new goal
        # must restart navigation, not leave the old terminal state.
        self.state = 'NAVIGATE'
        self.get_logger().info(f'new goal ({self.goal_x:.2f}, {self.goal_y:.2f})')

    def on_spin_done(self, msg: Bool) -> None:
        if msg.data and not self.spin_done:
            self.spin_done = True
            self.theta_filt = None
            self.get_logger().info('startup spin finished; starting A3D navigation')

    # ------------------------------------------------------------------ pose
    def _pose_from_tf(self):
        """FAST-LIO anchor: (pose[4], stamp) for map -> base_link, or None."""
        try:
            tr = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'TF {self.map_frame}<-{self.base_frame} unavailable: {exc}',
                throttle_duration_sec=2.0)
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        pose = np.array([t.x, t.y, t.z, quat_yaw(q.x, q.y, q.z, q.w)])
        return pose, float(stamp)

    def _pose_from_source(self):
        """Return the current source anchor ``(pose[4], stamp)`` or ``None``.

        V2 looks up FAST-LIO's TF; V15 uses the pose computed together with its
        LocalMap in ``SourceV15``.  Everything downstream is identical.
        """
        if self.source is not None:
            if not self.source.fresh():
                return None
            return self.source.pose_and_stamp()
        return self._pose_from_tf()

    def _body_cloud(self, pose) -> np.ndarray:
        """Source world map -> 6 m gravity-aligned body cloud."""
        if self.latest_map_world is None:
            return np.empty((0, 3))
        pts = map_to_level_body(self.latest_map_world, pose)
        rr = np.hypot(pts[:, 0], pts[:, 1])
        pts = pts[rr <= self.params.r_max + 1.5]
        return self._voxel_downsample(pts)

    def _control_step(self) -> None:
        """Control/plan loop at fr2 on a predicted pose; LIO anchors at fr1.

        The map still comes from FAST-LIO and is transformed with the predicted
        pose: between anchors that pose leads the last LIO pose by at most one
        control tick, which is exactly what removes the fr1 staircase.
        """
        if self.latest_map_world is None:
            return
        now = time.monotonic()
        if now - self.latest_wall > self.map_timeout:
            return
        anchor = self._pose_from_source()
        if anchor is None:
            return
        pose_lio, stamp = anchor

        t_proc = time.perf_counter()
        if self.predictor.p.enabled:
            self.predictor.predict(now - self._last_tick,
                                   self._last_cmd_v, self._last_cmd_w)
            if self.predictor.allow_reset(stamp):
                self.predictor.reset(pose_lio[0], pose_lio[1], pose_lio[3],
                                     stamp, now)
                # The anchor is stamped when the LIO frame was captured, not
                # when A3D saw it.  Bring it forward to "now" so the pose does
                # not lag by one processing interval on every reset.
                age = self.get_clock().now().nanoseconds * 1e-9 - stamp
                if 0.0 < age < 1.0:
                    self.predictor.predict(age, self._last_cmd_v,
                                           self._last_cmd_w)
            px, py, pyaw = self.predictor.pose()
            pose = np.array([px, py, float(pose_lio[2]), pyaw])
        else:
            pose = pose_lio
        self._last_tick = now
        self._lio_stamp = stamp
        self.pose = pose
        self._publish_odometry(pose)

        x, y, z, yaw = (float(v) for v in pose)
        # Goal geometry in the absolute (GNSS) frame.  The local map and yaw
        # remain FAST-LIO: only the goal bearing/distance get the drift offset.
        gx, gy = x, y
        if self.use_gnss_goal and self.gnss_xy is not None                 and time.monotonic() - self.gnss_stamp < 0.5:
            err = self.gnss_xy - np.array([x, y])
            if not np.any(self.gnss_offset):
                self.gnss_offset = err.copy()
            else:
                self.gnss_offset = 0.98 * self.gnss_offset + 0.02 * err
            gx += float(self.gnss_offset[0])
            gy += float(self.gnss_offset[1])
        dx = self.goal_x - gx
        dy = self.goal_y - gy
        dist = math.hypot(dx, dy)
        bearing = wrap_angle(math.atan2(dy, dx) - yaw)

        # Rebuild the 6 m body cloud on every control tick (cheap: ~2-4 k pts).
        pts_eval = self._body_cloud(pose)
        if pts_eval.shape[0] < 40:
            return

        if self.dump_npy and self.frames == 20:
            np.save(self.dump_npy, pts_eval)
            self.get_logger().info(f'dumped {pts_eval.shape} points to {self.dump_npy}')

        # While scanning nothing is planned: the escape state machine must not
        # see a rotating robot as "no progress".
        if self.scan.active:
            self._scan_tick(self.last_result, dist, yaw, z)
            return

        result = self.evaluate_planning(pts_eval, bearing)
        self.last_result = result

        if self.frames < self.warmup_frames:
            self.state = 'WARMUP'
            self._publish_motion(Twist())
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
            self.frames += 1
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return

        if not self.spin_done:
            if self.spin_start is None:
                self.spin_start = time.monotonic()
                self.get_logger().info(
                    f'startup spin: waiting for lower bridge '
                    f'({self.startup_spin_timeout:.0f}s timeout)')
            if time.monotonic() - self.spin_start > self.startup_spin_timeout:
                self.get_logger().warning(
                    'startup spin timeout; proceeding without a full 360 map seed')
                self.spin_done = True
                self.theta_filt = None
            else:
                self.state = 'SPINUP'
                self._publish_motion(Twist())
                self._publish_status(result, dist, yaw)
                self._publish_markers(result, x, y, yaw)
                self._log_csv(result, dist, yaw, z)
                self.frames += 1
                self.proc_ms = (time.perf_counter() - t_proc) * 1e3
                return

        now = time.monotonic()
        if self.nav_start is None:
            self.nav_start = now
        if self.failed:
            self.state = 'FAILED'
            self._publish_motion(Twist())
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
            self.frames += 1
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return
        # 360 deg scan before the first navigation step.
        if not self.scan_done and not self.scan.active:
            self._begin_scan('startup')
            self._scan_tick(result, dist, yaw, z)
            return
        # ... and before every ESCAPE entry / restart (A3D-E only).
        if self._want_escape_scan():
            self._begin_scan('escape')
            self._scan_tick(result, dist, yaw, z)
            return

        if (self.failure_watchdog and dist > self.goal_tol
                and self._check_navigation_failure(now, dist, result)):
            self.failed = True
            self.state = 'FAILED'
            self.get_logger().error(
                f'NAVIGATION FAILED: {self.failure_reason}; stopping navigation')
            self._publish_motion(Twist())
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
            self.frames += 1
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return

        self._drive(result, dist)
        self._publish_status(result, dist, yaw)
        self._publish_markers(result, x, y, yaw)
        self._log_csv(result, dist, yaw, z)

        if (self.debug_dir and self.frames % max(self.dump_every, 1) == 0
                and self.dumps < self.dump_max and self.frames >= self.warmup_frames):
            self._dump_snapshot(result, pts_eval, dist, self.latest_stamp)
            self.dumps += 1

        self.frames += 1
        self.proc_ms = (time.perf_counter() - t_proc) * 1e3
        if self.debug_period > 0 and self.frames % self.debug_period == 0:
            h = result.h
            self.get_logger().info(
                f'#{self.frames} h[min={h.min():.2f} max={h.max():.2f} '
                f'mean={h.mean():.2f}] theta={math.degrees(result.theta):+.1f}deg '
                f'vR={result.v_ratio:.2f} '
                f'cells={result.n_valid_cells}/{result.counts.size} '
                f'proc={self.proc_ms:.1f}ms dist={dist:.1f} state={self.state} '
                f'best={result.best_path} map={len(self.latest_map_world)} '
                f'gnss={None if self.gnss_xy is None else np.round(self.gnss_xy, 1)} '
                f'off={np.round(self.gnss_offset, 1)} '
                f'fr1={self.predictor.rate_hz:.1f}Hz '
                f'perr={self.predictor.pred_err * 100:.1f}cm')

    def evaluate_planning(self, points: np.ndarray, bearing: float):
        """A3D baseline planning hook.  A3D-E overrides this in a subclass."""
        return evaluate(points, self.params, bearing,
                        collect_debug=bool(self.debug_dir))

    def _voxel_downsample(self, pts: np.ndarray) -> np.ndarray:
        """One 20 cm voxel downsample per planning tick."""
        if self.a3d_voxel <= 0.0 or len(pts) < 200:
            return pts
        keys = np.rint(pts / self.a3d_voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        return pts[np.sort(idx)]

    def _publish_motion(self, cmd: Twist) -> None:
        """Angle mode sends a continuous setpoint to the lower bridge; the bridge
        discretises it into small F/L/R actions.  Velocity mode keeps the old
        direct /cmd_vel path for Gazebo."""
        # The setpoint is also the input of the inter-anchor dead reckoning.
        self._last_cmd_v = float(cmd.linear.x)
        self._last_cmd_w = float(cmd.angular.z)
        self.motion_pub.publish(cmd)
        if self.drive_mode != 'angle':
            self.cmd_pub.publish(cmd)

    def _publish_odometry(self, pose) -> None:
        """Predicted (fr2) pose, for plots/diagnostics; not consumed by A3D."""
        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.map_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = float(pose[0])
        msg.pose.pose.position.y = float(pose[1])
        msg.pose.pose.position.z = float(pose[2])
        msg.pose.pose.orientation.z = math.sin(float(pose[3]) * 0.5)
        msg.pose.pose.orientation.w = math.cos(float(pose[3]) * 0.5)
        msg.twist.twist.linear.x = self._last_cmd_v
        msg.twist.twist.angular.z = self._last_cmd_w
        self.odom_pub.publish(msg)

    def _check_navigation_failure(self, now: float, dist: float, result) -> bool:
        """Declare navigation failed after sustained no-progress/oscillation.

        This is a baseline A3D watchdog, not an escape algorithm.  It keeps the
        process alive so the CSV/state remains available; motion is zero.
        A3D-E sets failure_watchdog=false and owns ESCAPE/ABORT instead.
        """
        if now - (self.nav_start if self.nav_start is not None else now) < self.failure_grace:
            return False
        x, y = float(self.pose[0]), float(self.pose[1])
        self.failure_pose_hist.append((now, x, y))
        while self.failure_pose_hist and now - self.failure_pose_hist[0][0] > self.failure_window:
            self.failure_pose_hist.popleft()
        self.failure_theta_hist.append((now, float(result.theta)))
        while self.failure_theta_hist and now - self.failure_theta_hist[0][0] > self.failure_window:
            self.failure_theta_hist.popleft()

        # D-like collapse: commanded planner keeps returning no useful speed.
        if result.v_ratio < self.failure_v_ratio:
            if self.failure_low_since is None:
                self.failure_low_since = now
            if now - self.failure_low_since >= self.failure_hold:
                self.failure_reason = (
                    f'v_ratio<{self.failure_v_ratio:.3f} for '
                    f'{self.failure_hold:.0f}s (dist={dist:.2f}m)')
                return True
        else:
            self.failure_low_since = None

        # Position stagnation over a full window.
        if (len(self.failure_pose_hist) >= 2
                and now - self.failure_pose_hist[0][0] >= self.failure_window * 0.9):
            dx = x - self.failure_pose_hist[0][1]
            dy = y - self.failure_pose_hist[0][2]
            displacement = math.hypot(dx, dy)
            if displacement < self.failure_displacement:
                self.failure_reason = (
                    f'stuck: {displacement:.2f}m in '
                    f'{self.failure_window:.0f}s (dist={dist:.2f}m)')
                return True

            # Heading oscillation while also not making spatial progress.
            flips = 0
            prev = None
            for _, th in self.failure_theta_hist:
                if prev is not None and abs(wrap_angle(th - prev)) > math.radians(
                        self.failure_osc_angle_deg):
                    flips += 1
                prev = th
            if flips >= self.failure_osc_count and displacement < max(
                    self.failure_displacement, 1.0):
                self.failure_reason = (
                    f'oscillation: {flips} heading flips / '
                    f'{self.failure_window:.0f}s, displacement={displacement:.2f}m')
                return True
        return False

    # ------------------------------------------------------------------ scan
    def _current_yaw(self) -> float:
        return float(self.pose[3])

    def _begin_scan(self, reason: str) -> None:
        self.scan.begin(self._current_yaw(), time.monotonic(), reason)
        self.state = 'SCAN'
        self.get_logger().info(
            f'SCAN ({reason}): {self.scan.params.angle_deg:.0f} deg at '
            f'{self.scan.params.rate:.2f} rad/s')

    def _scan_tick(self, result, dist: float, yaw: float, z: float) -> None:
        """Turn in place, keep logging; planning is skipped while active."""
        x = float(self.pose[0])
        y = float(self.pose[1])
        cmd = Twist()
        status = self.scan.update(self._current_yaw(), time.monotonic())
        if status == 'running':
            self.state = 'SCAN'
            cmd.angular.z = float(self.scan.params.rate)
        else:
            self._finish_scan()
        if result is not None:
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
        self._publish_motion(cmd)
        self.frames += 1

    def _finish_scan(self) -> None:
        dur = self.scan.finish(time.monotonic())
        if self.scan.reason == 'startup':
            self.scan_done = True
        esc = getattr(self, 'escape', None)
        if esc is not None and esc.mode == 'ESCAPE':
            self._scan_escape_id = int(esc.escape_count)
            esc.note_scan(dur)
        # A full turn is not "no progress": re-base every stall clock.
        self.nav_start = time.monotonic()
        self.failure_pose_hist.clear()
        self.failure_theta_hist.clear()
        self.failure_low_since = None
        self.low_v_count = 0
        self.theta_filt = None
        self.state = 'NAVIGATE'
        self.get_logger().info(
            f'SCAN done ({self.scan.reason}): {self.scan.progress_deg:.0f} deg in '
            f'{dur:.1f}s ({self.scan.result})')

    def _want_escape_scan(self) -> bool:
        esc = getattr(self, 'escape', None)
        if esc is None or not self.scan.params.enabled or not self.scan.params.before_escape:
            return False
        if esc.mode != 'ESCAPE' or esc.virtual_point is not None:
            return False
        return self._scan_escape_id != int(esc.escape_count)

    def _drive(self, result, dist: float) -> None:
        cmd = Twist()
        if dist <= self.goal_tol:
            self.state = 'ARRIVED'
            self._publish_motion(cmd)
            return

        if result.v_ratio < self.deadlock_v:
            # A collapsed force vector is the A3D local-minimum failure mode;
            # stop instead of spinning in place (A3D-E would escape here).
            self.low_v_count += 1
            self.state = 'STALLED' if self.low_v_count > 15 else 'LOW_FORCE'
            self._publish_motion(cmd)
            return
        self.low_v_count = 0
        self.state = 'NAVIGATE'

        theta_cmd = result.theta
        if self.goal_envelope > 0.0:
            theta_cmd = float(np.clip(theta_cmd,
                                      result.goal_bearing - self.goal_envelope,
                                      result.goal_bearing + self.goal_envelope))

        # low-pass the force direction to reject per-frame terrain noise
        if self.theta_filt is None:
            self.theta_filt = theta_cmd
        else:
            self.theta_filt = wrap_angle(
                self.theta_filt + (1.0 - self.theta_lpf) * wrap_angle(theta_cmd - self.theta_filt))
        err = self.theta_filt

        v, w = motion_command(
            err, result.v_ratio, self.v_max, self.v_min,
            self.turn_in_place, self.lookahead, self.max_yaw_rate,
            vp_distance=getattr(result, 'vp_distance', None),
            vp_bearing=getattr(result, 'vp_bearing', None))
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self._publish_motion(cmd)

    # ------------------------------------------------------------------ output
    def _publish_status(self, result, dist: float, yaw: float) -> None:
        payload = {
            'state': self.state,
            'source': self.source_name,
            'dist': round(float(dist), 3),
            'theta': round(float(result.theta), 4),
            'v_ratio': round(float(result.v_ratio), 4),
            'i_goal': int(result.i_goal),
            'goal_bearing': round(float(result.goal_bearing), 4),
            'best_path': int(result.best_path),
            'flatness': [round(float(v), 4) for v in result.flatness],
            'candidates': [int(v) for v in result.candidates],
            'h': [round(float(v), 4) for v in result.h],
            'valid_cells': int(result.n_valid_cells),
            'map_points': int(0 if self.latest_map_world is None
                              else len(self.latest_map_world)),
            'pose_predict': bool(self.predictor.p.enabled),
            'fr1_hz': round(self.predictor.rate_hz, 2),
            'pred_err_m': round(self.predictor.pred_err, 3),
        }
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.theta_pub.publish(Float32(data=float(result.theta)))
        self.vratio_pub.publish(Float32(data=float(result.v_ratio)))

    def _publish_markers(self, result, x: float, y: float, yaw: float) -> None:
        arr = MarkerArray()
        z = self.marker_z
        for i, (a, h) in enumerate(zip(result.angles, result.h)):
            m = Marker()
            m.header.frame_id = self.base_frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = 'a3d_sectors'
            m.id = i
            m.type = Marker.LINE_LIST
            m.action = Marker.ADD
            m.scale.x = 0.035
            m.pose.orientation.w = 1.0
            m.color.r = float(np.clip(1.0 - h, 0.0, 1.0))
            m.color.g = float(np.clip(h, 0.0, 1.0))
            m.color.b = 0.15
            m.color.a = 0.85
            p0 = Point()
            p0.x, p0.y, p0.z = self.params.r_min * math.cos(a), self.params.r_min * math.sin(a), z
            p1 = Point()
            p1.x, p1.y, p1.z = self.params.r_max * math.cos(a), self.params.r_max * math.sin(a), z
            m.points = [p0, p1]
            arr.markers.append(m)

        # resultant force (cyan) and chosen heading (red)
        fnorm = float(np.linalg.norm(result.force))
        fx, fy = (result.force / fnorm) if fnorm > 1e-9 else (0.0, 0.0)
        self._arrow(arr, 100, fx, fy, 2.0, (0.0, 0.9, 1.0))
        self._arrow(arr, 101, math.cos(result.theta), math.sin(result.theta), 2.6,
                    (1.0, 0.1, 0.1))

        # goal in base frame
        dx = self.goal_x - x
        dy = self.goal_y - y
        c, s = math.cos(-yaw), math.sin(-yaw)
        g = Marker()
        g.header.frame_id = self.base_frame
        g.header.stamp = self.get_clock().now().to_msg()
        g.ns = 'a3d_goal'
        g.id = 200
        g.type = Marker.SPHERE
        g.action = Marker.ADD
        g.scale.x = g.scale.y = g.scale.z = 0.5
        g.color.r, g.color.g, g.color.b, g.color.a = 0.1, 0.3, 1.0, 0.9
        g.pose.position.x = c * dx - s * dy
        g.pose.position.y = s * dx + c * dy
        g.pose.position.z = 0.2
        arr.markers.append(g)

        self.marker_pub.publish(arr)

    def _arrow(self, arr, marker_id, dx, dy, length, color) -> None:
        m = Marker()
        m.header.frame_id = self.base_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = 'a3d_direction'
        m.id = marker_id
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.scale.x = 0.06
        m.scale.y = 0.12
        m.scale.z = 0.12
        m.color.r, m.color.g, m.color.b, m.color.a = color[0], color[1], color[2], 0.95
        m.pose.orientation.w = 1.0
        start, end = Point(), Point()
        start.x, start.y, start.z = 0.0, 0.0, self.marker_z
        end.x, end.y, end.z = dx * length, dy * length, self.marker_z
        m.points = [start, end]
        arr.markers.append(m)

    def _log_csv(self, result, dist: float, yaw: float, z: float) -> None:
        if self.csv_file is None:
            return
        n_map = 0 if self.latest_map_world is None else len(self.latest_map_world)
        row = [self.get_clock().now().nanoseconds * 1e-9,
               self.pose[0], self.pose[1], yaw, dist, result.theta, result.v_ratio,
               self.v_max * result.v_ratio, self.state, result.i_goal,
               z, n_map]
        row += list(result.h)
        self.csv_file.write(','.join(str(v) for v in row) + '\n')

    # ------------------------------------------------------------------ debug
    def _params_dict(self) -> dict:
        return {
            'a3d': asdict(self.params),
            'controller': {
                'v_max': self.v_max, 'v_min': self.v_min,
                'lookahead': self.lookahead, 'theta_lpf': self.theta_lpf,
                'goal_envelope': self.goal_envelope,
                'goal_tolerance': self.goal_tol,
                'deadlock_v_ratio': self.deadlock_v,
                'max_yaw_rate': self.max_yaw_rate,
                'turn_in_place_angle': self.turn_in_place,
                'drive_mode': self.drive_mode,
                'startup_spin': self.startup_spin,
            },
            'lio': {
                'source': self.source_name,
                'local_map_topic': self.local_map_topic,
                'map_frame': self.map_frame,
                'base_frame': self.base_frame,
                'a3d_voxel': self.a3d_voxel,
                'control_rate_hz': self.control_rate_hz,
                'warmup_frames': self.warmup_frames,
                'pose_predict': bool(self.predictor.p.enabled),
                'pose_update_hz': self.predictor.p.pose_rate_hz,
                'predict_max_dt': self.predictor.p.max_dt,
                'predict_v_scale': self.predictor.p.v_scale,
                'predict_w_scale': self.predictor.p.w_scale,
                'predict_reset_blend': self.predictor.p.reset_blend,
                'predict_max_correction': self.predictor.p.max_correction,
            },
            'goal': [self.goal_x, self.goal_y],
        }

    def _dump_snapshot(self, result, pts_eval, dist: float, stamp: float) -> None:
        for d in result.sector_debug:
            d['h'] = float(result.h[d['sector']])
            d['lam'] = float(result.lam[d['sector']])
        data = {
            'params': self._params_dict(),
            'stamp': float(stamp),
            'pose': self.pose.copy(),
            'goal': np.array([self.goal_x, self.goal_y], dtype=float),
            'dist': float(dist),
            'scan': np.asarray(pts_eval),
            'cloud': np.asarray(pts_eval),
            'angles': result.angles,
            'h': result.h, 'ti': result.ti, 'pa': result.pa, 'ra': result.ra,
            'counts': result.counts, 'lam': result.lam,
            'force': result.force, 'theta': result.theta,
            'v_ratio': result.v_ratio, 'i_goal': result.i_goal,
            'goal_bearing': result.goal_bearing,
            'attraction': result.attraction,
            'flatness': result.flatness,
            'candidates': result.candidates,
            'best_path': result.best_path,
            'sector_debug': result.sector_debug,
            'cell_debug': result.cell_debug,
            'state': self.state,
        }
        esc = getattr(self, 'escape', None)
        if esc is not None:
            data['escape'] = {
                'mode': esc.mode,
                'virtual_sector': int(esc.virtual_sector),
                'real_goal_sector': int(esc.real_goal_sector),
                'reason': esc.reason,
                'h_forward': float(esc.debug.h_forward),
                'virtual_point': (None if getattr(esc, 'virtual_point', None) is None
                                  else tuple(float(v) for v in esc.virtual_point)),
                'phase0': float(getattr(esc, 'escape_phase0', 0.0)),
                'phase': float(esc.phase_of(self.pose)),
                'chain_side': int(getattr(esc, 'chain_side', 0)),
                'level': int(getattr(esc, 'escape_level', 0)),
                'chain_count': int(getattr(esc, 'chain_count', 0)),
                'anchor': (None if getattr(esc, 'escape_anchor', None) is None
                           else tuple(float(v) for v in esc.escape_anchor)),
            }
        path = os.path.join(self.debug_dir, f'snapshot_{self.dumps:02d}.pkl')
        with open(path, 'wb') as f:
            pickle.dump(data, f)
        self.get_logger().info(
            f'snapshot {path}: {len(pts_eval)} points, {len(result.sector_debug)} sectors')


def main() -> None:
    rclpy.init()
    node = A3DNode()
    try:
        rclpy.spin(node)
    # SIGTERM/SIGINT 会被 rclpy 收成 ExternalShutdownException（信号处理器由
    # rclpy.init 安装）。以前只捕 KeyboardInterrupt，于是「点清空地图 / --stop」
    # 每次都在日志里留一段 traceback 加一句 "[ros2run]: Process exited with
    # failure 1" —— 复位是正常操作，不该报成崩溃。
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
