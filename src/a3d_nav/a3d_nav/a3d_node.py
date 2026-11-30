#!/usr/bin/env python3
"""ROS 2 wrapper for the A3D attractive free-space field.

Consumes the Livox Mid-360 cloud (already transformed to a level, robot-centric
frame), computes the SS-Map / TFSH / TFSF / steering-factor pipeline and outputs
/cmd_vel plus RViz markers and a CSV log for offline analysis.

This is a concept-level reproduction: see docs/A3D复现备忘录.md for the list of
simplifications relative to the paper.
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
from geometry_msgs.msg import Point, PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.time import Time
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, PointCloud2, PointField
from std_msgs.msg import Bool, Float32, Float32MultiArray, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

from .a3d_core import (A3DParams, align_up_to_z, evaluate, motion_command,
                       pick_yaw, quat_is_identity, quat_to_matrix, smooth_up,
                       up_from_imu_quaternion)
from .local_map import LocalMap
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

        # ---- topics / frames ------------------------------------------------
        self.cloud_topic = self.declare_parameter('cloud_topic', '/livox/lidar/points').value
        self.imu_topic = self.declare_parameter('imu_topic', '/livox/imu').value
        self.odom_topic = self.declare_parameter('odom_topic', '/odom').value
        # Integrate the body-frame twist with the IMU heading instead of using
        # the odometry pose directly.  The Gazebo track odometry yaw can drift
        # after a long in-place spin; the twist is still the body velocity.
        self.use_odom_twist = bool(
            self.declare_parameter('use_odom_twist', True).value)
        self.base_frame = self.declare_parameter('base_frame', 'base_link').value
        # A3D 内部地图系（/a3d/ssmap、/goal_pose 的 frame_id 与它一致）
        self.map_frame = str(self.declare_parameter('map_frame', 'map').value)
        # 航向来源：auto = IMU 有姿态就用 IMU，否则退回 /odom（陀螺积分）。
        # Livox Mid-360 的 IMU 不提供姿态（orientation 恒为单位四元数），
        # 实车必须走 auto/odom，否则地图 yaw 恒为 0（2026-11-29 实测故障）。
        self.yaw_source = str(
            self.declare_parameter('yaw_source', 'auto').value).lower()
        self._imu_yaw_warned = False
        # 重力方向低通时间常数 [s]；0 = 关闭（复现旧行为）。
        # 2026-11-30 在真实 bag 上扫参（`ab_m2_gravity_lpf.py`，看地图每格 z 的跨帧 σ）：
        #   τ=0.1→2.2×  τ=0.2→3.07×  τ=0.3→3.05×  τ=0.5→2.50×  τ=1.0→2.02×  τ=3.0→1.56×
        # 最优在 0.2–0.3 s：再短压不住抖动，再长会滞后真实俯仰（车在不平地面真的在俯仰），
        # 两者都会把误差加回去。默认取 0.3 s。
        self.gravity_lpf_tau = float(
            self.declare_parameter('gravity_lpf_tau', 0.3).value)

        # ---- task -----------------------------------------------------------
        # 默认目标 = 原点：本项目只做「目标点导航」，没收到 /goal_pose 之前
        # 应该原地待命。原来默认 (25, 0) 会让车自己往 25 m 外跑。
        self.goal_x = float(self.declare_parameter('goal_x', 0.0).value)
        self.goal_y = float(self.declare_parameter('goal_y', 0.0).value)
        self.goal_tol = float(self.declare_parameter('goal_tolerance', 0.5).value)
        # 只有收到 /goal_pose（或显式 require_goal:=false）才允许起步。
        self.require_goal = bool(
            self.declare_parameter('require_goal', True).value)
        self.goal_received = not self.require_goal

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
        # In angle mode the bridge spins the robot 360 deg after READY while
        # this node keeps mapping; navigation starts when the bridge reports
        # completion.  In velocity mode the spin is skipped.
        self.startup_spin = bool(self.declare_parameter('startup_spin', True).value)
        self.startup_spin_timeout = float(
            self.declare_parameter('startup_spin_timeout', 60.0).value)
        # In-place 360 deg scan (alternative to the lower-bridge action spin).
        # 实车默认关闭：360° 自转由 lower_bridge 的 startup_spin_deg 完成，
        # 两者同时开会转两圈（P0-5）。要改用节点级扫描就把它打开并把桥的
        # startup_spin_deg 设为 0。
        self.scan = ScanController(ScanParams(
            enabled=bool(self.declare_parameter('scan_enabled', False).value),
            rate=float(self.declare_parameter('scan_rate', 0.6).value),
            angle_deg=float(self.declare_parameter('scan_angle_deg', 360.0).value),
            timeout=float(self.declare_parameter('scan_timeout', 45.0).value),
            before_escape=bool(
                self.declare_parameter('scan_before_escape', False).value),
        ))
        self.scan_done = not self.scan.params.enabled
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
                self.declare_parameter('r_pitch_up_deg', 20.0).value),
            r_pitch_down_deg=float(
                self.declare_parameter('r_pitch_down_deg', 12.0).value),
            r_roll_deg=float(self.declare_parameter('r_roll_deg', 10.0).value),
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
                self.declare_parameter('flatness_threshold', 0.92).value),
            goal_envelope=self.goal_envelope,
            min_path_cells=int(self.declare_parameter('min_path_cells', 2).value),
            # 保持关闭：DBSCAN 会去掉近场稀疏点，严格近场门控反而让平地停车
            require_near_cell=bool(
                self.declare_parameter('require_near_cell', False).value),
            h_mode=str(self.declare_parameter('h_mode', 'valid_mean').value),
        )

        # ---- local map (lightweight robot-centric SLAM) ---------------------
        self.map_enabled = bool(self.declare_parameter('map_enabled', True).value)
        self.use_map_for_a3d = bool(self.declare_parameter('use_map_for_a3d', True).value)
        self.map_res = float(self.declare_parameter('map_res', 0.15).value)
        self.map_half_extent = float(self.declare_parameter('map_half_extent', 60.0).value)
        self.map_radius = float(self.declare_parameter('map_radius', 15.0).value)
        self.map_window = float(self.declare_parameter('map_window', 40.0).value)
        # Retention is distance-based by default so a stationary robot does not
        # age its own SSLAM out of the window ('distance' | 'ticks' | 'time').
        self.map_window_mode = str(
            self.declare_parameter('map_window_mode', 'distance').value).lower()
        self.map_window_dist = float(
            self.declare_parameter('map_window_dist', 10.0).value)
        self.map_window_ticks = int(
            self.declare_parameter('map_window_ticks', 400).value)
        self.icp_iters = int(self.declare_parameter('icp_iters', 6).value)
        # 实车默认 none（固定 z 基准，稳定）；z / 4dof 是 ICP 模式
        self.icp_mode = str(self.declare_parameter('icp_mode', 'none').value)
        self.params.dbscan_enabled = bool(self.declare_parameter('dbscan_enabled', True).value)
        self.params.dbscan_eps = float(self.declare_parameter('dbscan_eps', 0.35).value)
        self.params.dbscan_min_samples = int(
            self.declare_parameter('dbscan_min_samples', 3).value)
        self.params.gap_threshold = float(self.declare_parameter('gap_threshold', 0.40).value)

        self.debug_dir = str(self.declare_parameter('debug_dir', '').value)
        self.dump_every = int(self.declare_parameter('dump_every', 50).value)
        self.dump_max = int(self.declare_parameter('dump_max', 4).value)

        # expanduser: the robot config uses '~/.ros/...'; abspath() alone would
        # create a literal '~' directory next to the cwd.
        self.log_csv = os.path.expanduser(str(self.declare_parameter('log_csv', '').value))
        self.marker_z = float(self.declare_parameter('marker_z', -0.35).value)
        self.debug_period = int(self.declare_parameter('debug_period', 20).value)
        self.dump_npy = self.declare_parameter('dump_npy', '').value
        self.max_point_range = float(self.declare_parameter('max_point_range', 13.0).value)
        self.min_point_range = float(self.declare_parameter('min_point_range', 0.5).value)
        self.warmup_frames = int(self.declare_parameter('warmup_frames', 10).value)

        # ---- state ----------------------------------------------------------
        self.imu_q = None          # latest (x, y, z, w)
        self.imu_acc = None        # latest (3,) in imu frame
        self.imu_hist = deque(maxlen=600)  # (stamp, q, acc) at 200 Hz
        self._grav_up_lp = None    # 低通后的单位重力方向（M2）
        self._grav_up_stamp = None  # 上一次 IMU 时间戳 [s]
        self._grav_up_wall = 0.0    # 上一次更新时的 monotonic 时间
        self._grav_up_lp_stale_warned = False
        self.cloud_imu_q = None    # IMU interpolated to the cloud stamp
        self.cloud_imu_acc = None
        self.odom = None           # latest nav_msgs/Odometry
        self.odom_xy = np.zeros(2)  # integrated body twist in the map frame
        self.last_odom_stamp = None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.frames = 0
        self.dumps = 0
        self.latest = None
        self.latest_wall = 0.0
        self.control_rate_hz = float(
            self.declare_parameter('control_rate_hz', 20.0).value)
        self.a3d_voxel = float(self.declare_parameter('a3d_voxel', 0.20).value)
        # Navigation-failure watchdog (A3D baseline only; A3D-E disables it
        # and uses its own D1-D4/ESCAPE state machine).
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
        # ---- 失效恢复：停下 → 原地转一圈重建地图 → 重试（P0-2）----
        # 后半球地面在 5° 前倾下看不见（1-5 m 盲区），A3D 只用得到约 1/4 的
        # cell，力方向容易在少数可用扇区之间跳变 → 看门狗判"振荡"。
        # 与其永久 FAILED，不如按现场做法自动做一次：停车、清局部图、原地
        # 360° 补图、复位计时器再跑；连续 recover_max 次仍失败才真 FAILED。
        self.recover_enabled = bool(
            self.declare_parameter('recover_enabled', True).value)
        self.recover_hold = float(
            self.declare_parameter('recover_hold', 2.0).value)
        self.recover_clear_map = bool(
            self.declare_parameter('recover_clear_map', True).value)
        self.recover_max = int(self.declare_parameter('recover_max', 3).value)
        self.recover_gain_dist = float(
            self.declare_parameter('recover_gain_dist', 2.0).value)
        self.recover = ScanController(ScanParams(
            enabled=self.recover_enabled,
            rate=float(self.declare_parameter('recover_scan_rate', 0.6).value),
            angle_deg=float(self.declare_parameter(
                'recover_scan_deg', 360.0).value),
            timeout=float(self.declare_parameter(
                'recover_scan_timeout', 45.0).value),
            before_escape=False,
        ))
        self.recover_count = 0
        self.recover_pending = False      # 已排入一次自愈（停车/扫描未完成）
        self.recover_hold_until = 0.0
        self.recover_pose = None          # 上一轮恢复时的位姿（判断是否真有进展）
        self.recover_reason = ''
        # 清图前先停车的时长（服务里自己把 setpoint 归零，不再要求"用户先停车"）
        self.clear_hold = float(
            self.declare_parameter('clear_hold', 0.4).value)
        self.nav_start = None
        self.failure_low_since = None
        self.failure_pose_hist = deque()
        self.failure_theta_hist = deque()
        self.map = (LocalMap(res=self.map_res, half_extent=self.map_half_extent,
                             radius=self.map_radius, window=self.map_window,
                             window_mode=self.map_window_mode,
                             window_dist=self.map_window_dist,
                             window_ticks=self.map_window_ticks)
                     if self.map_enabled else None)
        self.pose = np.zeros(4)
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

        self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud, sensor_qos)
        self.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        spin_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, '/a3d/startup_spin_done',
                                 self.on_spin_done, spin_qos)
        # Decouple planning from the 10 Hz lidar: reuse the latest 6 m cloud
        # on a 20 Hz timer.  The 15 m local map is still updated at lidar rate.
        self.create_timer(1.0 / max(1.0, self.control_rate_hz), self._control_step)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.motion_pub = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/a3d/markers', 10)
        self.status_pub = self.create_publisher(String, '/a3d/status', 10)
        self.theta_pub = self.create_publisher(Float32, '/a3d/theta', 10)
        self.vratio_pub = self.create_publisher(Float32, '/a3d/v_ratio', 10)

        # 24 相位势场（供网页极坐标图）——降频发布，减轻板子负担
        self.sector_pub = self.create_publisher(
            Float32MultiArray, '/a3d/sectors', 5)
        self.sector_period = float(
            self.declare_parameter('sector_publish_hz', 2.0).value)
        self._last_sector_t = 0.0
        self.last_h = [0.0] * int(self.params.n_sectors)
        self.last_theta = 0.0
        self.last_vratio = 0.0
        self.last_dist = 0.0

        # SS-Map（局部 2.5D 高程面）→ PointCloud2，供 rosbag 录制/离线分析
        self.ssmap_hz = float(
            self.declare_parameter('ssmap_publish_hz', 2.0).value)
        self._last_ssmap_t = 0.0
        self.ssmap_pub = None
        if self.ssmap_hz > 0.0:
            self.ssmap_pub = self.create_publisher(PointCloud2, '/a3d/ssmap', 5)

        # 清空 local-map（搬运机器人后防止幽灵障碍；见 RUNBOOK「搬运/清图」）
        self.map_cleared_pub = self.create_publisher(String, '/a3d/map_cleared', 10)
        self.create_service(Trigger, '/a3d/clear_map', self._on_clear_map)
        self._still_since = 0.0
        self._last_motion = Twist()
        self._last_motion_t = 0.0

        if self.log_csv:
            directory = os.path.dirname(os.path.abspath(self.log_csv))
            os.makedirs(directory, exist_ok=True)
            self.csv_file = open(self.log_csv, 'w', buffering=1)
            header = ['t', 'x', 'y', 'yaw', 'dist', 'theta', 'v_ratio', 'v',
                      'state', 'i_goal', 'z', 'icp_rmse'] + \
                     [f'h{i}' for i in range(self.params.n_sectors)]
            self.csv_file.write(','.join(header) + '\n')

        if self.debug_dir:
            os.makedirs(self.debug_dir, exist_ok=True)
            with open(os.path.join(self.debug_dir, 'params.json'), 'w') as f:
                json.dump(self._params_dict(), f, indent=2)
            self.get_logger().info(f'debug snapshots -> {self.debug_dir}')

        self.get_logger().info(
            f'A3D ready: N={self.params.n_sectors} M={self.params.n_cells} '
            f'r=[{self.params.r_min:.1f},{self.params.r_max:.1f}] '
            f'goal=({self.goal_x:.1f},{self.goal_y:.1f}) cloud={self.cloud_topic} '
            f'stability=+{self.params.r_pitch_up_deg:.0f}/'
            f'-{self.params.r_pitch_down_deg:.0f}/{self.params.r_roll_deg:.0f}deg '
            f'flat>={self.params.flatness_threshold:.2f} '
            f'require_goal={self.require_goal} '
            f'gravity_lpf={self.gravity_lpf_tau:.2f}s')

    # ------------------------------------------------------------------ callbacks
    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        self.imu_q = (q.x, q.y, q.z, q.w)
        a = msg.linear_acceleration
        self.imu_acc = np.array([a.x, a.y, a.z])
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0.0:
            self.imu_hist.append((stamp, self.imu_q, self.imu_acc))
        # ---- M2：重力方向低通（按 IMU 自己的 200 Hz 采样率做，不是雷达帧率）----
        # 以前用瞬时加速度计做水平化，实测倾角抖动 pitch 2.64°/roll 3.43°，
        # 在 3 m 处就是 0.23 m 高程误差，把融合地图的逐格 z 抹开 4 倍
        # （2026-11-30 实测，见 a3d_core.smooth_up 的 docstring）。
        if self.gravity_lpf_tau > 0.0:
            dt = 1.0 / 200.0
            if self._grav_up_stamp is not None and stamp > 0.0:
                d = stamp - self._grav_up_stamp
                if 0.0 < d <= 0.5:
                    dt = d
            self._grav_up_lp = smooth_up(self.imu_acc, self._grav_up_lp, dt,
                                         self.gravity_lpf_tau)
            self._grav_up_wall = time.monotonic()
            if stamp > 0.0:
                self._grav_up_stamp = stamp

    def _imu_at(self, stamp: float):
        """Nearest IMU sample to the cloud stamp (avoids yaw smear in a spin)."""
        if not self.imu_hist or stamp <= 0.0:
            return self.imu_q, self.imu_acc
        best = min(self.imu_hist, key=lambda item: abs(item[0] - stamp))
        return best[1], best[2]

    def on_odom(self, msg: Odometry) -> None:
        self.odom = msg
        if not self.use_odom_twist:
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self.last_odom_stamp is None:
            self.last_odom_stamp = stamp
            return
        dt = stamp - self.last_odom_stamp
        self.last_odom_stamp = stamp
        if dt <= 0.0 or dt > 0.2:
            return
        if self.imu_q is not None and np.linalg.norm(self.imu_q) > 0.5:
            yaw = quat_yaw(*self.imu_q)
        else:
            q = msg.pose.pose.orientation
            yaw = quat_yaw(q.x, q.y, q.z, q.w)
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        c, s = math.cos(yaw), math.sin(yaw)
        self.odom_xy[0] += (c * vx - s * vy) * dt
        self.odom_xy[1] += (s * vx + c * vy) * dt

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        # 目标到达后重新规划：清掉 LPF 与停机计数，让车立刻响应
        self.theta_filt = None
        self.low_v_count = 0
        self.nav_start = time.monotonic()
        self.failure_pose_hist.clear()
        self.failure_theta_hist.clear()
        self.failure_low_since = None
        if not self.goal_received:
            self.goal_received = True
            self.get_logger().info(
                f'收到首个目标 ({self.goal_x:.2f}, {self.goal_y:.2f}) → 解除 WAIT_GOAL')
        else:
            self.get_logger().info(f'new goal ({self.goal_x:.2f}, {self.goal_y:.2f})')

    def on_spin_done(self, msg: Bool) -> None:
        if msg.data and not self.spin_done:
            self.spin_done = True
            self.theta_filt = None
            self.get_logger().info('startup spin finished; map seeded, starting A3D navigation')

    # ------------------------------------------------------------------ cloud
    def on_cloud(self, msg: PointCloud2) -> None:
        if self.odom is None:
            return
        t_proc = time.perf_counter()
        pts = cloud_to_xyz(msg)
        if pts.shape[0] < 50:
            return

        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.cloud_imu_q, self.cloud_imu_acc = self._imu_at(stamp)

        # sensor -> base_link
        frame = msg.header.frame_id or 'livox_frame'
        if frame != self.base_frame:
            try:
                tr = self.tf_buffer.lookup_transform(self.base_frame, frame, Time())
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warn(f'TF {self.base_frame}<-{frame} failed: {exc}',
                                       throttle_duration_sec=2.0)
                return
            t = tr.transform.translation
            q = tr.transform.rotation
            R = quat_to_matrix(q.x, q.y, q.z, q.w)
            pts = pts @ R.T + np.array([t.x, t.y, t.z])

        # roll/pitch leveling with the IMU (gravity direction in base frame)
        up = self._gravity_up()
        if up is not None:
            pts = pts @ align_up_to_z(up).T

        # ---- pose: odometry/IMU prediction + local-map ICP ---------------
        pose_msg = self.odom.pose.pose
        if self.use_odom_twist:
            odom_xy = self.odom_xy.copy()
        else:
            odom_xy = np.array([pose_msg.position.x, pose_msg.position.y])
        odom_yaw = quat_yaw(pose_msg.orientation.x, pose_msg.orientation.y,
                            pose_msg.orientation.z, pose_msg.orientation.w)
        imu_yaw = pick_yaw(self.cloud_imu_q, odom_yaw, self.yaw_source)
        if (not self._imu_yaw_warned and self.cloud_imu_q is not None
                and quat_is_identity(self.cloud_imu_q)
                and self.yaw_source != 'imu'):
            self._imu_yaw_warned = True
            self.get_logger().warning(
                'IMU 不提供姿态（orientation 恒为单位四元数，Livox Mid-360 就是这样）'
                '→ 航向改用 /odom（陀螺积分）。若 /odom 也坏了，检查 a3d_odom。')
        rr = np.hypot(pts[:, 0], pts[:, 1])
        scan = pts[(rr <= self.max_point_range) & (rr >= self.min_point_range)]

        if self.map is not None:
            if self.frames < self.warmup_frames:
                # the robot is still settling: do not seed the map with scans
                # taken while it is falling/bouncing
                self.map.predict(odom_xy, imu_yaw)
                self.map.pose[2] = 0.0
                self.map.pose[3] = imu_yaw
                pose = self.map.pose.copy()
                pts_eval = scan
            else:
                self.map.predict(odom_xy, imu_yaw)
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
                    pts_eval = self.map.extract(pose, self.params.r_max + 1.0)
                else:
                    pts_eval = scan
        else:
            pose = np.array([odom_xy[0], odom_xy[1], 0.0, imu_yaw])
            pts_eval = scan
        if len(pts_eval) < 40:
            pts_eval = scan
        # 必须 copy：`np.asarray` 对 ndarray 返回**同一个对象**，那样
        # `self.pose is self.map.pose`，任何 `self.map.clear()` 都会把节点位姿
        # 一起清零（2026-11-30 实测的 dist 4.05 m→15.36 m 就是这个）。
        self.pose = np.array(pose, dtype=float, copy=True)

        # Cache the latest 6 m cloud; the 20 Hz timer evaluates it.  This
        # decouples the control loop from the 10 Hz lidar callback and avoids
        # doing the same map extraction twice per scan.
        pts_eval = self._voxel_downsample(np.asarray(pts_eval, dtype=float))
        self.latest = (scan.copy(), pts_eval, stamp)
        self.latest_wall = time.monotonic()

    def _control_step(self) -> None:
        """20 Hz planning loop using the latest 6 m SSLAM cloud."""
        if self.latest is None or self.odom is None:
            return
        if time.monotonic() - self.latest_wall > 0.5:
            return
        t_proc = time.perf_counter()
        scan, pts_eval, stamp = self.latest
        if len(pts_eval) < 40:
            return
        self.cloud_imu_q, self.cloud_imu_acc = self._imu_at(stamp)
        pose = self.pose
        x, y, z, yaw = (float(v) for v in pose)
        dx = self.goal_x - x
        dy = self.goal_y - y
        dist = math.hypot(dx, dy)
        bearing = wrap_angle(math.atan2(dy, dx) - yaw)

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
        # 自愈进行中（排队/等 hold/正在转）：不参与规划
        if self.recover_pending or self.recover.active:
            self._recover_tick(result, dist, yaw, z)
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return
        # 没收到 /goal_pose 之前原地待命（车不会自己往默认目标跑）
        if not self.goal_received:
            self.state = 'WAIT_GOAL'
            self._publish_motion(Twist())
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
            self.frames += 1
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return
        if self.nav_start is None:
            self.nav_start = now
        if self.failed:
            # Navigation is already declared failed: keep the robot stopped
            # and continue logging the terminal state.
            self.state = 'FAILED'
            self._publish_motion(Twist())
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, x, y, yaw)
            self._log_csv(result, dist, yaw, z)
            self.frames += 1
            self.proc_ms = (time.perf_counter() - t_proc) * 1e3
            return
        # 360 deg scan before the first navigation step (replaces the
        # lower-bridge L,90 x 4 action spin).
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
            # 先把"可能只是看不清"的失败做一次自愈：停车 → 清图 → 原地转一圈
            if self._start_recovery(now, dist, result, x, y):
                self._publish_motion(Twist())
                self._publish_status(result, dist, yaw)
                self._publish_markers(result, x, y, yaw)
                self._log_csv(result, dist, yaw, z)
                self.frames += 1
                self.proc_ms = (time.perf_counter() - t_proc) * 1e3
                return
            self.failed = True
            self.state = 'FAILED'
            self.get_logger().error(
                f'NAVIGATION FAILED: {self.failure_reason}'
                f'（已恢复 {self.recover_count} 次仍失败）；stopping navigation')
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
            self._dump_snapshot(result, scan, pts_eval, dist, stamp)
            self.dumps += 1

        self.frames += 1
        self.proc_ms = (time.perf_counter() - t_proc) * 1e3
        # 缓存本轮 24 相位势场（低频发布给网页）
        try:
            self.last_h = [float(v) for v in result.h]
            self.last_theta = float(result.theta)
            self.last_vratio = float(result.v_ratio)
            self.last_dist = float(dist)
        except Exception:  # noqa: BLE001
            pass
        if self.debug_period > 0 and self.frames % self.debug_period == 0:
            h = result.h
            self.get_logger().info(
                f'#{self.frames} h[min={h.min():.2f} max={h.max():.2f} '
                f'mean={h.mean():.2f}] theta={math.degrees(result.theta):+.1f}deg '
                f'vR={result.v_ratio:.2f} '
                f'cells={result.n_valid_cells}/{result.counts.size} '
                f'proc={self.proc_ms:.1f}ms dist={dist:.1f} state={self.state} '
                f'best={result.best_path} '
                f'map={int((self.map.cnt > 0).sum()) if self.map else 0} '
                f'icp={self.map.stats.icp_rmse if self.map else float("nan"):.2f}')

    def evaluate_planning(self, points: np.ndarray, bearing: float):
        """A3D baseline planning hook.  A3D-E overrides this in a subclass."""
        return evaluate(points, self.params, bearing,
                        collect_debug=bool(self.debug_dir))

    def _voxel_downsample(self, pts: np.ndarray) -> np.ndarray:
        """One 8 cm voxel downsample per lidar frame, reused by all 20 Hz ticks."""
        if self.a3d_voxel <= 0.0 or len(pts) < 200:
            return pts
        keys = np.rint(pts / self.a3d_voxel).astype(np.int64)
        _, idx = np.unique(keys, axis=0, return_index=True)
        return pts[np.sort(idx)]

    def _gravity_up(self):
        """Up vector in base frame: IMU 姿态优先，其次是（低通后的）加速度计。

        Livox Mid-360 的 IMU 不上报姿态（orientation 恒为单位四元数），
        这时必须退回加速度计，否则永远得到 (0,0,1)、坡度永远读成 0
        （上坡/侧倾时 flatness 会虚高）。

        **M2（2026-11-30）**：退回加速度计时用的是 ``on_imu`` 里 200 Hz 低通过的
        方向（``gravity_lpf_tau``，默认 0.3 s），不再用瞬时值 —— 瞬时值的方向抖动
        实测 pitch 2.64°/roll 3.43°，在 3 m 处就是 0.23 m 高程误差，是"融合地图
        被抹开 4 倍"的主因（见 ``a3d_core.smooth_up``）。
        IMU 掉线超过 0.5 s 或 ``gravity_lpf_tau<=0`` 时退回旧行为。
        """
        q = self.cloud_imu_q if self.cloud_imu_q is not None else self.imu_q
        if q is not None and not quat_is_identity(q):
            try:
                return up_from_imu_quaternion(*q)
            except Exception:  # noqa: BLE001
                pass
        if (self.gravity_lpf_tau > 0.0 and self._grav_up_lp is not None
                and (time.monotonic() - self._grav_up_wall) <= 0.5):
            return self._grav_up_lp
        if self._grav_up_lp_stale_warned is False:
            self._grav_up_lp_stale_warned = True
            if self.gravity_lpf_tau > 0.0:
                self.get_logger().warning(
                    '重力低通不可用（IMU 超过 0.5 s 没来，或还没收到 IMU）'
                    '→ 退回瞬时加速度计做水平化')
        acc = self.cloud_imu_acc if self.cloud_imu_acc is not None else self.imu_acc
        if acc is not None:
            if acc[2] < 0:      # gz reports specific force, +z when level
                acc = -acc
            n = np.linalg.norm(acc)
            if n > 1e-3:
                return acc / n
        return None

    def _publish_motion(self, cmd: Twist) -> None:
        """Angle mode sends a continuous setpoint to the lower bridge; the bridge
        discretises it into small F/L/R actions.  Velocity mode keeps the old
        direct /cmd_vel path for Gazebo."""
        self.motion_pub.publish(cmd)
        if self.drive_mode != 'angle':
            self.cmd_pub.publish(cmd)
        # 记住最近一次下发，供「清图」静止门控使用
        self._last_motion = cmd
        self._last_motion_t = time.monotonic()
        # 静止计时：控制循环每次下发都会更新，服务回调只读不写
        quiet = (abs(float(cmd.linear.x)) < 0.05
                 and abs(float(cmd.angular.z)) < 0.05)
        if not quiet:
            self._still_since = 0.0
        elif self._still_since == 0.0:
            self._still_since = self._last_motion_t

    def _is_still(self, hold: float = 1.0) -> bool:
        """最近一次下发速度接近 0 且持续 hold 秒（清图前的安全门控）。"""
        m = self._last_motion
        if abs(float(m.linear.x)) >= 0.05 or abs(float(m.angular.z)) >= 0.05:
            return False
        if self._still_since == 0.0:
            # 从来没下发过零速（例如控制循环没跑）：空闲够久也算静止
            return (self._last_motion_t == 0.0
                    or (time.monotonic() - self._last_motion_t) > hold)
        return (time.monotonic() - self._still_since) >= hold

    # ------------------------------------------------------------------ clear
    def _on_clear_map(self, request, response):
        """清空 local-map / A3D 内部状态（搬运机器人后防幽灵障碍）。

        std_srvs/Trigger：success=是否执行，message=JSON 摘要（含原因）。
        """
        stamp = time.time()
        if self.map is None:
            response.success = False
            response.message = json.dumps(
                {'ok': False, 'reason': 'map_disabled', 't': stamp})
            return response
        if getattr(self.scan, 'active', False):
            response.success = False
            response.message = json.dumps(
                {'ok': False, 'reason': 'scanning', 't': stamp})
            return response

        # 不再要求"用户先停车"（2026-11-29 实测：14 次请求 13 次被 moving 拒掉，
        # 因为 A3D 导航时恒有 v_min 巡航速度、自愈时恒在转）。
        # 改成服务自己先停车：把 setpoint 连续置零 clear_hold 秒，
        # 让底盘停下（桥会发 V,0,0 / S），再清图，然后自然恢复导航。
        self.recover_pending = False       # 打断正在进行的自愈
        self.recover.active = False
        t_end = time.monotonic() + max(0.0, self.clear_hold)
        while time.monotonic() < t_end:
            self._publish_motion(Twist())
            time.sleep(0.05)
        self._publish_motion(Twist())

        cells_before = int((self.map.cnt > 0).sum())
        # 清图只清"格子"，不动"位姿"：先取值再 clear()，并且用 self.pose
        # （地图系）而不是 self.odom_xy —— 后者在 use_odom_twist=false（实车
        # 部署值）下永远是 (0,0)，用它会让清图顺手把位姿清零、把目标距离
        # 重置成 |goal|（2026-11-30 实测）。
        px, py = float(self.pose[0]), float(self.pose[1])
        self.map.clear()
        pose = np.array([px, py, 0.0, self._current_yaw()])
        self.pose = pose
        self.map.pose = pose.copy()
        self.map.last_odom = self._current_odom_xy()
        # A3D 内部状态
        self.theta_filt = None
        self.low_v_count = 0
        self.failure_pose_hist.clear()
        self.failure_theta_hist.clear()
        self.failure_low_since = None
        self.failed = False
        self.failure_reason = ''
        self.nav_start = time.monotonic()
        # A3D-E 存在时一并清（未合入时 getattr 返回 None，安全跳过）
        esc = getattr(self, 'escape', None)
        if esc is not None:
            exit_all = getattr(esc, 'exit_all_escapes', None)
            if callable(exit_all):
                exit_all()
            counts = getattr(esc, 'fail_counts', None)
            if counts is not None:
                try:
                    counts.clear()
                except AttributeError:
                    pass

        cells_after = int((self.map.cnt > 0).sum())
        payload = {'t': stamp, 'stopped_for_s': round(self.clear_hold, 2),
                   'cells_before': cells_before,
                   'cells_after': cells_after, 'source': 'service'}
        response.success = True
        response.message = json.dumps(
            {'ok': True, 'cells_before': cells_before,
             'cells_after': cells_after, 't': stamp})
        self.map_cleared_pub.publish(String(data=json.dumps(payload)))
        self.get_logger().warning(
            f'local-map cleared: {cells_before} cells -> {cells_after}')
        return response

    def _check_navigation_failure(self, now: float, dist: float, result) -> bool:
        """Declare navigation failed after sustained no-progress/oscillation.

        This is a baseline A3D watchdog, not an escape algorithm.  It keeps
        the process alive so the CSV/state remains available; motion is zero.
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
    def _odom_yaw(self) -> float:
        """当前航向：/odom 的 yaw（a3d_odom 用陀螺积分，含零偏与 ZUPT）。"""
        if self.odom is not None:
            q = self.odom.pose.pose.orientation
            return quat_yaw(q.x, q.y, q.z, q.w)
        return float(self.pose[3])

    def _current_yaw(self) -> float:
        """给扫描/恢复用的航向（不能用 Livox IMU 的 orientation，它不提供姿态）。"""
        return pick_yaw(self.imu_q, self._odom_yaw(), self.yaw_source)

    def _current_odom_xy(self) -> np.ndarray:
        """当前位姿推算源的 (x, y)，**必须和 `on_cloud()` 里取的 `odom_xy` 一致**。

        `local_map.predict()` 拿它和 `last_odom` 做差得到位移，所以清图之后
        要把 `last_odom` 重新钉到当前值，否则下一帧那个差值会被
        `|d| < 1.0` 的跳变门控丢掉，地图系与 odom 系就永久错位了。
        """
        if self.odom is None:
            return np.zeros(2)
        if self.use_odom_twist:
            return np.asarray(self.odom_xy, dtype=float).copy()
        p = self.odom.pose.pose.position
        return np.array([float(p.x), float(p.y)])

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

    # ------------------------------------------------------------- recovery
    def _start_recovery(self, now: float, dist: float, result, x: float,
                        y: float) -> bool:
        """看门狗触发时先自愈：停车 → （清图）→ 原地转一圈 → 复位重试。

        返回 True 表示"已接收处理、本轮不要再动了"；False 表示该真 FAILED 了。
        """
        if not self.recover_enabled:
            return False
        # 上次恢复之后真的走远了 → 计数清零（恢复是有效的）
        if self.recover_pose is not None:
            moved = math.hypot(x - self.recover_pose[0], y - self.recover_pose[1])
            if moved >= self.recover_gain_dist:
                if self.recover_count:
                    self.get_logger().info(
                        f'恢复有效（已移动 {moved:.1f} m）→ 恢复计数清零')
                self.recover_count = 0
        if self.recover_count >= max(1, self.recover_max):
            return False

        self.recover_count += 1
        self.recover_pending = True
        self.recover_reason = self.failure_reason or 'watchdog'
        self.recover_hold_until = now + max(0.0, self.recover_hold)
        self.state = 'RECOVER'
        self._publish_motion(Twist())
        self.get_logger().warning(
            f'检测到无效导航（{self.recover_reason}）→ 第 {self.recover_count}/'
            f'{self.recover_max} 次自愈：停车 {self.recover_hold:.0f}s'
            + ('、清局部图' if self.recover_clear_map else '')
            + f'、原地 {self.recover.params.angle_deg:.0f}° 补图')
        if self.recover_clear_map and self.map is not None:
            cells = int((self.map.cnt > 0).sum())
            # **先取位姿再清图**：clear() 会把 map.pose 清零，以前是在 clear()
            # 之后才读 self.pose，读到的必然是 (0,0)（2026-11-30 实测 bug：
            # 位姿 (-9.48,-8.09)→(0,0)，dist 4.05 m→15.36 m = |goal|）。
            px, py = float(self.pose[0]), float(self.pose[1])
            self.map.clear()
            pose = np.array([px, py, 0.0, self._current_yaw()])
            self.pose, self.map.pose = pose, pose.copy()
            # last_odom 是给 predict() 和 odom_xy 做差用的，必须是 **odom 量**，
            # 不能填地图位姿，否则下一帧位移超过 1 m 会被当成跳变丢掉。
            self.map.last_odom = self._current_odom_xy()
            self.get_logger().info(
                f'自愈清图：{cells} 个 cell（位姿保持 ({px:.2f}, {py:.2f})）')
        self.theta_filt = None
        self.low_v_count = 0
        self.failed = False
        self.failure_reason = ''
        self.failure_pose_hist.clear()
        self.failure_theta_hist.clear()
        self.failure_low_since = None
        return True

    def _recover_tick(self, result, dist: float, yaw: float, z: float) -> None:
        """恢复流程：先停车等 hold，再原地转满一圈，然后复位计时器继续。"""
        now = time.monotonic()
        cmd = Twist()
        if now < self.recover_hold_until:
            self.state = 'RECOVER'
            if result is not None:
                self._publish_status(result, dist, yaw)
                self._publish_markers(result, float(self.pose[0]),
                                      float(self.pose[1]), yaw)
            self._publish_motion(cmd)
            self.frames += 1
            return
        if not self.recover.active:
            self.recover.begin(self._current_yaw(), now, 'recovery')
            self.state = 'RECOVER'
        status = self.recover.update(self._current_yaw(), now)
        if status == 'running':
            self.state = 'RECOVER'
            cmd.angular.z = float(self.recover.params.rate)
        else:
            dur = self.recover.finish(now)
            self.state = 'NAVIGATE'
            self.nav_start = time.monotonic()
            self.failure_pose_hist.clear()
            self.failure_theta_hist.clear()
            self.failure_low_since = None
            self.low_v_count = 0
            self.theta_filt = None
            self.recover_pose = (float(self.pose[0]), float(self.pose[1]))
            self.recover_pending = False
            self.get_logger().info(
                f'自愈完成：{self.recover.progress_deg:.0f}° / {dur:.1f}s'
                f'（{self.recover.result}）→ 继续导航')
        if result is not None:
            self._publish_status(result, dist, yaw)
            self._publish_markers(result, float(self.pose[0]),
                                  float(self.pose[1]), yaw)
            self._log_csv(result, dist, yaw, z)
        self._publish_motion(cmd)
        self.frames += 1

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

        # A3D force direction, clipped to a goal-oriented envelope.  Without
        # this the free-space term can rotate the robot away from the goal
        # until the two terms cancel (the local-minimum deadlock).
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
            # 当前目标：web_ui 靠这个回显确认「前往目标」是否真送到了 A3D
            'goal': [round(float(self.goal_x), 2), round(float(self.goal_y), 2)],
            # 当前位姿：用的是 self.pose（地图系）；odom_xy 在
            # use_odom_twist=false 时不更新，曾导致页面上 x/y 恒为 0
            'x': round(float(self.pose[0]), 3),
            'y': round(float(self.pose[1]), 3),
            'yaw': round(float(yaw), 4),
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
            'goal_received': bool(self.goal_received),
            'recover_count': int(self.recover_count),
            'failure_reason': self.failure_reason or '',
        }
        self.status_pub.publish(String(data=json.dumps(payload)))
        self.theta_pub.publish(Float32(data=float(result.theta)))
        self.vratio_pub.publish(Float32(data=float(result.v_ratio)))
        self._publish_ssmap()

    def _publish_ssmap(self) -> None:
        """把 SS-Map（局部 2.5D 高程面）发成 PointCloud2，供录制/离线分析。

        local_map 里攒的是 (x, y, 平均高程) 的栅格；surface() 把有观测的格子
        全部吐成 (N,3)。这里降频发（默认 2 Hz），单元多时一帧也就几十 KB。
        """
        if self.ssmap_pub is None or self.map is None:
            return
        now = time.time()
        if now - self._last_ssmap_t < 1.0 / max(self.ssmap_hz, 1e-3):
            return
        self._last_ssmap_t = now
        try:
            pts = self.map.surface()
        except Exception:  # noqa: BLE001 - 地图不该拖垮控制循环
            return
        if pts is None or getattr(pts, 'shape', (0,))[0] == 0:
            return
        arr = np.ascontiguousarray(pts, dtype=np.float32)
        msg = PointCloud2()
        msg.header.frame_id = self.map_frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.height = 1
        msg.width = int(arr.shape[0])
        msg.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * int(arr.shape[0])
        msg.is_dense = True
        msg.data = arr.tobytes()
        try:
            self.ssmap_pub.publish(msg)
        except Exception:  # noqa: BLE001
            pass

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

        # ---- 24 相位势场（低频发布，供网页极坐标图）------------------
        now_s = self.get_clock().now().nanoseconds * 1e-9
        if (now_s - self._last_sector_t) >= 1.0 / max(0.2, self.sector_period):
            self._last_sector_t = now_s
            sectors = Float32MultiArray()
            try:
                sectors.data = ([float(v) for v in self.last_h]
                                + [float(self.last_theta),
                                   float(self.last_vratio),
                                   float(self.last_dist)])
            except Exception:  # noqa: BLE001
                sectors.data = []
            self.sector_pub.publish(sectors)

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
        row = [self.get_clock().now().nanoseconds * 1e-9,
               self.pose[0], self.pose[1], yaw, dist, result.theta, result.v_ratio,
               self.v_max * result.v_ratio, self.state, result.i_goal,
               z, self.map.stats.icp_rmse if self.map else float('nan')]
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
                'use_odom_twist': self.use_odom_twist,
                'require_goal': self.require_goal,
                'scan_enabled': bool(self.scan.params.enabled),
                'failure_watchdog': self.failure_watchdog,
                'failure_window': self.failure_window,
                'failure_displacement': self.failure_displacement,
                'failure_hold': self.failure_hold,
            },
            'map': {
                'enabled': self.map_enabled,
                'used_for_a3d': self.use_map_for_a3d,
                'res': self.map_res,
                'half_extent': self.map_half_extent,
                'window_mode': self.map_window_mode,
                'window_dist': self.map_window_dist,
                'window_ticks': self.map_window_ticks,
                'radius': self.map_radius,
                'window': self.map_window,
                'icp_iters': self.icp_iters,
                'icp_mode': self.icp_mode,
                'min_point_range': self.min_point_range,
                'max_point_range': self.max_point_range,
            },
            'topics': {
                'cloud': self.cloud_topic, 'imu': self.imu_topic,
                'odom': self.odom_topic, 'base_frame': self.base_frame,
                'map_frame': self.map_frame,
                'sector_publish_hz': self.sector_period,
                'ssmap_publish_hz': self.ssmap_hz,
            },
            'goal': [self.goal_x, self.goal_y],
        }

    def _dump_snapshot(self, result, scan, cloud, dist: float, stamp: float) -> None:
        for d in result.sector_debug:
            d['h'] = float(result.h[d['sector']])
            d['lam'] = float(result.lam[d['sector']])
        data = {
            'params': self._params_dict(),
            'stamp': float(stamp),
            'pose': self.pose.copy(),
            'goal': np.array([self.goal_x, self.goal_y], dtype=float),
            'dist': float(dist),
            'scan': np.asarray(scan),
            'cloud': np.asarray(cloud),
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
            'map_stats': asdict(self.map.stats) if self.map else {},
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
            f'snapshot {path}: {len(cloud)} points, {len(result.sector_debug)} sectors')


def main() -> None:
    rclpy.init()
    node = A3DNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 正常退出，别打 traceback（ExternalShutdownException /
        # RCLError 是 rclpy 在信号处理里二次 shutdown 抛的，属正常收尾）
        if type(exc).__name__ not in ('ExternalShutdownException', 'RCLError'):
            raise
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 已经被信号处理关过了
            pass


if __name__ == '__main__':
    main()
