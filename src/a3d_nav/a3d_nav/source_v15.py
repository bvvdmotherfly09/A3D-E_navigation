"""V1.5 localmap + /odom/IMU source for the common A3D planner.

This file is the *only* V1.5 code used by the unified comparison planner.  The
A3D/A3D-E algorithm lives in the common node; this source only produces:

    pose = (x, y, z, yaw)          in the odom frame (``localmap_frame=odom``)
                                    or the GNSS ENU frame (``localmap_frame=enu``)
    world_points = Nx3             in the same frame, gravity aligned

The map is the V1.5 robot-centric 2.5D LocalMap (0.15 m, R=15 m, distance
window 10 m).  Its ``extract()`` returns body-frame points; they are rotated
back into odom with the same pose so the common planner can call
``map_to_level_body`` exactly like it does for M2.

``localmap_frame=enu`` is the V3 path: the LocalMap stays in odom, and a small
three-state EKF (``[E, N, psi]``) turns odom increments into ENU using
low-rate, median-filtered GNSS.  No LIO is involved.
"""
from __future__ import annotations

import math
import time
from collections import deque

import numpy as np
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

from .a3d_core import align_up_to_z, quat_to_matrix, up_from_imu_quaternion
from .enu_kf import EnuEkf, EnuEkfParams, windowed_gnss
from .local_map_v15 import LocalMap
from .yaw_fusion import YawFusion, YawFusionParams, wrap_angle


def smooth_up(acc, prev, dt: float, tau: float):
    """First-order IIR on the gravity direction, renormalised.

    A single accelerometer sample rotates 1-3 deg frame to frame on a tracked
    vehicle.  Feeding that straight into ``align_up_to_z`` puts the jitter into
    every levelled scan, hence into each map cell's z (and into the slope gate).
    ``tau`` is the time constant in seconds; ``tau<=0`` or a bad ``dt`` restarts
    from the current sample (which is the V3 upstream behaviour).
    """
    a = np.asarray(acc, dtype=float)
    n = float(np.linalg.norm(a))
    if not np.isfinite(n) or n < 1e-6:
        return prev
    a = a / n
    if prev is None or tau <= 0.0 or dt <= 0.0 or dt > 0.5:
        out = a
    else:
        k = 1.0 - math.exp(-dt / tau)
        out = (1.0 - k) * np.asarray(prev, dtype=float) + k * a
        nn = float(np.linalg.norm(out))
        if nn < 1e-6:
            return a
        out = out / nn
    # Accelerometers measure +g along "up" at rest; some drivers report the
    # opposite sign (same convention V3 uses on the raw sample).
    if out[2] < 0.0:
        out = -out
    return out


def attitude_ok(q) -> bool:
    """``q`` 看起来是**真姿态**而不是常数恒等四元数？

    Mid-360 的 IMU 按协议只发 gyro+acc（6 个 float），``livox_ros_driver2``
    从不填 ``orientation``，所以每一帧都是 ROS 默认的 (0,0,0,1)。
    把它当"水平、航向 0"会让规划器的航向被**冻在 0**（V3 的 ``fused``
    路径是 ``yaw = imu_yaw + yaw_corr``，``imu_yaw`` 恒为 0 就只剩零偏修正），
    所以这里把恒等四元数判成"没有姿态"，由调用方回退到 ``/odom`` 的 yaw。
    """
    if q is None:
        return False
    try:
        n = math.sqrt(sum(float(v) * float(v) for v in q))
    except (TypeError, ValueError):
        return False
    if not math.isfinite(n) or n < 0.5:
        return False
    return (abs(float(q[0])) + abs(float(q[1])) + abs(float(q[2]))) > 1e-3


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

        # ---- published local map (PC 可视化 / 遥测适配层的输入) --------------
        # V2 里 15 m 局部图是 FAST-LIO 的话题 /lio/local_map；V3 的图在节点内
        # 生成，所以这里把它发出来，话题名沿用 V2 的形状（世界系 PointCloud2），
        # 由 a3d_pc_telemetry 转发成 PC 期望的 /a3d/ssmap。
        self.publish_map = bool(node.declare_parameter(
            'publish_local_map', True).value)
        self.map_topic = str(node.declare_parameter(
            'local_map_pub_topic', '/a3d/local_map').value)
        self.map_publish_hz = float(node.declare_parameter(
            'local_map_pub_hz', 2.0).value)
        # 重力的低通时间常数 [s]。0 = 上游 V3 行为（每帧瞬时加速度）。
        self.gravity_lpf_tau = float(node.declare_parameter(
            'gravity_lpf_tau', 0.0).value)

        # ---- output frame / GNSS --------------------------------------------
        # 'odom': historical V1.5 (local map and planner in odom).
        # 'enu' : V3.  The LocalMap still lives in odom, but every output pose
        #         and world point is re-expressed in GNSS ENU by a low-rate
        #         EKF.  No LIO is involved.
        # A3DNode already declared this parameter (it also selects map_frame);
        # read the node attribute instead of declaring it twice.
        if hasattr(node, 'localmap_frame'):
            self.localmap_frame = str(node.localmap_frame).lower()
        else:
            self.localmap_frame = str(node.declare_parameter(
                'localmap_frame', 'odom').value).lower()
        if self.localmap_frame not in ('odom', 'enu'):
            raise ValueError(f'unknown localmap_frame {self.localmap_frame!r}')
        self.frame = self.localmap_frame
        # A3DNode already declares gnss_topic for its optional goal smoothing.
        self.gnss_topic = str(getattr(node, 'gnss_topic', '/gnss/fix'))
        self.gnss_ref_mode = str(node.declare_parameter(
            'gnss_ref_mode', 'first').value).lower()
        self.gnss_ref_lat = float(node.declare_parameter(
            'gnss_ref_lat', 0.0).value)
        self.gnss_ref_lon = float(node.declare_parameter(
            'gnss_ref_lon', 0.0).value)
        self.gnss_sigma = float(node.declare_parameter(
            'gnss_sigma', 1.0).value)
        self.gnss_min_sigma = float(node.declare_parameter(
            'gnss_min_sigma', 0.60).value)
        # 修正频率：0.2 Hz = 每 5 s 一次；观测值取这 5 s 里所有 fix 的**均值**。
        # GNSS 1 Hz、单点 sigma 1–2 m，均值把它压到 ~0.5–0.9 m，
        # 代价是观测时刻滞后约 2.5 s（更新时用 ref_e/ref_n 对着那个时刻的预测算新息）。
        self.gnss_update_hz = float(node.declare_parameter(
            'gnss_update_hz', 0.2).value)
        self.gnss_window_s = float(node.declare_parameter(
            'gnss_window_s', 5.0).value)
        self.gnss_agg = str(node.declare_parameter(
            'gnss_agg', 'mean').value).lower()
        if self.gnss_agg not in ('mean', 'median'):
            raise ValueError(f'unknown gnss_agg {self.gnss_agg!r}')
        self.gnss_window = int(node.declare_parameter(
            'gnss_window', 10).value)
        self.gnss_min_fixes = int(node.declare_parameter(
            'gnss_min_fixes', 3).value)
        self.gnss_max_age = float(node.declare_parameter(
            'gnss_max_age', 2.0).value)
        self.gnss_gate_chi2 = float(node.declare_parameter(
            'gnss_gate_chi2', 13.8).value)
        # 连续被拒：每拒一次放大位置方差，拒满 N 次直接以 GNSS 重锚。
        self.gnss_inflate = float(node.declare_parameter(
            'gnss_inflate_on_reject', 4.0).value)
        self.gnss_reanchor_streak = int(node.declare_parameter(
            'gnss_reanchor_streak', 3).value)
        self.initial_psi = float(node.declare_parameter(
            'initial_psi', 0.0).value)
        self.gnss_update_psi = bool(node.declare_parameter(
            'gnss_update_psi', False).value)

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

        self.ekf = EnuEkf(EnuEkfParams(
            enable_scale=bool(node.declare_parameter(
                'ekf_scale_enabled', True).value),
            sigma_trans=float(node.declare_parameter(
                'ekf_sigma_trans', 0.05).value),
            sigma_trans_rel=float(node.declare_parameter(
                'ekf_sigma_trans_rel', 0.05).value),
            sigma_yaw_deg=float(node.declare_parameter(
                'ekf_sigma_yaw_deg', 0.05).value),
            sigma_scale=float(node.declare_parameter(
                'ekf_sigma_scale', 0.004).value),
            sigma_gnss=self.gnss_sigma,
            min_sigma_gnss=self.gnss_min_sigma,
            gate_chi2=self.gnss_gate_chi2,
            max_lio_step=0.50,
            max_lio_dpsi=0.60,
        ))
        self.gnss_latest = None       # (stamp, e, n, sigma)
        # 窗口按**时间**取（不是按条数）：接收机可能是 1 Hz 也可能是 10 Hz，
        # 条数会在两种情况下差 10 倍。这里留够 5 s × 12 Hz 的余量。
        self._gnss_keep = max(self.gnss_window, int(self.gnss_window_s * 12) + 2)
        self.gnss_hist = deque(maxlen=self._gnss_keep)
        self.gnss_raw = deque(maxlen=max(1, self.gnss_window))
        # 预测位置历史：延迟观测（5 s 均值）要对「那个时刻的预测」算新息
        self.enu_pred = deque(maxlen=400)
        self.gnss_window_n = 0
        self.last_reanchor = 0
        self.ref_set = False
        self.ref_origin = (0.0, 0.0)
        self.gnss_seen = 0
        self.gnss_accepts = 0
        self.gnss_outliers = 0
        self.last_gnss_update = -1.0
        self.last_d2 = float('nan')
        self.enu_ready = False
        self.last_enu_pose = None
        self.last_enu_stamp = None
        self.enu_tf = TransformBroadcaster(node) if self.frame == 'enu' else None

        self.imu_q = None
        self.imu_acc = None
        self.imu_gyro = None
        self.imu_hist = deque(maxlen=600)
        self.grav_up_lp = None          # filtered gravity direction (unit)
        self.grav_up_wall = 0.0
        self._imu_prev_stamp = None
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
        self._last_map_pub = 0.0
        self.map_pub = (node.create_publisher(PointCloud2, self.map_topic, 5)
                        if self.publish_map else None)
        self.map_frame_pub = str(getattr(node, 'map_frame', self.frame))

        sensor_qos = QoSProfile(depth=5,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST)
        node.create_subscription(PointCloud2, self.cloud_topic,
                                 self.on_cloud, sensor_qos)
        node.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
        node.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        if self.frame == 'enu':
            node.create_subscription(NavSatFix, self.gnss_topic,
                                     self.on_gnss, 20)
        node.get_logger().info(
            f'SourceV15: cloud={self.cloud_topic} odom={self.odom_topic} '
            f'map_res={self.map_res:.2f} window={self.map_window_dist:.0f}m '
            f'icp={self.icp_mode} yaw={self.yaw_source} '
            f'frame={self.frame}')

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
            'gnss_fixes': self.gnss_seen,
            'gnss_accepts': self.gnss_accepts,
            'gnss_outliers': self.gnss_outliers,
            'gnss_ready': self.enu_ready,
            'gnss_d2': self.last_d2,
            'gnss_window_n': self.gnss_window_n,
            'gnss_window_s': self.gnss_window_s,
            'gnss_update_hz': self.gnss_update_hz,
            'odom_scale': (self.ekf.odom_scale if self.enu_ready
                           else float('nan')),
            'odom_scale_sigma': (self.ekf.scale_sigma if self.enu_ready
                                 else float('nan')),
            'gnss_psi_deg': (math.degrees(self.ekf.psi)
                             if self.enu_ready else float('nan')),
            'gnss_pos_sigma': (self.ekf.pos_sigma
                               if self.enu_ready else float('nan')),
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
        # Filtered gravity direction at the full IMU rate (200 Hz on the
        # Mid-360).  ``gravity_lpf_tau<=0`` keeps the raw sample, i.e. the V3
        # upstream behaviour.
        if self.gravity_lpf_tau > 0.0:
            dt = (0.0 if self._imu_prev_stamp is None
                  else max(0.0, stamp - self._imu_prev_stamp))
            self.grav_up_lp = smooth_up(self.imu_acc, self.grav_up_lp, dt,
                                       self.gravity_lpf_tau)
            self.grav_up_wall = time.monotonic()
        self._imu_prev_stamp = stamp

    def _imu_at(self, stamp: float):
        if not self.imu_hist or stamp <= 0.0:
            return self.imu_q, self.imu_acc, self.imu_gyro
        best = min(self.imu_hist, key=lambda item: abs(item[0] - stamp))
        return best[1], best[2], best[3]

    # ------------------------------------------------------------- GNSS / ENU
    def on_gnss(self, msg: NavSatFix) -> None:
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        if int(msg.status.status) < 0:
            return
        now = self.node.get_clock().now().nanoseconds * 1e-9
        if not self.ref_set:
            if (self.gnss_ref_mode == 'fixed'
                    and abs(self.gnss_ref_lat) > 1e-6
                    and abs(self.gnss_ref_lon) > 1e-6):
                self.ref_origin = (self.gnss_ref_lat, self.gnss_ref_lon)
                self.ref_set = True
            else:
                # A single 1 m fix is a noisy origin.  Use the median of the
                # first window so the global frame has a sub-metre offset.
                self.gnss_raw.append((float(msg.latitude),
                                      float(msg.longitude)))
                if len(self.gnss_raw) < max(1, self.gnss_min_fixes):
                    self.gnss_seen += 1
                    return
                self.ref_origin = (
                    float(np.median([v[0] for v in self.gnss_raw])),
                    float(np.median([v[1] for v in self.gnss_raw])),
                )
                self.ref_set = True
            self.node.get_logger().info(
                f'V15 ENU origin lat={self.ref_origin[0]:.7f} '
                f'lon={self.ref_origin[1]:.7f} ({self.gnss_ref_mode})')
        lat0, lon0 = self.ref_origin
        e = (msg.longitude - lon0) * 111320.0 * math.cos(math.radians(lat0))
        n = (msg.latitude - lat0) * 110540.0
        cov = msg.position_covariance
        cov_xx = float(cov[0]) if len(cov) > 0 else 0.0
        cov_yy = float(cov[4]) if len(cov) > 4 else 0.0
        sigma = self.ekf.gnss_sigma(cov_xx, cov_yy)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = now
        self.gnss_latest = (stamp, float(e), float(n), float(sigma))
        self.gnss_hist.append(self.gnss_latest)
        self.gnss_seen += 1
        if self.gnss_seen % 100 == 0:
            self.node.get_logger().info(
                f'V15 GNSS fixes={self.gnss_seen} '
                f'latest=({e:+.2f},{n:+.2f}) sigma={sigma:.2f}m')

    def _filtered_gnss(self, now: float):
        """最近 ``gnss_window_s`` 秒内所有 fix 的聚合值（默认均值）。

        聚合逻辑在 ``enu_kf.windowed_gnss`` 里（纯函数，离线评测脚本共用同一份）。
        返回 ``(stamp_cen, e, n, sigma_eff, n_fix)``；``stamp_cen`` 是窗口质心
        时刻，用来在预测历史里取"这个观测对应的预测位置"（延迟观测对齐）。
        """
        out = windowed_gnss(self.gnss_hist, now,
                            window_s=self.gnss_window_s,
                            agg=self.gnss_agg,
                            min_fixes=self.gnss_min_fixes,
                            max_age=self.gnss_max_age,
                            min_sigma=self.gnss_min_sigma)
        if out is not None:
            self.gnss_window_n = int(out[4])
        return out

    def _pred_at(self, stamp: float):
        """预测位置历史里最接近 ``stamp`` 的 (E, N)；没有历史就返回 None。"""
        if not self.enu_pred:
            return None
        best = min(self.enu_pred, key=lambda it: abs(it[0] - float(stamp)))
        return float(best[1]), float(best[2])

    def _init_enu(self, pose_odom: np.ndarray, stamp: float) -> bool:
        g = self._filtered_gnss(stamp)
        if g is None:
            return False
        _stamp, e, n, _sigma, nfix = g
        self.ekf.initialize(e, n, self.initial_psi)
        self.enu_ready = True
        self.last_enu_pose = np.asarray(pose_odom, dtype=float).copy()
        self.last_enu_stamp = float(stamp)
        self.enu_pred.clear()
        self.enu_pred.append((float(stamp), float(e), float(n)))
        self.node.get_logger().info(
            f'V15 ENU initialised: E={e:.2f} N={n:.2f} '
            f'psi={math.degrees(self.initial_psi):+.1f}deg '
            f'({nfix} fixes / {self.gnss_window_s:g}s window)')
        return True

    def _update_enu(self, pose_odom: np.ndarray, stamp: float):
        """Predict with odom increments, correct at ``gnss_update_hz`` (0.2 Hz).

        Returns ``(pose_enu, psi, tx, ty)`` or ``None`` while waiting for the
        first GNSS window.  The LocalMap itself stays in odom; this method only
        re-expresses its output.
        """
        if not self.enu_ready:
            if not self._init_enu(pose_odom, stamp):
                return None
        else:
            if self.last_enu_pose is not None:
                dt = float(stamp) - float(self.last_enu_stamp)
                if 0.0 < dt <= 1.0:
                    dx = float(pose_odom[0] - self.last_enu_pose[0])
                    dy = float(pose_odom[1] - self.last_enu_pose[1])
                    dpsi = wrap_angle(float(pose_odom[3] - self.last_enu_pose[3]))
                    if not self.ekf.predict(dx, dy, dpsi, dt):
                        self.node.get_logger().warning(
                            f'V15 ENU odom jump rejected: '
                            f'd=({dx:+.2f},{dy:+.2f}) '
                            f'dpsi={math.degrees(dpsi):+.1f}deg dt={dt:.2f}s',
                            throttle_duration_sec=2.0)
            self.last_enu_pose = np.asarray(pose_odom, dtype=float).copy()
            self.last_enu_stamp = float(stamp)
            self.enu_pred.append((float(stamp), float(self.ekf.x[0]),
                                  float(self.ekf.x[1])))

        # 低频（默认 0.2 Hz = 每 5 s）GNSS 修正：窗口均值 + 延迟观测对齐。
        due = (self.last_gnss_update < 0.0
               or float(stamp) - self.last_gnss_update
               >= 1.0 / max(0.05, self.gnss_update_hz))
        if due:
            g = self._filtered_gnss(stamp)
            if g is not None:
                cen, e, n, sigma, nfix = g
                pred = self._pred_at(cen)
                ref_e = pred[0] if pred else None
                ref_n = pred[1] if pred else None
                d2, ok = self.ekf.update_gnss(
                    e, n, sigma,
                    allow_yaw=self.gnss_update_psi,
                    ref_e=ref_e, ref_n=ref_n)
                self.last_d2 = d2
                self.last_gnss_update = float(stamp)
                if ok:
                    self.gnss_accepts += 1
                    self.node.get_logger().info(
                        f'V15 GNSS 修正 #{self.gnss_accepts}: '
                        f'E={e:+.2f} N={n:+.2f} ({nfix} fix, {self.gnss_window_s:g}s 均值) '
                        f'sigma={sigma:.2f}m d2={d2:.1f} '
                        f'scale={self.ekf.odom_scale:.3f}±{self.ekf.scale_sigma:.3f} '
                        f'sig_pos={self.ekf.pos_sigma:.2f}m',
                        throttle_duration_sec=1.0)
                else:
                    self.gnss_outliers += 1
                    # 被拒 ≠ GNSS 错：先承认自己不确定（放大 P），再不行就重锚。
                    self.ekf.inflate_position(self.gnss_inflate)
                    self.node.get_logger().warning(
                        f'V15 GNSS rejected: d2={d2:.1f} sigma={sigma:.2f}m '
                        f'streak={self.ekf.reject_streak} '
                        f'（已放大位置方差 ×{self.gnss_inflate:g}）')
                    if (self.gnss_reanchor_streak > 0
                            and self.ekf.reject_streak
                            >= self.gnss_reanchor_streak):
                        # 连续拒满 N 次：以**最新** fix 为准重锚（窗口均值滞后
                        # 2.5 s，重锚要的是"现在在哪"）。
                        re = rn = None
                        if (self.gnss_latest is not None
                                and abs(float(stamp) - self.gnss_latest[0])
                                <= max(0.05, self.gnss_max_age)):
                            re, rn = self.gnss_latest[1], self.gnss_latest[2]
                        else:
                            re, rn = e, n
                        self.ekf.reanchor(re, rn)
                        self.last_reanchor = int(stamp * 1000)
                        self.node.get_logger().warning(
                            f'V15 GNSS 连续被拒 {self.gnss_reanchor_streak} 次 → '
                            f'重锚到 E={re:+.2f} N={rn:+.2f}（否则位姿会一直'
                            f'按航位推算漂下去）')

        psi, tx, ty = self.ekf.transform_map_pose(
            float(pose_odom[0]), float(pose_odom[1]), float(pose_odom[3]))
        c, s = math.cos(psi), math.sin(psi)
        e = c * float(pose_odom[0]) - s * float(pose_odom[1]) + tx
        n = s * float(pose_odom[0]) + c * float(pose_odom[1]) + ty
        yaw = wrap_angle(float(pose_odom[3]) + psi)
        pose_enu = np.array([e, n, float(pose_odom[2]), yaw], dtype=float)
        return pose_enu, psi, tx, ty

    @staticmethod
    def _world_to_enu(points: np.ndarray, psi: float, tx: float, ty: float) -> np.ndarray:
        pts = np.asarray(points, dtype=float)
        if pts.size == 0:
            return pts.reshape(0, 3)
        c, s = math.cos(psi), math.sin(psi)
        out = pts.copy()
        out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + tx
        out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + ty
        return out

    def _publish_enu_tf(self, psi: float, tx: float, ty: float,
                        stamp: float) -> None:
        if self.enu_tf is None:
            return
        tr = TransformStamped()
        if stamp > 0.0:
            sec = int(math.floor(stamp))
            nsec = int(round((stamp - sec) * 1e9))
            if nsec >= 1000000000:
                sec += 1
                nsec -= 1000000000
            tr.header.stamp.sec = sec
            tr.header.stamp.nanosec = nsec
        else:
            tr.header.stamp = self.node.get_clock().now().to_msg()
        tr.header.frame_id = 'enu'
        tr.child_frame_id = 'odom'
        tr.transform.translation.x = float(tx)
        tr.transform.translation.y = float(ty)
        tr.transform.rotation.z = math.sin(float(psi) * 0.5)
        tr.transform.rotation.w = math.cos(float(psi) * 0.5)
        self.enu_tf.sendTransform(tr)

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
        # gyro z 无论有没有姿态都要给出去：零偏估计（ZARU）只靠它。
        wz_gyro = float(gyro[2]) if gyro is not None else None
        if attitude_ok(q):
            yaw_imu = _quat_yaw(*q)
        else:
            # 驱动不发姿态（板上实际情形）：航向改用 /odom 的 yaw
            # —— 那是 a3d_odom 里陀螺积分出来的，已经在 90° 手转上验过
            # （bias 去掉后与下位机 QMI8658 yaw 差 0.2°）。
            q = msg.pose.pose.orientation
            yaw_imu = _quat_yaw(q.x, q.y, q.z, q.w)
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
        # Filtered direction first: it is the reason ``gravity_lpf_tau`` exists.
        if (self.gravity_lpf_tau > 0.0 and self.grav_up_lp is not None
                and time.monotonic() - self.grav_up_wall <= 0.5):
            return np.asarray(self.grav_up_lp, dtype=float)
        # 加速度优先：它直接测重力。
        #
        # 台架实测（2026-12-10）：板上 Livox Mid-360 驱动给的 orientation 是
        # **常数恒等四元数 (0,0,0,1)**（200 Hz 全是它），于是 V3 上游那条
        # "四元数优先" 的分支会返回 up=+z，等于**完全不做倾斜补偿**——
        # 而实测安装倾角约 4°，这份倾角就白白留在图里（再叠上静态 TF 的
        # 5° 会变成 ~9° 的地面坡度）。加速度是真值（|a|=0.995 g，
        # 重力根 (-0.068, +0.017, +0.992)），所以顺序反过来。
        acc = (self.cloud_imu_acc if self.cloud_imu_acc is not None
               else self.imu_acc)
        if acc is not None:
            if acc[2] < 0:
                acc = -acc
            n = np.linalg.norm(acc)
            if n > 1e-3:
                return acc / n
        q = self.cloud_imu_q if self.cloud_imu_q is not None else self.imu_q
        if attitude_ok(q):
            try:
                return up_from_imu_quaternion(*q)
            except Exception:  # noqa: BLE001
                pass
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
            if attitude_ok(self.cloud_imu_q):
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
        elif attitude_ok(self.cloud_imu_q):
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
        pose_odom = np.asarray(pose, dtype=float)
        world_odom = body_to_world(pts_body, pose_odom)

        if self.frame == 'enu':
            enu = self._update_enu(pose_odom, stamp)
            if enu is None:
                # Wait for the first GNSS window; do not expose an odom pose
                # under an ENU frame.
                return
            pose_out, psi, tx, ty = enu
            self._publish_enu_tf(psi, tx, ty, stamp)
            self.pose = np.asarray(pose_out, dtype=float)
            self.world = self._world_to_enu(world_odom, psi, tx, ty)
        else:
            self.pose = pose_odom
            self.world = world_odom
        self.stamp = float(stamp)
        self.latest_wall = time.monotonic()
        self.frames += 1
        self.node.latest_map_world = self.world
        self.node.latest_wall = self.latest_wall
        self.node.latest_stamp = stamp
        self.node.source_pose = self.pose
        self.node.source_stamp = stamp
        self.node.source_map_points = int(len(self.world))
        self._publish_map(stamp)

    def _publish_map(self, stamp: float) -> None:
        """Publish the world-frame 2.5D surface (PC 可视化用，非导航输入)."""
        if self.map_pub is None or len(self.world) == 0:
            return
        now = time.monotonic()
        if now - self._last_map_pub < 1.0 / max(0.2, self.map_publish_hz):
            return
        self._last_map_pub = now
        header = Header()
        header.stamp = Time(seconds=float(stamp)).to_msg()
        header.frame_id = self.map_frame_pub
        try:
            msg = point_cloud2.create_cloud_xyz32(
                header, np.asarray(self.world, dtype=np.float32))
        except Exception as exc:  # noqa: BLE001 - never break navigation
            self.node.get_logger().warning(
                f'local map publish failed: {exc}', throttle_duration_sec=10.0)
            return
        self.map_pub.publish(msg)
