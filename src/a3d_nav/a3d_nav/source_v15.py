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
from .enu_kf import (EnuEkf, EnuEkfParams, GnssFixFilter, estimate_frame_psi,
                     rotate_goal_xy, windowed_gnss)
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
        # 观测形态：
        #   'delta' —— 只观测「这 20 s 走了多少」（两个窗口均值之差），GNSS 的
        #              共模偏置在差分里相消，位姿不会跟着绝对解跳；
        #   'abs'   —— 旧的绝对位置观测（0.2 Hz 那套），留着做对照。
        self.gnss_obs_mode = str(node.declare_parameter(
            'gnss_obs_mode', 'delta').value).lower()
        if self.gnss_obs_mode not in ('delta', 'abs'):
            raise ValueError(f'unknown gnss_obs_mode {self.gnss_obs_mode!r}')
        # 修正频率：delta 模式默认 0.05 Hz = 每 20 s 一次（观测值取最近 5 s 的
        # 均值）。窗口均值的噪声被均值压到 cm 级，所以 20 s 才修一次也够；
        # 修得越稀，位姿被噪声推动的次数越少 —— 长程导航要的就是这个稳。
        self.gnss_update_hz = float(node.declare_parameter(
            'gnss_update_hz', 0.05).value)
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
        # 增量观测的随机噪声（一个窗口均值的 σ），R = 2σ²。
        self.gnss_delta_sigma = float(node.declare_parameter(
            'gnss_delta_sigma', 0.30).value)
        # 可选：把绝对残差的一小部分渗进位置，慢慢消掉锚点继承的常数偏置。
        # 0 = 纯增量（绝对偏置是常数，不影响局部导航）；0.05 ≈ 时间常数 400 s。
        self.gnss_abs_gain = float(node.declare_parameter(
            'gnss_abs_gain', 0.0).value)
        # ---- GNSS fix 级门控 + 平滑 -----------------------------------------
        # 跳变太大的原始 fix 直接丢弃（多径/星历跳变，实测 10 m 级），合理数据
        # 先 EMA 平滑再进窗口（1 Hz 相邻位移中位只有 0.02–0.04 m，平滑只为压
        # 偶发的单点噪声）。连续被拒满 max_streak 条 → 以最新 fix 重设基准。
        self.gnss_filter = GnssFixFilter(
            max_step=float(node.declare_parameter(
                'gnss_step_max', 2.0).value),
            max_rate=float(node.declare_parameter(
                'gnss_step_rate', 1.0).value),
            max_streak=int(node.declare_parameter(
                'gnss_step_max_streak', 30).value),
            alpha=float(node.declare_parameter(
                'gnss_smooth_alpha', 0.5).value),
        )
        # 位置修正的限速：psi 标定完成 / 连拒重锚时不许一帧跳完（实测到过单帧
        # 3.5 m），按这个速度摊到后续帧里。0 = 旧行为（一帧跳完）。
        self.gnss_slew_mps = float(node.declare_parameter(
            'gnss_slew_mps', 2.0).value)
        self.pos_slew = None            # 待摊开的位置修正 [m]（ENU）
        self._slew_stamp = None
        # ---- 是否用 GNSS 去**修位姿** ---------------------------------------
        # 12-17 现场实测（bag a3d_20261217_144814）：履带里程计与实际行驶一致，
        # 而 GNSS 的 5 s 位移只有里程计的 1/5~1/10（方向对、量级系统性偏小）→
        # 每 5 s 的位移观测把位姿往回拉 0.5 m，把正确的里程计拖坏。观测本身错，
        # 降低频率不解决（照拉不误），所以默认关掉：ENU 系仍由「GNSS 前 N 帧
        # 定的原点 + 启动朝向协议 psi=+90°」建立，之后的位姿只靠里程计递推
        # （里程计已经过 IMU 短窗校验）。开回 true 就恢复 0.2 Hz 位移修正。
        self.gnss_correct = bool(node.declare_parameter(
            'gnss_correct', True).value)
        if not self.gnss_correct and self.frame == 'enu':
            node.get_logger().info(
                'V15 GNSS 修正：关闭（gnss_correct=false）→ 位姿只靠里程计递推；'
                'ENU 原点仍来自 GNSS 前几帧 + 启动朝向协议 psi=+90°')
        # ---- 启动朝向协议 ----------------------------------------------------
        # 约定：**每次启动时车头朝正北**。a3d_odom 的 yaw 从 0 起算、里程计系的
        # x 轴 = 开机时的车头方向，所以「车头朝北」⇒ 里程计 +x = 北 ⇒
        # odom→ENU 的帧旋转 psi = +90°（ENU 的 x 是东、y 是北）。
        # 这就是 initial_psi 的**默认值**；实跑时 gnss_psi_auto 再用直行位移
        # 把它修正到 ±几度，修正量同时用来报"摆位误差"。
        self.protocol_psi = math.radians(float(node.declare_parameter(
            'startup_heading_deg', 90.0).value))
        self.initial_psi = float(node.declare_parameter(
            'initial_psi', math.pi / 2.0).value)
        # 自动标定 odom→ENU 的帧旋转（现场标定那一步的在线版）。
        # initial_psi 是"开机那一刻车头朝哪"，没有磁力计就只能手标；而增量观测
        # 对帧旋转极敏感（走 10 m，10° 错 = 1.7 m 假位移），所以默认开。
        # 只有增量观测才需要它（绝对观测被 5 s 一次的钉死掩盖了帧旋转误差）
        self.psi_auto = (bool(node.declare_parameter(
            'gnss_psi_auto', True).value)
            and self.gnss_obs_mode == 'delta')
        self.psi_auto_min_dist = float(node.declare_parameter(
            'gnss_psi_auto_min_dist', 2.0).value)
        self.psi_auto_min_gnss = float(node.declare_parameter(
            'gnss_psi_auto_min_gnss', 1.0).value)
        self.psi_auto_min_ratio = float(node.declare_parameter(
            'gnss_psi_auto_min_ratio', 0.4).value)
        self.psi_auto_min_samples = int(node.declare_parameter(
            'gnss_psi_auto_min_samples', 3).value)
        self.psi_auto_max_turn_deg = float(node.declare_parameter(
            'gnss_psi_auto_max_turn_deg', 30.0).value)
        self.psi_auto_timeout = float(node.declare_parameter(
            'gnss_psi_auto_timeout', 120.0).value)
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
            delta_sigma=self.gnss_delta_sigma,
            max_lio_step=0.50,
            max_lio_dpsi=0.60,
        ))
        _dev = wrap_angle(self.initial_psi - self.protocol_psi)
        if abs(math.degrees(_dev)) > 5.0:
            node.get_logger().warning(
                f'V15 启动朝向：initial_psi={math.degrees(self.initial_psi):+.1f}° '
                f'与协议（startup_heading_deg={math.degrees(self.protocol_psi):+.1f}°，'
                f'车头朝正北）差 {math.degrees(_dev):+.1f}° → '
                f'启动瞬间的 ENU 系是歪的；直行标定会修正，但目标最好等标定完再下发')
        else:
            node.get_logger().info(
                f'V15 启动朝向：按协议车头朝正北，initial_psi='
                f'{math.degrees(self.initial_psi):+.1f}°（ENU 的 x=东、y=北）')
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
        # 增量观测的锚点 (stamp_cen, g_e, g_n, x_e, x_n)：
        #   g_* = 锚点窗口的 GNSS 均值  x_* = 滤波器在那一刻对位置的估计
        # 每次修正通过后锚点前移一格，于是每一步只比「这 20 s 的位移」。
        self.delta_anchor = None
        self._goal_pub = None
        self.psi_auto_done = not self.psi_auto
        self.psi_auto_ref = None        # (stamp, x_odom, y_odom, yaw_odom, e, n)
        self.psi_auto_est = []          # 各样本的 psi 估计
        self.gnss_abs_resid = float('nan')
        self.gnss_delta_updates = 0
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
            'gnss_jumps': self.gnss_filter.jumps,
            'gnss_ready': self.enu_ready,
            'gnss_d2': self.last_d2,
            'gnss_window_n': self.gnss_window_n,
            'gnss_window_s': self.gnss_window_s,
            'gnss_update_hz': self.gnss_update_hz,
            'gnss_mode': self.gnss_obs_mode,
            'gnss_abs_resid': self.gnss_abs_resid,
            'gnss_delta_sigma': self.gnss_delta_sigma,
            'gnss_abs_gain': self.gnss_abs_gain,
            'gnss_anchor_age': (float('nan')
                                if (self.delta_anchor is None
                                    or self.last_enu_stamp is None)
                                else float(self.last_enu_stamp -
                                           self.delta_anchor[0])),
            'odom_scale': (self.ekf.odom_scale if self.enu_ready
                           else float('nan')),
            'odom_scale_sigma': (self.ekf.scale_sigma if self.enu_ready
                                 else float('nan')),
            'gnss_psi_deg': (math.degrees(self.ekf.psi)
                             if self.enu_ready else float('nan')),
            'gnss_pos_sigma': (self.ekf.pos_sigma
                               if self.enu_ready else float('nan')),
            'gnss_pos_sigma_abs': (self.ekf.pos_sigma_abs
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
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = now
        # ---- 原始 fix：跳变太大直接丢弃；合理数据先平滑再进窗口 --------
        smoothed, why = self.gnss_filter.update(stamp, e, n)
        if smoothed is None:
            self.gnss_seen += 1
            self.node.get_logger().warning(
                f'V15 GNSS 跳变拒收：({e:+.2f},{n:+.2f}) 距上一条已接受 fix '
                f'超 {self.gnss_filter.max_step:g}m（连拒 {self.gnss_filter.streak} 次）',
                throttle_duration_sec=2.0)
            return
        if why == 'reseed':
            self.node.get_logger().warning(
                f'V15 GNSS 连续被拒 {self.gnss_filter.max_streak} 条 → '
                f'以最新 fix ({e:+.2f},{n:+.2f}) 重设基准（换场地/被搬动？）')
            self.delta_anchor = None        # 增量锚点作废，下一格重新起
        e, n = float(smoothed[0]), float(smoothed[1])
        cov = msg.position_covariance
        cov_xx = float(cov[0]) if len(cov) > 0 else 0.0
        cov_yy = float(cov[4]) if len(cov) > 4 else 0.0
        sigma = self.ekf.gnss_sigma(cov_xx, cov_yy)
        self.gnss_latest = (stamp, float(e), float(n), float(sigma))
        self.gnss_hist.append(self.gnss_latest)
        self.gnss_seen += 1
        if self.gnss_seen % 100 == 0:
            self.node.get_logger().info(
                f'V15 GNSS fixes={self.gnss_seen} '
                f'latest=({e:+.2f},{n:+.2f}) sigma={sigma:.2f}m '
                f'jumps={self.gnss_filter.jumps}')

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
        cen, e, n, sigma, nfix = g
        self.ekf.initialize(e, n, self.initial_psi)
        # 绝对位置的共模偏置 ≈ 初始化那次窗口均值的噪声；增量观测修不了它，
        # 但 status 里的 pos_sigma_abs 要如实把它算进去。
        self.ekf.set_abs_var(float(sigma) ** 2)
        if self.gnss_obs_mode == 'delta':
            # 增量模式下位置状态是"相对锚点"的，相对方差应回到窗口均值的噪声
            # 量级（否则 P=25 m²，前几次更新的卡方门形同虚设）。
            self.ekf.reset_anchor_cov(float(sigma) ** 2)
        self.enu_ready = True
        self.last_enu_pose = np.asarray(pose_odom, dtype=float).copy()
        self.last_enu_stamp = float(stamp)
        self.pos_slew = None
        self._slew_stamp = None
        self.enu_pred.clear()
        self.enu_pred.append((float(stamp), float(e), float(n)))
        # 增量观测的锚点从这里起步：GNSS 均值 + 滤波器此刻的位置估计（就是它）
        self.delta_anchor = (float(cen), float(e), float(n),
                             float(e), float(n))
        # psi 自动标定的起点：此刻的 odom 位姿 + GNSS 绝对位置
        self.psi_auto_ref = (float(stamp), float(pose_odom[0]),
                             float(pose_odom[1]), float(pose_odom[3]),
                             float(e), float(n))
        self.psi_auto_est = []
        self.psi_auto_done = not self.psi_auto
        self.node.get_logger().info(
            f'V15 ENU initialised: E={e:.2f} N={n:.2f} '
            f'psi={math.degrees(self.initial_psi):+.1f}deg'
            f'（启动协议：车头朝正北 ⇒ +90°）'
            f'({nfix} fixes / {self.gnss_window_s:g}s window, '
            f'mode={self.gnss_obs_mode} '
            f'{self.gnss_update_hz:g}Hz, sigma={sigma:.2f}m)')
        return True

    def _update_enu(self, pose_odom: np.ndarray, stamp: float):
        """Predict with odom increments, correct at ``gnss_update_hz``.

        修正频率默认 0.05 Hz（每 20 s），观测形态见 ``gnss_obs_mode``：
        ``delta`` = 只观测这 20 s 的**位移**（默认，抗 GNSS 共模偏置），
        ``abs``   = 观测绝对位置（旧行为，留作对照）。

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
            # 位置修正限速：重锚/重标定排进来的修正按 gnss_slew_mps 一帧走一点，
            # 不许一帧跳完（也就不会把图和位姿一下子错开）。
            self._slew_tick(stamp)
            self.enu_pred.append((float(stamp), float(self.ekf.x[0]),
                                  float(self.ekf.x[1])))

        # 低频 GNSS 修正（默认 0.05 Hz = 每 20 s）：观测值取最近 gnss_window_s
        # 的窗口均值，形态由 gnss_obs_mode 决定（delta = 只看位移）。
        # 限速修正还没走完的这一轮跳过更新（避免"新息对着半路的位置"算）。
        due = (self.gnss_correct and self.pos_slew is None
               and (self.last_gnss_update < 0.0
                    or float(stamp) - self.last_gnss_update
                    >= 1.0 / max(0.05, self.gnss_update_hz)))
        if due:
            g = self._filtered_gnss(stamp)
            if g is not None:
                self.last_gnss_update = float(stamp)
                if self.gnss_obs_mode == 'delta':
                    self._gnss_delta_update(stamp, g)
                else:
                    self._gnss_abs_update(stamp, g)

        psi, tx, ty = self.ekf.transform_map_pose(
            float(pose_odom[0]), float(pose_odom[1]), float(pose_odom[3]))
        c, s = math.cos(psi), math.sin(psi)
        e = c * float(pose_odom[0]) - s * float(pose_odom[1]) + tx
        n = s * float(pose_odom[0]) + c * float(pose_odom[1]) + ty
        yaw = wrap_angle(float(pose_odom[3]) + psi)
        pose_enu = np.array([e, n, float(pose_odom[2]), yaw], dtype=float)
        return pose_enu, psi, tx, ty

    # ------------------------------------------------- 位置修正的限速（重锚）
    def _slew_to(self, e: float, n: float) -> None:
        """把位置状态往 ``(e, n)`` 收 —— 但按 ``gnss_slew_mps`` 限速摊到后续帧。

        ``gnss_slew_mps <= 0`` 时退回旧行为：``ekf.reanchor(e, n)`` 一帧跳完。
        命中这里的两个调用点（psi 自动标定完成、连拒 3 次重锚）在实测里出现过
        单帧 3.5 m 的跳变（12-10 bag2 t=48.5 s）。
        """
        de = float(e) - float(self.ekf.x[0])
        dn = float(n) - float(self.ekf.x[1])
        if self.gnss_slew_mps <= 0.0:
            self.ekf.reanchor(float(e), float(n))
            self.pos_slew = None
            self._slew_stamp = None
            return
        self.pos_slew = np.array([de, dn], dtype=float)
        self._slew_stamp = None
        self.ekf.reject_streak = 0

    def _slew_tick(self, stamp: float) -> None:
        """每帧把 ``pos_slew`` 消掉 ``gnss_slew_mps * dt``。"""
        if self.pos_slew is None:
            return
        nrm = float(np.hypot(self.pos_slew[0], self.pos_slew[1]))
        if nrm <= 1e-6:
            self.pos_slew = None
            return
        dt = (0.0 if self._slew_stamp is None
              else float(stamp) - float(self._slew_stamp))
        self._slew_stamp = float(stamp)
        if dt <= 0.0 or dt > 1.0:
            dt = 0.1                       # 首帧/断流：按一帧的步长走
        step = self.gnss_slew_mps * dt
        k = 1.0 if nrm <= step else step / nrm
        de, dn = float(self.pos_slew[0] * k), float(self.pos_slew[1] * k)
        self.ekf.set_position(float(self.ekf.x[0]) + de,
                              float(self.ekf.x[1]) + dn)
        self.pos_slew = self.pos_slew - np.array([de, dn], dtype=float)
        if float(np.hypot(self.pos_slew[0], self.pos_slew[1])) < 1e-3:
            self.pos_slew = None

    def _gnss_abs_update(self, stamp: float, g) -> None:
        """绝对位置观测（旧行为）：新息对着窗口质心时刻的预测位置算。"""
        cen, e, n, sigma, nfix = g
        pred = self._pred_at(cen)
        ref_e = pred[0] if pred else None
        ref_n = pred[1] if pred else None
        d2, ok = self.ekf.update_gnss(
            e, n, sigma,
            allow_yaw=self.gnss_update_psi,
            ref_e=ref_e, ref_n=ref_n)
        self.last_d2 = d2
        self.gnss_abs_resid = math.hypot(
            e - (ref_e if ref_e is not None else self.ekf.x[0]),
            n - (ref_n if ref_n is not None else self.ekf.x[1]))
        if ok:
            self.gnss_accepts += 1
            self.node.get_logger().info(
                f'V15 GNSS 绝对修正 #{self.gnss_accepts}: '
                f'E={e:+.2f} N={n:+.2f} ({nfix} fix, {self.gnss_window_s:g}s 均值) '
                f'sigma={sigma:.2f}m d2={d2:.1f} '
                f'sig_pos={self.ekf.pos_sigma:.2f}m',
                throttle_duration_sec=1.0)
        else:
            self._gnss_on_reject(stamp, e, n, d2, sigma)

    def _gnss_delta_update(self, stamp: float, g) -> None:
        """增量（位移）观测：只问「这 20 s 走了多少」。

        GNSS 绝对解里那个几十秒不变的共模偏置在 ``dz`` 的差分里相消，所以
        它不会被搬进位姿；换来的是位姿跟着**位移**走 —— 长程导航要的正是这个：
        里程计的尺度/打滑误差被每一次 20 s 的位移观测截掉，而 GNSS 自己的
        绝对漂移不进轨迹。
        """
        cen, e, n, sigma, nfix = g
        pred = self._pred_at(cen)
        if pred is None:
            pred = (float(self.ekf.x[0]), float(self.ekf.x[1]))
        if self.delta_anchor is None:
            self.delta_anchor = (float(cen), float(e), float(n),
                                 float(pred[0]), float(pred[1]))
            self.ekf.reset_anchor_cov(float(self.gnss_delta_sigma) ** 2)
            self.node.get_logger().info(
                f'V15 GNSS 增量锚点: E={e:+.2f} N={n:+.2f} '
                f'({nfix} fix)，下一格 '
                f'{1.0 / max(0.05, self.gnss_update_hz):.0f}s 后再修')
            return
        if not self.psi_auto_done and not self._try_psi_auto(stamp, cen, e, n):
            return
        a_t, a_ge, a_gn, a_pe, a_pn = self.delta_anchor
        span = float(cen) - float(a_t)
        if span <= 0.05:                       # 锚点没往前走，别拿零长基线去修
            return
        dz_e, dz_n = e - a_ge, n - a_gn
        dp_e, dp_n = pred[0] - a_pe, pred[1] - a_pn
        before = self.ekf.x[:2].copy()
        d2, ok = self.ekf.update_gnss_delta(
            dz_e, dz_n, self.gnss_delta_sigma,
            a_pe, a_pn, pred[0], pred[1],
            allow_yaw=self.gnss_update_psi)
        self.last_d2 = d2
        self.gnss_delta_updates += 1
        # 绝对残差只是诊断：增量模式**不修**它，用来回答"这次 GNSS 偏了多少"。
        self.gnss_abs_resid = math.hypot(e - pred[0], n - pred[1])
        if ok:
            self.gnss_accepts += 1
            if self.gnss_abs_gain > 0.0:
                # 把绝对残差的一小部分渗进位置（一阶互补），用来慢慢消掉
                # 锚点继承的常数偏置；0 = 纯增量。
                self.ekf.shift_position(self.gnss_abs_gain * (e - pred[0]),
                                        self.gnss_abs_gain * (n - pred[1]))
            shift = self.ekf.x[:2] - before
            self.delta_anchor = (float(cen), float(e), float(n),
                                 float(pred[0] + shift[0]),
                                 float(pred[1] + shift[1]))
            self.node.get_logger().info(
                f'V15 GNSS 增量修正 #{self.gnss_accepts}: '
                f'位移 Δ=({dz_e:+.2f},{dz_n:+.2f})m / {span:.0f}s，'
                f'里程计预测 Δ=({dp_e:+.2f},{dp_n:+.2f})m，'
                f'残差 {math.hypot(dz_e - dp_e, dz_n - dp_n):.2f}m '
                f'(d2={d2:.1f}, {nfix} fix) → 位姿挪 '
                f'{math.hypot(shift[0], shift[1]) * 100:.0f}cm，'
                f'相对 σ={self.ekf.pos_sigma:.2f}m '
                f'绝对 σ={self.ekf.pos_sigma_abs:.2f}m',
                throttle_duration_sec=1.0)
        else:
            self._gnss_on_reject(stamp, e, n, d2, sigma)

    def _gnss_on_reject(self, stamp: float, e: float, n: float,
                        d2: float, sigma: float) -> None:
        """被拒的处理：先放大位置方差，连续被拒才以绝对解重锚。

        被拒 ≠ GNSS 错，多半是滤波器过度自信（或这一格真的走了很多路而过程
        噪声给小了）。放大 P 之后下一次的卡方门就宽了。
        """
        self.gnss_outliers += 1
        self.ekf.inflate_position(self.gnss_inflate)
        self.node.get_logger().warning(
            f'V15 GNSS 被拒: d2={d2:.1f} sigma={sigma:.2f}m '
            f'streak={self.ekf.reject_streak} '
            f'（已放大位置方差 ×{self.gnss_inflate:g}）')
        if (self.gnss_reanchor_streak > 0
                and self.ekf.reject_streak >= self.gnss_reanchor_streak):
            # 连续拒满 N 次：以**最新** fix 为准重锚（窗口均值滞后 2.5 s，
            # 重锚要的是"现在在哪"）。
            rt, re, rn = float(stamp), float(e), float(n)
            if (self.gnss_latest is not None
                    and abs(float(stamp) - self.gnss_latest[0])
                    <= max(0.05, self.gnss_max_age)):
                rt, re, rn = (float(self.gnss_latest[0]),
                              float(self.gnss_latest[1]),
                              float(self.gnss_latest[2]))
            self._slew_to(re, rn)
            self.ekf.set_abs_var(float(self.gnss_min_sigma) ** 2)
            if self.gnss_obs_mode == 'delta':
                self.ekf.reset_anchor_cov(float(self.gnss_min_sigma) ** 2)
            # 重锚 = 以绝对解为准，增量锚点也跟着重置（否则下一格会把这次
            # 跳变当成"里程计漂了"，瞬间再把它修回去）。限速走完之后滤波器
            # 正好落在 (re, rn)，所以锚点里的"预测位置"就用目标值。
            self.delta_anchor = (rt, re, rn, float(re), float(rn))
            self.last_reanchor = int(stamp * 1000)
            self.node.get_logger().warning(
                f'V15 GNSS 连续被拒 {self.gnss_reanchor_streak} 次 → '
                f'重锚到 E={re:+.2f} N={rn:+.2f}（增量锚点同时重置；'
                f'否则位姿会一直按航位推算漂下去）')

    def _try_psi_auto(self, stamp: float, cen: float,
                      e: float, n: float) -> bool:
        """用一段足够长、足够直的位移把 odom→ENU 的帧旋转量出来。

        返回 True = "可以去修位置了"（标定完成，或本来就不需要标定）。

        为什么要它：``initial_psi`` 是"开机那一刻车头朝哪个方位"，没有磁力计
        就只能人工标定；而增量观测对帧旋转极敏感——走 10 m，10° 的错就是
        1.7 m 的假位移，会被整块吃进位置。所以用头几段直线把它量出来。

        做法：维护一个**标定游标**（不是位置锚点）。每格比较「游标以来的
        odom 位移」和「同一段的 GNSS 位移」，基线 ≥ ``gnss_psi_auto_min_dist``
        且这期间转过 ≤ ``gnss_psi_auto_max_turn_deg`` 就出一个样本，游标前移；
        攒够 ``gnss_psi_auto_min_samples`` 个取中值。拐得太狠就丢弃这次基线
        （方向不可比），基线拉得太长也重开。

        标定完成时要**重锚位置**：之前的 E,N 是用错的旋转积出来的，只能丢掉。
        """
        ref = self.psi_auto_ref
        if ref is None or self.last_enu_pose is None:
            return True
        _st, x0, y0, yaw0, e0, n0 = ref
        cur = self.last_enu_pose
        d_o = (float(cur[0]) - x0, float(cur[1]) - y0)
        d_g = (float(e) - e0, float(n) - n0)
        n_o, n_g = math.hypot(*d_o), math.hypot(*d_g)
        dyaw = abs(wrap_angle(float(cur[3]) - yaw0))

        ok_base = (n_o >= self.psi_auto_min_dist
                   and dyaw <= math.radians(self.psi_auto_max_turn_deg)
                   and n_g >= self.psi_auto_min_gnss
                   and n_g >= self.psi_auto_min_ratio * n_o)
        if ok_base:
            est = estimate_frame_psi(d_o, d_g, min_dist=self.psi_auto_min_dist)
            if est is not None:
                self.psi_auto_est.append(est)
                self.psi_auto_ref = (float(stamp), float(cur[0]), float(cur[1]),
                                     float(cur[3]), float(e), float(n))
        elif (n_o > 3.0 * self.psi_auto_min_dist
              or dyaw > math.radians(60.0)):
            # 这一段不直/不走，基线作废，从当前位置重新开始
            self.psi_auto_ref = (float(stamp), float(cur[0]), float(cur[1]),
                                 float(cur[3]), float(e), float(n))

        if (len(self.psi_auto_est) < self.psi_auto_min_samples
                and not (self.psi_auto_est and n_o >= 3.0 * self.psi_auto_min_dist)):
            age = float(stamp) - float(_st)
            if age > self.psi_auto_timeout:
                self.psi_auto_done = True
                # 帧旋转不可信时增量观测会把"旋转误差"当"位移误差"整块吃进去，
                # 比绝对观测更脆 —— 所以这时**自动退回绝对位置观测**：宁可吃
                # GNSS 的偏置，也不要拿错的旋转去改位姿。
                old = self.gnss_obs_mode
                self.gnss_obs_mode = 'abs'
                self.node.get_logger().warning(
                    f'V15 GNSS：{age:.0f}s 内没攒到 '
                    f'{self.psi_auto_min_samples} 段直线位移（每段 ≥'
                    f'{self.psi_auto_min_dist:g}m 且 GNSS 位移 ≥'
                    f'{self.psi_auto_min_gnss:g}m），帧旋转不可信 → '
                    f'观测形态 {old} → abs（只吃位置，不吃位移）。'
                    f'下一趟先直行 15-20 m 让它标定，或手动设 initial_psi '
                    f'（= GNSS 航迹角 − odom yaw）')
                return True
            self.node.get_logger().info(
                f'V15 GNSS 增量：正在标定 odom→ENU 帧旋转 '
                f'（样本 {len(self.psi_auto_est)}/{self.psi_auto_min_samples}，'
                f'当前基线 {n_o:.1f}m/{self.psi_auto_min_dist:g}m，'
                f'已转 {math.degrees(dyaw):.0f}°）',
                throttle_duration_sec=20.0)
            return False

        psi_new = float(np.median(self.psi_auto_est))
        old_psi = float(self.initial_psi)
        self.initial_psi = psi_new
        self.ekf.set_psi(psi_new, var=math.radians(5.0) ** 2)
        # 位置重锚改限速（实测这一下会单帧跳 3.5 m）：排队，按 gnss_slew_mps
        # 摊到后面几帧里，走完时滤波器正好落在 (e, n)。
        self._slew_to(float(e), float(n))
        self.ekf.set_abs_var(float(self.gnss_min_sigma) ** 2)
        self.ekf.reset_anchor_cov(float(self.gnss_delta_sigma) ** 2)
        self.delta_anchor = (float(cen), float(e), float(n),
                             float(e), float(n))
        self.psi_auto_ref = (float(stamp), float(cur[0]), float(cur[1]),
                             float(cur[3]), float(e), float(n))
        self.psi_auto_done = True
        dpsi = wrap_angle(psi_new - old_psi)
        dev = wrap_angle(psi_new - self.protocol_psi)
        self.node.get_logger().info(
            f'V15 GNSS 增量：自动标定 odom→ENU 帧旋转 psi='
            f'{math.degrees(psi_new):+.1f}°（{len(self.psi_auto_est)} 个样本，'
            f'原 initial_psi={math.degrees(old_psi):+.1f}°）→ '
            f'位置重锚到 E={e:+.2f} N={n:+.2f}；'
            f'相对启动协议（车头朝正北 = +90°）偏 {math.degrees(dev):+.1f}°'
            f'{"（摆位误差）" if abs(math.degrees(dev)) > 5.0 else ""}')
        # 帧转了 dpsi：板子手里的目标必须**重新表示**，否则它在世界里跟着转
        self._reregister_goal(dpsi, float(e), float(n))
        return True

    def _reregister_goal(self, dpsi: float, pivot_e: float,
                         pivot_n: float) -> None:
        """帧旋转改了 dpsi → 把节点手里的目标绕车当前位置转回来（世界位置不变）。

        节点里的 ``goal_x/goal_y`` 是 **ENU 坐标**；ENU 系绕"车当前位置"转了
        dpsi 之后，同一个世界点在新 ENU 里就是 R(dpsi)(g - E) + E。不转的话，
        目标会跟着地图一起转走 —— 直行标定 5° 的修正，在 20 m 外就是 1.7 m
        的偏差。转完再把 /goal_pose 重发一次，让适配层/PC 的回显也跟着对上。
        """
        if abs(float(dpsi)) < 1e-4:
            return
        gx0 = getattr(self.node, 'goal_x', None)
        gy0 = getattr(self.node, 'goal_y', None)
        if gx0 is None or gy0 is None:
            return
        gx1, gy1 = rotate_goal_xy(float(gx0), float(gy0), pivot_e, pivot_n, dpsi)
        try:
            self.node.goal_x, self.node.goal_y = gx1, gy1
        except Exception:                       # noqa: BLE001 - 只读属性就算了
            return
        moved = math.hypot(gx1 - float(gx0), gy1 - float(gy0))
        hint = ''
        if abs(math.degrees(dpsi)) > 30.0:
            hint = '；偏差这么大，多半是摆车时车头没对准正北（协议要求朝正北）'
        self.node.get_logger().warning(
            f'V15 目标重新配准：帧旋转 Δ={math.degrees(dpsi):+.1f}° → '
            f'目标 ({float(gx0):+.2f},{float(gy0):+.2f}) → ({gx1:+.2f},{gy1:+.2f}) m '
            f'（绕车当前位置转，世界位置不变；ENU 里挪了 {moved:.2f} m）{hint}')
        self._publish_goal(gx1, gy1)

    def _publish_goal(self, gx: float, gy: float) -> None:
        """把重配准后的目标重发一次，让 pc_telemetry / PC 的回显同步。"""
        try:
            if self._goal_pub is None:
                from geometry_msgs.msg import PoseStamped
                self._goal_pub = self.node.create_publisher(
                    PoseStamped, '/goal_pose', 10)
            from geometry_msgs.msg import PoseStamped
            msg = PoseStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.header.frame_id = self.frame
            msg.pose.position.x = float(gx)
            msg.pose.position.y = float(gy)
            msg.pose.orientation.w = 1.0
            self._goal_pub.publish(msg)
        except Exception as exc:                # noqa: BLE001 - 回显失败不影响导航
            self.node.get_logger().debug(f'重发 /goal_pose 失败：{exc}')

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
                             + self.yaw_imu_offset
                             + self.yaw_est.yaw_corr)
        else:
            # 驱动不发姿态（板上实际的恒等四元数）→ 回退到 /odom 的朝向，
            # 但**必须带上 yaw_corr**：这条分支在 `|stamp - yaw_est.stamp|`
            # 超过 0.5 s（回调被饿死/点云跳帧）时会走到，以前这里丢掉
            # yaw_corr，实测让地图航向在「body」和「body+yaw_corr」之间
            # 来回跳 36–112°（12-10 bag2，EKF 因此拒收 163 次）。
            yaw = wrap_angle(_quat_yaw(pose_msg.orientation.x,
                                       pose_msg.orientation.y,
                                       pose_msg.orientation.z,
                                       pose_msg.orientation.w)
                             + self.yaw_est.yaw_corr)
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
