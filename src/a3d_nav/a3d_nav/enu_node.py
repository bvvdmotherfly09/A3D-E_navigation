#!/usr/bin/env python3
"""ENU bridge: global ENU pose from FAST-LIO increments + gated GNSS.

This node is the B2 layer of the navigation stack:

    /lio/odometry (or TF map->base_link)  ->  LIO frame increments
    /gnss/fix                             ->  gated absolute position
                                              |
                                              v
                         3-state EKF (E, N, psi_map_enu)
                                              |
              +-------------------------------+------------------+
              |                               |                  |
        TF enu -> map                  /odom_enu          /enu/local_map
        (A3D plans in ENU)             (global pose)      (15 m map in ENU)

A3D/A3D-E are configured with ``map_frame:=enu`` and
``local_map_topic:=/enu/local_map`` so the planner, the goal and the escape
layer all live in one global frame.  FAST-LIO keeps owning ``map`` and its
15 m local map; this node only re-expresses the pose and the map in ENU.

GNSS handling is deliberately conservative:

* ``NavSatFix.status`` / covariance / age validity;
* 2D chi-square innovation gate before the EKF update;
* a rejected offset must persist for ``reanchor_time`` and the robot must have
  moved ``reanchor_dist`` before it is accepted as a new anchor;
* the EKF is updated at ``gnss_update_hz`` (default 1 Hz), not at the raw
  10 Hz fix rate.

The node does not use ``/odom_true`` and does not build a global map.
"""
from __future__ import annotations

import csv
import json
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from rclpy.time import Time
from sensor_msgs.msg import NavSatFix, PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from .enu_kf import EnuEkf, EnuEkfParams, zupt_increment
from .gnss_align import AlignerParams, GnssAligner, wrap_angle


def _yaw_from_quat(x: float, y: float, z: float, w: float) -> float:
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


def _make_xyz_cloud(pts: np.ndarray, frame_id: str,
                    stamp) -> PointCloud2:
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


class EnuBridge(Node):
    def __init__(self) -> None:
        super().__init__('enu_bridge')

        # ---- frames / topics ------------------------------------------------
        self.lio_map_frame = str(
            self.declare_parameter('lio_map_frame', 'map').value)
        self.enu_frame = str(self.declare_parameter('enu_frame', 'enu').value)
        self.base_frame = str(
            self.declare_parameter('base_frame', 'base_link').value)
        self.gnss_topic = str(
            self.declare_parameter('gnss_topic', '/gnss/fix').value)
        self.lio_map_topic = str(
            self.declare_parameter('lio_local_map_topic', '/lio/local_map').value)
        self.enu_map_topic = str(
            self.declare_parameter('enu_local_map_topic', '/enu/local_map').value)
        self.odom_topic = str(
            self.declare_parameter('odom_topic', '/odom_enu').value)

        # ---- rates ----------------------------------------------------------
        self.rate_hz = float(self.declare_parameter('rate_hz', 10.0).value)
        self.map_rate_hz = float(
            self.declare_parameter('map_rate_hz', 5.0).value)
        self.gnss_update_hz = float(
            self.declare_parameter('gnss_update_hz', 1.0).value)

        # --- ZUPT / rotation-only guard -----------------------------------
        # FAST-LIO x/y is weakly observable while the tracks only turn in
        # place.  During A3D-E's escape the robot turns for tens of seconds;
        # without this guard the ENU EKF integrates metres of false
        # translation.  The yaw increment is kept (observable).
        self.cmd_topic = str(self.declare_parameter(
            'cmd_topic', '/a3d/motion_setpoint').value)
        self.zupt_enable = bool(self.declare_parameter(
            'zupt_enable', True).value)
        self.zupt_v_eps = float(self.declare_parameter(
            'zupt_v_eps', 0.03).value)
        self.zupt_w_eps = float(self.declare_parameter(
            'zupt_w_eps', 0.10).value)
        self.cmd_timeout = float(self.declare_parameter(
            'cmd_timeout', 0.5).value)

        # ---- GNSS reference ------------------------------------------------
        self.ref_mode = str(
            self.declare_parameter('gnss_ref_mode', 'first').value).lower()
        self.ref_lat = float(self.declare_parameter('gnss_ref_lat', 0.0).value)
        self.ref_lon = float(self.declare_parameter('gnss_ref_lon', 0.0).value)
        self.gnss_max_age = float(
            self.declare_parameter('gnss_max_age', 0.5).value)
        self.gnss_sigma_fallback = float(
            self.declare_parameter('gnss_sigma', 5.0).value)
        # Low-frequency GNSS correction with a 5 m-class receiver: a single
        # 1 Hz fix is too noisy, so the 1 Hz update uses the median of the
        # last ~1 s of 10 Hz fixes.  The median of N gaussian fixes has
        # sigma ~1.25*sigma/sqrt(N) (about 1.6 m for sigma=5, N=10).
        self.gnss_window = int(self.declare_parameter(
            'gnss_window', 10).value)
        self.gnss_min_fixes = int(self.declare_parameter(
            'gnss_min_fixes', 5).value)

        # ---- EKF / alignment ----------------------------------------------
        self.initial_psi = float(
            self.declare_parameter('initial_psi', 0.0).value)
        self.auto_align = bool(
            self.declare_parameter('auto_align', True).value)
        # GNSS position alone only weakly observes the map->ENU yaw.  Keep it
        # fixed by default; enable only for experiments with enough excitation.
        self.update_psi = bool(
            self.declare_parameter('update_psi', False).value)
        self.auto_align_min_dist = float(
            self.declare_parameter('auto_align_min_dist', 5.0).value)
        self.auto_align_min_pairs = int(
            self.declare_parameter('auto_align_min_pairs', 10).value)
        self.auto_align_max_rms = float(
            self.declare_parameter('auto_align_max_rms', 0.6).value)
        self.reanchor_time = float(
            self.declare_parameter('reanchor_time', 10.0).value)
        self.reanchor_dist = float(
            self.declare_parameter('reanchor_dist', 2.0).value)
        # --- LIO speed sanity gate ---------------------------------------
        # The chassis v_max is 0.28 m/s.  A frame-to-frame LIO translation
        # implying >max_lio_speed is not physical: on the smooth south slope
        # FAST-LIO drifts at ~1.5 m/s with 0.15 m frames, which is below the
        # old 0.5 m/frame gate but far above the real speed.  Reject that
        # translation (keep yaw), mark health DEGRADED and let GNSS re-anchor
        # sooner.
        self.max_lio_speed = float(
            self.declare_parameter('max_lio_speed', 0.6).value)
        self.degraded_reanchor_time = float(
            self.declare_parameter('degraded_reanchor_time', 2.0).value)
        self.degraded_reanchor_rejects = int(
            self.declare_parameter('degraded_reanchor_rejects', 3).value)
        self.publish_map = bool(
            self.declare_parameter('publish_enu_map', True).value)
        self.log_csv = os.path.expanduser(
            str(self.declare_parameter('log_csv', '').value))

        self.initial_yaw_sigma_deg = float(
            self.declare_parameter('initial_yaw_sigma_deg', 10.0).value)
        self.ekf = EnuEkf(EnuEkfParams(
            sigma_trans=float(self.declare_parameter(
                'sigma_trans', 0.02).value),
            sigma_trans_rel=float(self.declare_parameter(
                'sigma_trans_rel', 0.01).value),
            sigma_yaw_deg=float(self.declare_parameter(
                'sigma_yaw_deg', 0.20).value),
            sigma_gnss=self.gnss_sigma_fallback,
            gate_chi2=float(self.declare_parameter(
                'gnss_gate_chi2', 9.21).value),
            max_lio_step=float(self.declare_parameter(
                'max_lio_step', 0.50).value),
            max_lio_dpsi=float(self.declare_parameter(
                'max_lio_dpsi', 0.60).value),
            init_yaw_var=math.radians(self.initial_yaw_sigma_deg) ** 2,
        ))
        self.aligner = GnssAligner(AlignerParams(
            window_s=float(self.declare_parameter(
                'align_window_s', 60.0).value),
            min_pairs=max(3, self.auto_align_min_pairs),
            min_dist=max(1.0, self.auto_align_min_dist),
            max_rms=max(0.1, self.auto_align_max_rms),
        ))

        # ---- state ----------------------------------------------------------
        self.ref_set = False
        self.ref_origin = (0.0, 0.0)
        self.gnss_latest = None       # (stamp, e, n, sigma, cov_xx, cov_yy)
        self.gnss_hist = deque(maxlen=max(1, self.gnss_window))
        self.gnss_seen = 0
        self.last_gnss_stamp = -1.0
        self.last_gnss_update = -1.0
        self.last_accept_time = -1.0
        self.last_accept_pose = None
        self.last_d2 = float('nan')
        self.reanchor_until = -1.0
        self.gnss_outliers = 0
        self.gnss_accepts = 0

        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_wall = 0.0
        self.zupt_active = False
        self.zupt_frames = 0
        self.lio_speed_rejects = 0
        self.lio_speed_reject_stamp = -1.0
        self.speed_reject_active = False
        self.last_lio = None          # (x, y, z, yaw, stamp)
        self.t_map = None             # (psi, tx, ty)
        self.align_done = False
        self.init_done = False
        self.last_map_stamp = -1.0
        self.map_msg = None
        self.map_wall = 0.0
        self.last_odom = None         # (e, n, yaw, time)
        self.v_enu = np.zeros(2)
        self.wz_filt = 0.0
        self.turn_hist = deque()
        self.health = 'INIT'
        self.last_align_pub = -1.0

        sensor_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST)
        self.create_subscription(PointCloud2, self.lio_map_topic,
                                 self.on_map, sensor_qos)
        self.create_subscription(NavSatFix, self.gnss_topic, self.on_gnss, 20)
        self.create_subscription(Twist, self.cmd_topic, self.on_cmd, 10)
        self.create_subscription(Bool, '/lio/reset', self.on_lio_reset, 10)

        self.odom_pub = self.create_publisher(Odometry, self.odom_topic, 10)
        self.align_pub = self.create_publisher(String, '/gnss/align', 10)
        self.map_pub = self.create_publisher(PointCloud2, self.enu_map_topic,
                                             sensor_qos)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)

        self.create_timer(1.0 / max(1.0, self.rate_hz), self._step)
        self.create_timer(1.0 / max(1.0, self.map_rate_hz), self._publish_map)

        self.csv_file = None
        self.csv_writer = None
        if self.log_csv:
            os.makedirs(os.path.dirname(os.path.abspath(self.log_csv)),
                        exist_ok=True)
            self.csv_file = open(self.log_csv, 'w', newline='', buffering=1)
            self.csv_writer = csv.writer(self.csv_file)
            self.csv_writer.writerow([
                't', 'e', 'n', 'yaw_enu', 'psi_map_enu', 'tx', 'ty',
                'gnss_e', 'gnss_n', 'gnss_sigma', 'd2', 'accepted',
                'reject_streak', 'health', 'lio_x', 'lio_y', 'lio_yaw'])

        self.get_logger().info(
            f'ENU bridge: {self.lio_map_frame}->{self.enu_frame} '
            f'rate={self.rate_hz:.1f}Hz gnss={self.gnss_topic} '
            f'gnss_update={self.gnss_update_hz:.2f}Hz '
            f'ref={self.ref_mode} initial_psi={math.degrees(self.initial_psi):+.1f}deg')

    # ------------------------------------------------------------------ inputs
    def on_map(self, msg: PointCloud2) -> None:
        self.map_msg = msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.last_map_stamp = stamp
        self.map_wall = time.monotonic()

    def on_gnss(self, msg: NavSatFix) -> None:
        if not (math.isfinite(msg.latitude) and math.isfinite(msg.longitude)):
            return
        if int(msg.status.status) < 0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if not self.ref_set:
            if (self.ref_mode == 'fixed'
                    and abs(self.ref_lat) > 1e-6 and abs(self.ref_lon) > 1e-6):
                self.ref_origin = (self.ref_lat, self.ref_lon)
            else:
                self.ref_origin = (float(msg.latitude), float(msg.longitude))
            self.ref_set = True
            self.get_logger().info(
                f'GNSS ENU origin lat={self.ref_origin[0]:.7f} '
                f'lon={self.ref_origin[1]:.7f} ({self.ref_mode})')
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
        self.gnss_latest = (stamp, e, n, sigma, cov_xx, cov_yy)
        self.gnss_hist.append((stamp, e, n, sigma))
        self.gnss_seen += 1
        if self.gnss_seen % 100 == 0:
            self.get_logger().info(
                f'GNSS fixes={self.gnss_seen} latest=({e:+.2f},{n:+.2f}) '
                f'sigma={sigma:.2f}m cov=({cov_xx:.2f},{cov_yy:.2f})')

    def on_cmd(self, msg: Twist) -> None:
        self.cmd_v = float(msg.linear.x)
        self.cmd_w = float(msg.angular.z)
        self.cmd_wall = time.monotonic()

    def on_lio_reset(self, msg: Bool) -> None:
        """FAST-LIO was restarted; its map frame is re-anchored at the robot.

        Keep the ENU EKF position, rotate psi so the global yaw is continuous,
        and drop last_lio so the next map->base_link initialises a fresh
        T_enu_map at the current pose.
        """
        if not msg.data:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        old_yaw = float(self.last_lio[3]) if self.last_lio is not None else 0.0
        old_psi = float(self.ekf.x[2]) if self.ekf.initialized else 0.0
        if self.ekf.initialized:
            # new map yaw at its origin is ~0; keep yaw_enu continuous
            self.ekf.set_psi(wrap_angle(old_yaw + old_psi),
                             var=math.radians(5.0) ** 2)
        self.last_lio = None
        self.last_accept_pose = None
        self.last_accept_time = now
        self.reanchor_until = -1.0
        self.lio_speed_rejects = 0
        self.lio_speed_reject_stamp = -1.0
        self.speed_reject_active = False
        self.turn_hist.clear()
        self.get_logger().warning(
            'LIO reset: re-anchor map frame at current pose '
            f'(psi={math.degrees(self.ekf.x[2]):+.1f}deg)')

    def _filtered_gnss(self):
        """Median of the recent GNSS fixes for the 1 Hz EKF update."""
        if len(self.gnss_hist) < max(1, self.gnss_min_fixes):
            return None
        arr = np.asarray([(h[1], h[2]) for h in self.gnss_hist], dtype=float)
        e = float(np.median(arr[:, 0]))
        n = float(np.median(arr[:, 1]))
        sig = float(np.median([h[3] for h in self.gnss_hist]))
        nfix = len(self.gnss_hist)
        # median of n gaussian samples; conservative (1.253 is the median
        # absolute-deviation factor)
        sig_eff = max(0.30, 1.253 * sig / math.sqrt(max(1, nfix)))
        return float(self.gnss_hist[-1][0]), e, n, sig_eff

    # ---------------------------------------------------------------- helpers
    def _lookup_lio(self):
        try:
            tr = self.tf_buffer.lookup_transform(
                self.lio_map_frame, self.base_frame, Time())
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                f'TF {self.lio_map_frame}<-{self.base_frame} unavailable: {exc}',
                throttle_duration_sec=2.0)
            return None
        t = tr.transform.translation
        q = tr.transform.rotation
        stamp = tr.header.stamp.sec + tr.header.stamp.nanosec * 1e-9
        if stamp <= 0.0:
            stamp = self.get_clock().now().nanoseconds * 1e-9
        yaw = _yaw_from_quat(q.x, q.y, q.z, q.w)
        return (float(t.x), float(t.y), float(t.z), yaw, float(stamp))

    def _gnss_usable(self, now: float) -> bool:
        if self.gnss_latest is None:
            return False
        stamp = self.gnss_latest[0]
        return (now - stamp) <= max(0.05, self.gnss_max_age)

    def _init_from_gnss(self, now: float) -> bool:
        g = self._filtered_gnss()
        if g is None:
            return False
        stamp, e, n, sigma = g
        if now - stamp > max(0.05, self.gnss_max_age):
            return False
        self.ekf.initialize(e, n, self.initial_psi)
        self.init_done = True
        self.last_accept_time = now
        self.last_accept_pose = (self.last_lio[0], self.last_lio[1]) \
            if self.last_lio is not None else None
        self.get_logger().info(
            f'ENU EKF initialised: E={e:.2f} N={n:.2f} '
            f'yaw={math.degrees(self.initial_psi):+.1f}deg sigma={sigma:.2f}m')
        return True

    def _maybe_auto_align(self, x: float, y: float, yaw: float,
                          now: float) -> None:
        if not self.auto_align or self.align_done:
            return
        if not self._gnss_usable(now) or self.gnss_latest is None:
            return
        stamp, e, n, sigma, _cxx, _cyy = self.gnss_latest
        if stamp == self.last_gnss_stamp:
            return
        self.last_gnss_stamp = stamp
        self.aligner.add(stamp, (x, y), yaw, (e, n), sigma)
        if self.aligner.displacement < self.auto_align_min_dist:
            return
        res = self.aligner.fit()
        if res is None:
            self.get_logger().warning(
                f'auto-align waiting: n={len(self.aligner)} '
                f'moved={self.aligner.displacement:.1f}m (need '
                f'{self.auto_align_min_dist:.1f}m)',
                throttle_duration_sec=5.0)
            return
        # A robust fit over the first few metres gives the map->ENU yaw.
        self.ekf.set_psi(res.psi, var=math.radians(5.0) ** 2)
        self.align_done = True
        self.get_logger().info(
            f'auto-align map->ENU: psi={math.degrees(res.psi):+.1f}deg '
            f't=({res.tx:+.2f},{res.ty:+.2f}) rms={res.rms:.2f}m '
            f'n={res.n} inliers={res.inlier_ratio:.2f}')

    # ------------------------------------------------------------------- step
    def _step(self) -> None:
        if not self.ref_set:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        lio = self._lookup_lio()
        if lio is None:
            return
        x, y, z, yaw, stamp = lio

        if self.last_lio is None:
            self.last_lio = (x, y, z, yaw, stamp)
            if not self.ekf.initialized:
                self._init_from_gnss(now)
            if self.ekf.initialized:
                self._publish_all(now, x, y, yaw, z, stamp)
            return

        lx, ly, lz, lyaw, lstamp = self.last_lio
        dt = stamp - lstamp
        if dt <= 1e-9:
            # The same LIO frame: do not predict twice.  Still allow a GNSS
            # update if it is due, because the fix path is independent.
            if self.ekf.initialized:
                self._maybe_gnss_update(now)
                self._publish_all(now, x, y, yaw, z, stamp)
            return

        dx = x - lx
        dy = y - ly
        dpsi = wrap_angle(yaw - lyaw)
        # Rotation-only / standstill guard.  Use the latest track command;
        # stale commands fall back to raw LIO increments.
        if (self.zupt_enable
                and time.monotonic() - self.cmd_wall <= self.cmd_timeout):
            before = (dx, dy, dpsi)
            dx, dy, dpsi = zupt_increment(
                dx, dy, dpsi, self.cmd_v, self.cmd_w,
                self.zupt_v_eps, self.zupt_w_eps)
            self.zupt_active = (dx, dy, dpsi) != before
            if self.zupt_active:
                self.zupt_frames += 1
        else:
            self.zupt_active = False
        # Physical-speed gate: reject LIO translation faster than the chassis
        # can move.  Keep dpsi -- yaw is observable and stable.
        self.speed_reject_active = False
        if dt > 1e-9:
            speed = math.hypot(dx, dy) / dt
            if speed > self.max_lio_speed:
                dx = 0.0
                dy = 0.0
                self.lio_speed_rejects += 1
                self.lio_speed_reject_stamp = now
                self.speed_reject_active = True
                self.get_logger().warning(
                    f'LIO speed gate: {speed:.2f} m/s > '
                    f'{self.max_lio_speed:.2f}; translation ignored',
                    throttle_duration_sec=2.0)
        self.last_lio = (x, y, z, yaw, stamp)
        if not self.ekf.initialized:
            self._init_from_gnss(now)
            if not self.ekf.initialized:
                return
            # the first delta was consumed by initialisation
            self._publish_all(now, x, y, yaw, z, stamp)
            return

        if not self.ekf.predict(dx, dy, dpsi, dt):
            self.get_logger().warning(
                f'LIO jump rejected: d=({dx:+.2f},{dy:+.2f}) '
                f'dpsi={math.degrees(dpsi):+.1f}deg dt={dt:.2f}s',
                throttle_duration_sec=2.0)
        else:
            self._record_turn(now, dpsi)
            self._maybe_auto_align(x, y, yaw, now)
            self._maybe_gnss_update(now)
            self._maybe_reanchor(x, y, now)

        self._publish_all(now, x, y, yaw, z, stamp)

    def _maybe_gnss_update(self, now: float) -> None:
        if not self._gnss_usable(now):
            return
        g = self._filtered_gnss()
        if g is None:
            return
        if (self.last_gnss_update > 0.0
                and now - self.last_gnss_update < 1.0 / max(0.1, self.gnss_update_hz)):
            return
        stamp, e, n, sigma = g
        d2, ok = self.ekf.update_gnss(
            e, n, sigma, allow_yaw=self.update_psi and self._yaw_excited(now))
        self.last_d2 = d2
        self.last_gnss_update = now
        if ok:
            self.gnss_accepts += 1
            self.last_accept_time = now
            self.last_accept_pose = ((self.last_lio[0], self.last_lio[1])
                                     if self.last_lio is not None else None)
        else:
            self.gnss_outliers += 1
            if self.gnss_outliers <= 5 or self.gnss_outliers % 20 == 0:
                self.get_logger().warning(
                    f'GNSS rejected: d2={d2:.1f} sigma={sigma:.2f}m '
                    f'streak={self.ekf.reject_streak}')

    def _record_turn(self, now: float, dpsi: float) -> None:
        self.turn_hist.append((now, float(dpsi)))
        while self.turn_hist and now - self.turn_hist[0][0] > 10.0:
            self.turn_hist.popleft()

    def _yaw_excited(self, now: float) -> bool:
        # Net turn, not sum(|dpsi|): LIO yaw noise on a straight line would
        # otherwise accumulate above the threshold and slowly rotate ENU.
        while self.turn_hist and now - self.turn_hist[0][0] > 10.0:
            self.turn_hist.popleft()
        return abs(sum(v for _, v in self.turn_hist)) >= math.radians(20.0)

    def _maybe_reanchor(self, x: float, y: float, now: float) -> None:
        if self.last_accept_pose is None or self.last_accept_time < 0.0:
            return
        if not self._gnss_usable(now):
            return
        g = self._filtered_gnss()
        if g is None:
            return
        moved = math.hypot(x - self.last_accept_pose[0],
                           y - self.last_accept_pose[1])
        degraded = (
            (self.lio_speed_reject_stamp >= 0.0
             and now - self.lio_speed_reject_stamp < 5.0)
            or self.ekf.reject_streak >= self.degraded_reanchor_rejects)
        if degraded:
            due = now - self.last_accept_time >= self.degraded_reanchor_time
        else:
            due = (now - self.last_accept_time >= self.reanchor_time
                   and moved >= self.reanchor_dist)
        if due and self.ekf.reject_streak > 0:
            _stamp, e, n, _sigma = g
            streak = self.ekf.reject_streak
            self.ekf.reanchor(e, n)
            self.last_accept_time = now
            self.last_accept_pose = ((self.last_lio[0], self.last_lio[1])
                                     if self.last_lio is not None else None)
            self.reanchor_until = now + 5.0
            self.lio_speed_rejects = 0
            self.lio_speed_reject_stamp = -1.0
            self.get_logger().warning(
                f'GNSS re-anchor after {streak} rejects: '
                f'E={e:.2f} N={n:.2f}')

    # ---------------------------------------------------------------- outputs
    def _publish_all(self, now: float, x: float, y: float, yaw: float,
                     z: float, stamp: float) -> None:
        psi, tx, ty = self.ekf.transform_map_pose(x, y, yaw)
        yaw_enu = wrap_angle(yaw + psi)
        self.t_map = (psi, tx, ty)
        # Use the LIO stamp, not wall/sim "now": enu->map and map->base_link
        # must share a timestamp so tf2 composes an atomic global pose.
        self._publish_tf(now, psi, tx, ty, stamp)
        self._publish_odom(now, z, yaw_enu)
        self._publish_align(now, x, y, yaw, yaw_enu)
        if self.csv_writer is not None:
            g = self.gnss_latest if self.gnss_latest else (0, 0, 0, 0, 0, 0)
            self.csv_writer.writerow([
                f'{now:.3f}', f'{self.ekf.x[0]:.3f}', f'{self.ekf.x[1]:.3f}',
                f'{math.degrees(yaw_enu):.2f}',
                f'{math.degrees(psi):.2f}', f'{tx:.3f}', f'{ty:.3f}',
                f'{g[1]:.3f}', f'{g[2]:.3f}', f'{g[3]:.3f}',
                f'{self.last_d2:.2f}',
                int(self.ekf.accept_count > 0), self.ekf.reject_streak,
                self.health, f'{x:.3f}', f'{y:.3f}', f'{math.degrees(yaw):.2f}'])

    def _publish_tf(self, now: float, psi: float, tx: float, ty: float,
                    stamp: float) -> None:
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
            tr.header.stamp = self.get_clock().now().to_msg()
        tr.header.frame_id = self.enu_frame
        tr.child_frame_id = self.lio_map_frame
        tr.transform.translation.x = float(tx)
        tr.transform.translation.y = float(ty)
        tr.transform.translation.z = 0.0
        tr.transform.rotation.z = math.sin(psi * 0.5)
        tr.transform.rotation.w = math.cos(psi * 0.5)
        self.tf_broadcaster.sendTransform(tr)

    def _publish_odom(self, now: float, z: float, yaw: float) -> None:
        e, n = float(self.ekf.x[0]), float(self.ekf.x[1])
        if self.last_odom is not None:
            pe, pn, pyaw, pt = self.last_odom
            dt = max(1e-3, now - pt)
            if dt < 1.0:
                vE = (e - pe) / dt
                vN = (n - pn) / dt
                self.v_enu = 0.7 * self.v_enu + 0.3 * np.array([vE, vN])
                w = wrap_angle(yaw - pyaw) / dt
                self.wz_filt = 0.7 * self.wz_filt + 0.3 * w
        self.last_odom = (e, n, yaw, now)

        c, s = math.cos(yaw), math.sin(yaw)
        vx = c * self.v_enu[0] + s * self.v_enu[1]
        vy = -s * self.v_enu[0] + c * self.v_enu[1]

        msg = Odometry()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.enu_frame
        msg.child_frame_id = self.base_frame
        msg.pose.pose.position.x = e
        msg.pose.pose.position.y = n
        msg.pose.pose.position.z = float(z)
        msg.pose.pose.orientation.z = math.sin(yaw * 0.5)
        msg.pose.pose.orientation.w = math.cos(yaw * 0.5)
        msg.twist.twist.linear.x = float(vx)
        msg.twist.twist.linear.y = float(vy)
        msg.twist.twist.angular.z = float(self.wz_filt)
        P = self.ekf.P
        cov = [0.0] * 36
        cov[0] = float(max(P[0, 0], 0.0))
        cov[7] = float(max(P[1, 1], 0.0))
        cov[14] = 0.01
        cov[21] = 0.01
        cov[28] = 0.01
        cov[35] = float(max(P[2, 2], 0.0))
        msg.pose.covariance = cov
        tw = [0.0] * 36
        tw[0] = 0.02 ** 2
        tw[7] = 0.02 ** 2
        tw[35] = 0.05 ** 2
        msg.twist.covariance = tw
        self.odom_pub.publish(msg)

    def _health(self, now: float) -> str:
        if not self.ekf.initialized:
            return 'INIT'
        if self.reanchor_until > now:
            return 'REANCHOR'
        if (self.lio_speed_reject_stamp >= 0.0
                and now - self.lio_speed_reject_stamp < 2.0):
            return 'DEGRADED'
        if (self.last_accept_time < 0.0
                or now - self.last_accept_time > 3.0
                or self.ekf.reject_streak >= 20):
            return 'DEGRADED'
        return 'GOOD'

    def _publish_align(self, now: float, x: float, y: float,
                       lio_yaw: float, yaw: float) -> None:
        self.health = self._health(now)
        if self.last_align_pub > 0.0 and now - self.last_align_pub < 1.0:
            return
        self.last_align_pub = now
        g = self.gnss_latest
        payload = {
            'health': self.health,
            'init': bool(self.ekf.initialized),
            'auto_align': bool(self.align_done),
            'psi_map_enu': round(math.degrees(float(self.t_map[0])), 3)
            if self.t_map else None,
            'tx': round(float(self.t_map[1]), 3) if self.t_map else None,
            'ty': round(float(self.t_map[2]), 3) if self.t_map else None,
            'e': round(float(self.ekf.x[0]), 3),
            'n': round(float(self.ekf.x[1]), 3),
            'yaw_enu_deg': round(math.degrees(yaw), 2),
            'pos_sigma': round(self.ekf.pos_sigma, 3),
            'gnss_age': None if g is None else round(now - g[0], 2),
            'gnss_sigma': None if g is None else round(float(g[3]), 2),
            'd2': None if not math.isfinite(self.last_d2) else round(self.last_d2, 2),
            'accepts': int(self.gnss_accepts),
            'rejects': int(self.gnss_outliers),
            'reject_streak': int(self.ekf.reject_streak),
            'zupt': bool(self.zupt_active),
            'zupt_frames': int(self.zupt_frames),
            'cmd': [round(self.cmd_v, 3), round(self.cmd_w, 3)],
            'speed_rejects': int(self.lio_speed_rejects),
            'speed_reject': bool(self.speed_reject_active),
            'max_lio_speed': round(float(self.max_lio_speed), 2),
            'lio_pose': [round(x, 3), round(y, 3),
                         round(math.degrees(lio_yaw), 2)],
        }
        self.align_pub.publish(String(data=json.dumps(payload)))

    def _publish_map(self) -> None:
        if not self.publish_map or not self.ekf.initialized:
            return
        if self.map_msg is None or self.t_map is None:
            return
        if time.monotonic() - self.map_wall > 1.0:
            return
        pts = _cloud_to_xyz(self.map_msg)
        if pts.shape[0] < 10:
            return
        psi, tx, ty = self.t_map
        c, s = math.cos(psi), math.sin(psi)
        out = np.empty_like(pts)
        out[:, 0] = c * pts[:, 0] - s * pts[:, 1] + tx
        out[:, 1] = s * pts[:, 0] + c * pts[:, 1] + ty
        out[:, 2] = pts[:, 2]
        self.map_pub.publish(
            _make_xyz_cloud(out, self.enu_frame, self.map_msg.header.stamp))

    def destroy_node(self):
        if self.csv_file is not None:
            self.csv_file.close()
        super().destroy_node()


def main(args=None) -> None:
    from rclpy import init, shutdown, spin
    init(args=args)
    node = EnuBridge()
    try:
        spin(node)
    finally:
        node.destroy_node()
        shutdown()


if __name__ == '__main__':
    main()
