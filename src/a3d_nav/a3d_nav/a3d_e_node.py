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

import numpy as np

from rclpy.node import Node  # noqa: F401
from std_msgs.msg import String

from .a3d_node import A3DNode, main as a3d_main
from .a3d_e_core import A3DEscape, EscapeParams
from .surface import SurfaceView


class A3DENode(A3DNode):
    def __init__(self) -> None:
        super().__init__()
        self.escape = A3DEscape(self.params, self._escape_params())
        self.escape_status_pub = self.create_publisher(String, '/a3d_e/status', 10)
        # debug/reproduction: drive the first escape point to this ENU (x,y)
        self.force_vp_x = float(self.declare_parameter('force_vp_x', 0.0).value)
        self.force_vp_y = float(self.declare_parameter('force_vp_y', 0.0).value)
        # debug/reproduction: "x,y;x,y;..." waypoint sequence.  Each entry is
        # used once, in order, when the escape needs a new virtual point.
        raw_vp = str(self.declare_parameter('force_vp', '').value)
        self._forced_vps = []
        for part in raw_vp.split(';'):
            part = part.strip()
            if ',' not in part:
                continue
            try:
                fx, fy = (float(v) for v in part.split(',', 1))
            except ValueError:
                continue
            self._forced_vps.append((fx, fy))
        if not self._forced_vps and (self.force_vp_x or self.force_vp_y):
            self._forced_vps = [(self.force_vp_x, self.force_vp_y)]
        self._forced_idx = 0
        self.escape_csv_path = os.path.expanduser(
            str(self.declare_parameter('escape_csv', '').value))
        self.escape_csv_file = None
        self.escape_csv_writer = None
        self._last_mode = None
        if self.escape_csv_path:
            os.makedirs(os.path.dirname(os.path.abspath(self.escape_csv_path)),
                        exist_ok=True)
            need_header = (not os.path.exists(self.escape_csv_path)
                           or os.path.getsize(self.escape_csv_path) == 0)
            self.escape_csv_file = open(
                self.escape_csv_path, 'w' if need_header else 'a', newline='')
            self.escape_csv_writer = csv.writer(self.escape_csv_file)
            if need_header:
                self.escape_csv_writer.writerow([
                    't', 'mode', 'reason', 'virtual', 'real_goal', 'dist',
                    'v_ratio', 'theta_deg', 'h_forward', 'escape_time',
                    'level'])
        self.get_logger().info(
            f'A3D-E enabled={self.escape.p.enabled} selector={self.escape.p.selector} '
            f'D1={self.escape.p.d1_v_ratio}/{self.escape.p.d1_time}s '
            f'D2={self.escape.p.d2_window}s/{self.escape.p.d2_displacement}m '
            f'D3={self.escape.p.d3_count}x{self.escape.p.d3_angle_deg}deg '
            f'D4={self.escape.p.d4_forward_h}/{self.escape.p.d4_time}s')

    def on_goal(self, msg) -> None:
        """New mission waypoint: drop every stale ESCAPE/virtual state."""
        super().on_goal(msg)
        if not hasattr(self, 'escape'):
            return
        e = self.escape
        e.mode = 'NAVIGATE'
        e.reason = ''
        e.virtual_sector = -1
        e.virtual_point = None
        e.escape_anchor = None
        e.escape_phase0 = 0.0
        e.chain_side = 0
        e.chain_count = 0
        e.real_goal_sector = -1
        e.escape_start = None
        e.escape_start_dist = None
        e.last_plan_time = None
        e.exit_since = None
        e.d1_since = None
        e.d1_count = 0
        e.d4_since = None
        e.d4_count = 0
        e._cp = None
        e._cp_frame = 0
        e.progress_stalled = False
        e.pose_hist.clear()
        e.theta_hist.clear()
        e.last_progress_time = None
        e.fail_counts[:] = 0
        e.last_escape_sector = None
        e.best_dist = float('inf')
        e.escape_level = 0
        e.escape_resets = 0
        e.forced_side = 0
        e.vp_dist_scale = 1.0
        e.vp_best_dist = float('inf')
        e.vp_cp_frame = 0
        e._gate_reason = ''
        e.field_blind = False
        e.events.clear()
        e.goal = (float(self.goal_x), float(self.goal_y))

    def _escape_params(self) -> EscapeParams:
        def f(name, default):
            return float(self.declare_parameter(name, default).value)

        def i(name, default):
            return int(self.declare_parameter(name, default).value)

        def b(name, default):
            return bool(self.declare_parameter(name, default).value)

        return EscapeParams(
            enabled=b('escape_enabled', True),
            goal_tolerance=float(self.goal_tol),
            selector=str(self.declare_parameter('escape_selector', 'sa').value).lower(),
            d1_v_ratio=f('d1_v_ratio', 0.05), d1_time=f('d1_time', 3.0),
            d2_enabled=b('d2_enabled', False),
            d2_window=f('d2_window', 10.0), d2_displacement=f('d2_displacement', 0.5),
            d3_window=f('d3_window', 10.0), d3_angle_deg=f('d3_angle_deg', 90.0),
            d3_count=i('d3_count', 3), d3_stall_time=f('d3_stall_time', 15.0),
            d4_forward_h=f('d4_forward_h', 0.25),
            d4_time=f('d4_time', 1.0), d4_v_ratio=f('d4_v_ratio', 0.10),
            d4_stall_time=f('d4_stall_time', 30.0),
            d1_frames=i('d1_frames', 60),
            d2_window_frames=i('d2_window_frames', 200),
            d3_window_frames=i('d3_window_frames', 200),
            progress_radius=f('progress_radius', 2.0),
            progress_frames=i('progress_frames', 300),
            detect_grace_frames=i('detect_grace_frames', 1200),
            detect_grace=f('detect_grace', 3.0), h_min=f('h_min', 0.20),
            h_free=f('h_free', 0.30), exit_time=f('exit_time', 2.0),
            max_escape_time=f('max_escape_time', 120.0),
            replan_interval=f('replan_interval', 5.0),
            fail_max=i('fail_max', 3),
            w_h=f('w_h', 1.0), w_goal=f('w_goal', 2.0), w_rear=f('w_rear', 2.5),
            w_fail=f('w_fail', 0.5), w_stability=f('w_stability', 0.5),
            rear_point=b('rear_point', True),
            vp_dist_min=f('vp_dist_min', 2.5), vp_dist_max=f('vp_dist_max', 12.0),
            vp_angle_lo=f('vp_angle_lo', 100.0), vp_angle_hi=f('vp_angle_hi', 170.0),
            vp_angle_lo2=f('vp_angle_lo2', 190.0),
            vp_angle_hi2=f('vp_angle_hi2', 260.0),
            vp_lateral_min=f('vp_lateral_min', 3.0),
            vp_arrive=f('vp_arrive', 0.8),
            goal_side_point=b('goal_side_point', True),
            goal_side_dist=f('goal_side_dist', 20.0),
            goal_side_angle_lo=f('goal_side_angle_lo', 35.0),
            goal_side_angle_hi=f('goal_side_angle_hi', 100.0),
            goal_side_dist_min=f('goal_side_dist_min', 4.0),
            goal_side_dist_max=f('goal_side_dist_max', 12.0),
            goal_side_slope=f('goal_side_slope', 18.0),
            goal_side_dz_min=f('goal_side_dz_min', -0.8),
            goal_side_dz_max=f('goal_side_dz_max', 0.6),
            force_side=i('force_side', 0),
            close_goal_dist=f('close_goal_dist', 15.0),
            close_goal_w_rear=f('close_goal_w_rear', 1.0),
            close_goal_exit_dist=f('close_goal_exit_dist', 12.0),
            escape_min_v_ratio=f('escape_min_v_ratio', 0.25),
            phase_stop_deg=f('phase_stop_deg', 30.0),
            chain_step_deg=f('chain_step_deg', 2.0),
            chain_max_points=i('chain_max_points', 20),
            sa_iterations=i('sa_iterations', 40), sa_gamma=f('sa_gamma', 0.90),
            sa_p0=f('sa_p0', 0.80), sa_seed=i('sa_seed', 7))

    # ------------------------------------------------------- rear-side points
    def _surface_view(self):
        """Raster view of FAST-LIO's 15 m map (rebuilt on demand)."""
        pts = getattr(self, 'latest_map_world', None)
        if pts is None or len(pts) < 50:
            return None
        return SurfaceView(pts, res=0.20)

    def _sample_rear_point(self):
        """Random rear-side point, then same-side chain points.

        First point: random free point in the body rear-side lobes of the 15 m
        SSLAM.  After it is reached, the core checks the phase of the current
        point around the goal G against the ESCAPE anchor A; if < phase_stop
        (2 deg) the node samples the next free point on the SAME side of the
        GA line with a slightly larger phase, and so on.
        """
        if not self.escape.p.rear_point:
            return None
        view = self._surface_view()
        if view is None or len(view) < 50:
            return None
        surf = view.surface()
        if surf.shape[0] < 50:
            return None
        _, gx, gy, ok = view.height_at(surf[:, 0], surf[:, 1])
        slope = np.degrees(np.arctan(np.hypot(gx, gy)))
        free = ok & np.isfinite(slope) & (slope <= 18.0)
        pts = surf[free]
        if pts.shape[0] < 20:
            return None
        x, y = float(self.pose[0]), float(self.pose[1])
        yaw = float(self.pose[3])
        dx = pts[:, 0] - x
        dy = pts[:, 1] - y
        r = np.hypot(dx, dy)
        p = self.escape.p
        # Nested-escape hints (V1.3): after an escalation the sampler must use
        # the flipped side and push the point further out, otherwise level 2
        # would simply reproduce level 1.
        forced_side = int(getattr(self.escape, 'forced_side', 0) or 0)
        if not forced_side:
            # debug/reproduction only; 0 = map chooses the side
            forced_side = int(getattr(self.escape.p, 'force_side', 0) or 0)
        dist_scale = max(1.0, float(getattr(self.escape, 'vp_dist_scale', 1.0) or 1.0))
        vp_min = p.vp_dist_min * dist_scale
        goal = self.escape.goal
        anchor = self.escape.escape_anchor
        if goal is None or anchor is None:
            return None
        dphi = np.arctan2(pts[:, 1] - goal[1], pts[:, 0] - goal[0]) \
            - self.escape.escape_phase0
        dphi = (dphi + np.pi) % (2.0 * np.pi) - np.pi
        prog = np.abs(dphi)
        cross = ((goal[0] - anchor[0]) * (pts[:, 1] - anchor[1])
                 - (goal[1] - anchor[1]) * (pts[:, 0] - anchor[0]))
        # Tangential efficiency around G: |d . t_hat| / |d| (0 = radial,
        # 1 = pure arc).  Maximising it gives the largest phase change per
        # metre travelled and avoids radial back-and-forth.
        rc = math.hypot(x - goal[0], y - goal[1])
        if rc > 1e-6:
            rhat = ((x - goal[0]) / rc, (y - goal[1]) / rc)
            that = (-rhat[1], rhat[0])
            score = np.abs(dx * that[0] + dy * that[1]) / np.maximum(r, 1e-6)
        else:
            score = np.zeros_like(r)
        if self.escape.chain_side == 0:
            # P0.5: if close to the goal, first try a goal-side bypass point.
            # The ridge blocks the goal sector; a rear point only sends the
            # robot away from the goal.  Keep the point on the goal side
            # (35-100 deg off the goal bearing) and closer to the goal.
            if p.goal_side_point and rc <= p.goal_side_dist:
                gb_world = math.atan2(goal[1] - y, goal[0] - x)
                d_goal = np.hypot(pts[:, 0] - goal[0], pts[:, 1] - goal[1])
                bear = np.arctan2(dy, dx)
                ang = np.abs((bear - gb_world + np.pi) % (2.0 * np.pi) - np.pi)
                ang_deg = np.degrees(ang)
                dz = pts[:, 2] - float(self.pose[2])
                m = ((r >= p.goal_side_dist_min)
                     & (r <= p.goal_side_dist_max)
                     & (d_goal < rc - 0.5)
                     & (ang_deg >= p.goal_side_angle_lo)
                     & (ang_deg <= p.goal_side_angle_hi)
                     & (dz >= p.goal_side_dz_min)
                     & (dz <= p.goal_side_dz_max))
                if np.any(m):
                    # Choose the side by its BEST bypass candidate, not by the
                    # raw point count: the ridge top can have many locally
                    # flat cells while the low side has the actual route.
                    side_g = forced_side
                    best_idx = None
                    best_score = -1e9
                    for sgn in ((side_g,) if side_g else (1, -1)):
                        mg = m & (np.sign(cross) == sgn)
                        idx = np.where(mg)[0]
                        if idx.size == 0:
                            continue
                        score_g = ((rc - d_goal[idx])
                                   + 0.10 * ang_deg[idx])
                        j = int(idx[int(np.argmax(score_g))])
                        sc = float(score_g.max())
                        if sc > best_score:
                            best_score = sc
                            best_idx = j
                            side_g = sgn
                    if best_idx is None:
                        idx = np.where(m)[0]
                        if idx.size:
                            score_g = (rc - d_goal[idx]) + 0.10 * ang_deg[idx]
                            best_idx = int(idx[int(np.argmax(score_g))])
                            side_g = int(np.sign(cross[best_idx]))
                    if best_idx is not None:
                        self.escape.chain_side = side_g
                        return float(pts[best_idx, 0]), float(pts[best_idx, 1])
            # Side selection: compare the traversable extent on each side of
            # the GA line (4-12 m band) and start the chain on the more open
            # side, so the chain does not begin at a ridge corner.
            band = (r >= 4.0) & (r <= p.vp_dist_max)
            pos = int(np.count_nonzero((cross > 0.0) & band))
            neg = int(np.count_nonzero((cross < 0.0) & band))
            side = forced_side if forced_side else (1 if pos >= neg else -1)
            # first point: body rear-side lobes, away from the rear corridor
            beta = (np.degrees(np.arctan2(dy, dx) - yaw) + 180.0) % 360.0 - 180.0
            in_lobe = (((beta >= p.vp_angle_lo) & (beta <= p.vp_angle_hi)) |
                       ((beta >= p.vp_angle_lo2 - 360.0) &
                        (beta <= p.vp_angle_hi2 - 360.0)))
            by = -np.sin(yaw) * dx + np.cos(yaw) * dy
            bx = np.cos(yaw) * dx + np.sin(yaw) * dy
            m = ((r >= vp_min) & (r <= p.vp_dist_max) & in_lobe
                 & (bx <= 1.0) & (np.sign(cross) == side))
            idx = np.where(m)[0]
            if idx.size == 0:
                m = ((r >= max(1.5, vp_min - 1.0))
                     & (r <= p.vp_dist_max) & (np.abs(beta) >= 90.0)
                     & (np.sign(cross) == side))
                idx = np.where(m)[0]
            if idx.size == 0:
                m = ((r >= max(1.5, vp_min - 1.0))
                     & (r <= p.vp_dist_max) & (np.abs(beta) >= 90.0)
                     & (np.abs(np.abs(beta) - 180.0) >= 20.0))
                idx = np.where(m)[0]
            if idx.size == 0:
                return None
            self.escape.chain_side = side
            # First point: random among the most tangential quartile, so the
            # chain starts on the arc around G rather than radially.
            order = idx[np.argsort(-score[idx])]
            j = int(order[int(self.escape.rng.integers(
                max(1, min(len(order), max(1, len(order) // 4)))) )])
            return float(pts[j, 0]), float(pts[j, 1])
        # chain: same side of the GA line, slightly larger phase
        cur = self.escape.phase_progress(self.pose)
        same = np.sign(cross) == self.escape.chain_side
        m = (same & (r >= 2.0) & (r <= p.vp_dist_max)
             & (prog >= cur + np.radians(p.chain_step_deg)))
        idx = np.where(m)[0]
        if idx.size == 0:
            m = same & (r >= 2.0) & (r <= p.vp_dist_max) & (prog > cur + 1e-3)
            idx = np.where(m)[0]
        if idx.size == 0:
            return None
        # chain: among the same-side candidates that advance the phase by at
        # least chain_step_deg, take the most tangential one (largest phase
        # change per metre).  Pure radial candidates score ~0.
        order = idx[np.argsort(-score[idx])]
        top = order[:max(1, min(3, len(order)))]
        pick = int(top[int(self.escape.rng.integers(len(top)))])
        return float(pts[pick, 0]), float(pts[pick, 1])

    # ------------------------------------------------------------- planning
    def evaluate_planning(self, points, bearing):
        result = super().evaluate_planning(points, bearing)
        # The base node's timer can fire once before the subclass finishes
        # __init__; guard the very first tick.
        if not hasattr(self, 'escape'):
            return result
        x, y = float(self.pose[0]), float(self.pose[1])
        dist = math.hypot(self.goal_x - x, self.goal_y - y)
        self.escape.goal = (float(self.goal_x), float(self.goal_y))
        now = time.monotonic()
        self.escape.tick_debug_time(now)
        result = self.escape.update(result, self.pose, dist, now)
        # Point-based escape: once ESCAPE is active and no point is set yet,
        # sample a traversable rear-side point from the 15 m SSLAM.  The
        # escape drives to it and then resumes the original goal.
        if self.escape.mode != 'ESCAPE':
            self._forced_vp_used = False
        if self.escape.mode == 'ESCAPE' and self.escape.virtual_point is None:
            # A 360 deg scan must run before the first point of every escape:
            # the control step performs it and sets _scan_escape_id when done.
            pending_scan = (
                self.scan.params.enabled and self.scan.params.before_escape
                and self._scan_escape_id != int(self.escape.escape_count))
            forced = (not pending_scan
                      and self._forced_idx < len(self._forced_vps))
            wp = None
            if forced:
                wp = self._forced_vps[self._forced_idx]
                self._forced_idx += 1
                self.get_logger().warning(
                    f'DEBUG forced virtual point {self._forced_idx}/'
                    f'{len(self._forced_vps)} ({wp[0]:.2f}, {wp[1]:.2f})')
            elif not pending_scan:
                wp = self._sample_rear_point()
            if wp is not None:
                self.escape.set_virtual_point(wp, result, self.pose)
                self.get_logger().info(
                    f'A3D-E virtual point ({wp[0]:.2f}, {wp[1]:.2f}) '
                    f'{self.escape.point_distance(self.pose):.2f} m away')
        # expose the active virtual point to the motion layer so it can turn in
        # place when close / badly aligned (the concave orbit failure)
        vp = self.escape.virtual_point
        if vp is not None:
            dx, dy = float(vp[0]) - x, float(vp[1]) - y
            result.vp_distance = math.hypot(dx, dy)
            result.vp_bearing = math.atan2(dy, dx) - float(self.pose[3])
            result.vp_bearing = (result.vp_bearing + math.pi) % (2.0 * math.pi) - math.pi
        else:
            result.vp_distance = None
            result.vp_bearing = None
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
                f'{d.h_forward:.3f}', f'{d.escape_time:.2f}',
                int(self.escape.escape_level)])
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
            'escape_level': int(self.escape.escape_level),
            'escape_resets': int(self.escape.escape_resets),
            'best_dist': float(self.escape.best_dist),
            'd1_since': self.escape.d1_since,
            'd4_since': self.escape.d4_since,
            'fail_counts': self.escape.fail_counts.tolist(),
            'h_forward': float(self.escape.debug.h_forward),
            'field_blind': bool(self.escape.field_blind),
        }
        self.escape_status_pub.publish(String(data=json.dumps(payload)))

    def destroy_node(self):
        if getattr(self, 'escape_csv_file', None) is not None:
            self.escape_csv_file.close()
        super().destroy_node()


def main(args=None):
    # try_shutdown 而不是 shutdown：SIGTERM/SIGINT 会被 rclpy 的默认信号处理器
    # 先 rcl_shutdown 掉上下文，再调 shutdown() 会抛
    # "failed to shutdown: rcl_shutdown already called" 并带一屏 traceback。
    # 「清空地图（复位）」和 `--stop` 都是正常操作，不该在日志里报成崩溃。
    from rclpy import init, spin, try_shutdown
    from rclpy.executors import ExternalShutdownException
    init(args=args)
    node = A3DENode()
    try:
        spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        try_shutdown()


if __name__ == '__main__':
    main()
