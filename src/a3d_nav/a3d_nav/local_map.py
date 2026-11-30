"""Lightweight robot-centric local map for A3D.

This is a *local* SLAM building block, not a full SLAM system:

* every lidar scan is gravity-levelled with the IMU and inserted into a dense
  2.5D elevation grid expressed in a fixed map frame;
* the pose is predicted from wheel odometry + IMU heading and refined by a
  point-to-height ICP against the grid (x, y, z, yaw);
* only cells within `radius` of the robot are kept, so memory stays bounded
  and the map follows the robot;
* `extract()` returns the fused surface as a point cloud in the current body
  frame, which is what A3D consumes.

The 2.5D representation is deliberate: for a ground robot the terrain surface
is the relevant geometry, it is dense after a few frames (the single Livox scan
has large radial gaps), and the height-ICP is much cheaper than a full 3D
point-to-plane ICP.
"""

from dataclasses import dataclass

import numpy as np


@dataclass
class MapStats:
    cells: int = 0
    icp_rmse: float = float('nan')
    icp_corr: int = 0
    icp_dx: float = 0.0
    icp_dy: float = 0.0
    icp_dz: float = 0.0
    icp_dyaw: float = 0.0


class LocalMap:
    def __init__(self, res: float = 0.20, half_extent: float = 60.0,
                 radius: float = 15.0, window: float = 10.0,
                 window_mode: str = 'distance', window_dist: float = 10.0,
                 window_ticks: int = 400) -> None:
        self.res = float(res)
        self.half = float(half_extent)
        self.radius = float(radius)
        self.window = float(window)
        # The retention window is distance/ticks based by default: a time
        # window empties the map while the robot is stationary (the old scans
        # age out even though no new ground has been covered).
        self.window_mode = str(window_mode).lower()
        self.window_dist = float(window_dist)
        self.window_ticks = int(window_ticks)
        self.travel = 0.0
        self.n = int(2.0 * self.half / self.res) + 1
        self.sum_z = np.zeros((self.n, self.n), dtype=np.float64)
        self.cnt = np.zeros((self.n, self.n), dtype=np.int32)
        self.last_stamp = np.zeros((self.n, self.n), dtype=np.float64)
        self.last_travel = np.zeros((self.n, self.n), dtype=np.float64)
        self.last_tick = np.zeros((self.n, self.n), dtype=np.int64)
        self.pose = np.zeros(4)            # x, y, z, yaw in map frame
        self.last_odom = None
        self.stats = MapStats()
        self.frames = 0

    # ------------------------------------------------------------------ utils
    def _idx(self, x: np.ndarray, y: np.ndarray):
        ix = np.rint((np.asarray(x) + self.half) / self.res).astype(np.int64)
        iy = np.rint((np.asarray(y) + self.half) / self.res).astype(np.int64)
        return np.clip(ix, 0, self.n - 1), np.clip(iy, 0, self.n - 1)

    def _grid_xy(self):
        ys, xs = np.nonzero(self.cnt > 0)
        return xs * self.res - self.half, ys * self.res - self.half, ys, xs

    def height_at(self, x: np.ndarray, y: np.ndarray):
        """Height and local gradient at (x, y); invalid cells return NaN."""
        ix, iy = self._idx(x, y)
        c = self.cnt[iy, ix]
        ok = c > 0
        h = self.sum_z[iy, ix] / np.maximum(c, 1)

        xp, xm = np.clip(ix + 1, 0, self.n - 1), np.clip(ix - 1, 0, self.n - 1)
        yp, ym = np.clip(iy + 1, 0, self.n - 1), np.clip(iy - 1, 0, self.n - 1)
        cp, cm = self.cnt[iy, xp], self.cnt[iy, xm]
        dp, dm = self.cnt[yp, ix], self.cnt[ym, ix]
        hp = self.sum_z[iy, xp] / np.maximum(cp, 1)
        hm = self.sum_z[iy, xm] / np.maximum(cm, 1)
        hu = self.sum_z[yp, ix] / np.maximum(dp, 1)
        hd = self.sum_z[ym, ix] / np.maximum(dm, 1)
        gx = np.where((cp > 0) & (cm > 0), (hp - hm) / (2.0 * self.res), 0.0)
        gy = np.where((dp > 0) & (dm > 0), (hu - hd) / (2.0 * self.res), 0.0)
        return h, gx, gy, ok

    # ------------------------------------------------------------------ pose
    def predict(self, odom_xy, imu_yaw: float) -> np.ndarray:
        """Advance the pose with the odometry delta and the IMU heading."""
        odom_xy = np.asarray(odom_xy, dtype=float)
        if self.last_odom is not None:
            d = odom_xy - self.last_odom
            # reject odometry jumps
            if np.linalg.norm(d) < 1.0:
                self.pose[0] += d[0]
                self.pose[1] += d[1]
                self.travel += float(np.hypot(d[0], d[1]))
        self.last_odom = odom_xy
        self.pose[3] = float(imu_yaw)
        return self.pose.copy()

    # ------------------------------------------------------------------ ICP
    def register(self, points: np.ndarray, pose0: np.ndarray,
                 iters: int = 6, mode: str = 'z') -> tuple[np.ndarray, MapStats]:
        """Point-to-height ICP against the local map.

        mode='z'    : 1-DoF height alignment (x, y from odometry, yaw from IMU).
                      Robust on flat terrain where x/y are unobservable.
        mode='4dof' : (x, y, z, yaw) Gauss-Newton with tight clamps.
        """
        if points.shape[0] < 50 or int((self.cnt > 0).sum()) < 60:
            return np.asarray(pose0, dtype=float).copy(), MapStats()

        pose = np.asarray(pose0, dtype=float).copy()
        p0 = pose.copy()

        if mode == 'none':
            # absolute z is a gauge freedom of a 2.5D map; keep the datum of
            # the first scan unless an external vertical reference is fused.
            self.stats = MapStats(cells=int((self.cnt > 0).sum()))
            return pose, self.stats

        if mode == 'z':
            rmse = float('nan')
            n_corr = 0
            # use only the near-field ground: distant slopes/walls bias z
            rr = np.hypot(points[:, 0], points[:, 1])
            near = (rr > 1.5) & (rr < 5.0)
            for _ in range(max(2, int(iters))):
                c, s = np.cos(pose[3]), np.sin(pose[3])
                qx = c * points[:, 0] - s * points[:, 1] + pose[0]
                qy = s * points[:, 0] + c * points[:, 1] + pose[1]
                qz = points[:, 2] + pose[2]
                h, _, _, ok = self.height_at(qx, qy)
                m = ok & (np.abs(h - qz) < 0.7)
                if int((m & near).sum()) >= 60:
                    m = m & near
                n_corr = int(m.sum())
                if n_corr < 40:
                    break
                r = h[m] - qz[m]
                dz = float(np.median(r))
                pose[2] += float(np.clip(dz, -0.08, 0.08))
                rmse = float(np.sqrt(np.mean(np.clip(r, -0.5, 0.5) ** 2)))
                if abs(dz) < 1e-3:
                    break
            self.stats = MapStats(
                cells=int((self.cnt > 0).sum()), icp_rmse=rmse, icp_corr=n_corr,
                icp_dz=float(pose[2] - p0[2]))
            return pose, self.stats
        p0 = pose.copy()
        n_corr = 0
        rmse = float('nan')
        for _ in range(int(iters)):
            c, s = np.cos(pose[3]), np.sin(pose[3])
            qx = c * points[:, 0] - s * points[:, 1] + pose[0]
            qy = s * points[:, 0] + c * points[:, 1] + pose[1]
            qz = points[:, 2] + pose[2]
            h, gx, gy, ok = self.height_at(qx, qy)
            m = ok & (np.abs(h - qz) < 0.9)
            n_corr = int(m.sum())
            if n_corr < 40:
                break
            r = h[m] - qz[m]
            delta = 0.15
            w = np.where(np.abs(r) <= delta, 1.0, delta / np.maximum(np.abs(r), 1e-6))
            # d(qx,qy)/d(yaw) around the robot centre
            bx = c * points[m, 0] - s * points[m, 1]
            by = s * points[m, 0] + c * points[m, 1]
            J = np.stack([
                gx[m], gy[m], -np.ones(n_corr),
                gx[m] * (-by) + gy[m] * bx,
            ], axis=1)
            H = J.T @ (w[:, None] * J) + 1e-3 * np.eye(4)
            b = -J.T @ (w * r)
            try:
                d = np.linalg.solve(H, b)
            except np.linalg.LinAlgError:
                break
            d[:3] = np.clip(d[:3], -0.06, 0.06)
            d[3] = np.clip(d[3], -0.02, 0.02)
            pose += d
            rmse = float(np.sqrt(np.mean(r ** 2)))
            if np.linalg.norm(d[:3]) < 1e-3 and abs(d[3]) < 1e-4:
                break

        # keep the correction bounded around the odometry prediction
        pose[0] = float(np.clip(pose[0], p0[0] - 0.25, p0[0] + 0.25))
        pose[1] = float(np.clip(pose[1], p0[1] - 0.25, p0[1] + 0.25))
        pose[2] = float(np.clip(pose[2], p0[2] - 0.40, p0[2] + 0.40))
        pose[3] = float(p0[3] + np.clip((pose[3] - p0[3] + np.pi) % (2 * np.pi) - np.pi,
                                        -0.10, 0.10))
        self.stats = MapStats(
            cells=int((self.cnt > 0).sum()), icp_rmse=rmse, icp_corr=n_corr,
            icp_dx=float(pose[0] - p0[0]), icp_dy=float(pose[1] - p0[1]),
            icp_dz=float(pose[2] - p0[2]), icp_dyaw=float(pose[3] - p0[3]))
        return pose, self.stats

    # ------------------------------------------------------------------ insert
    def insert(self, points: np.ndarray, pose: np.ndarray, stamp: float = 0.0) -> None:
        if points.shape[0] == 0:
            return
        pose = np.asarray(pose, dtype=float)
        c, s = np.cos(pose[3]), np.sin(pose[3])
        qx = c * points[:, 0] - s * points[:, 1] + pose[0]
        qy = s * points[:, 0] + c * points[:, 1] + pose[1]
        qz = points[:, 2] + pose[2]
        near = np.hypot(qx - pose[0], qy - pose[1]) <= self.radius + 2.0
        if not np.any(near):
            return
        ix, iy = self._idx(qx[near], qy[near])
        # replace instead of averaging: a long-running mean smears the surface
        # when the z estimate drifts slowly.  The latest observation wins.
        self.sum_z[iy, ix] = qz[near]
        self.cnt[iy, ix] = 1
        self.last_stamp[iy, ix] = stamp
        self.last_travel[iy, ix] = self.travel
        self.last_tick[iy, ix] = self.frames
        self.frames += 1
        self.stats.cells = int((self.cnt > 0).sum())

    # ------------------------------------------------------------------ prune
    def prune(self, now: float | None = None) -> int:
        ys_g, xs_g = np.nonzero(self.cnt > 0)
        if ys_g.size == 0:
            return 0
        wx = xs_g * self.res - self.half
        wy = ys_g * self.res - self.half
        far = (wx - self.pose[0]) ** 2 + (wy - self.pose[1]) ** 2 > self.radius ** 2
        if self.window_mode == 'distance':
            # retention follows travelled distance: a stationary robot keeps
            # its map, while memory still stays bounded with distance.
            far |= (self.travel - self.last_travel[ys_g, xs_g]) > self.window_dist
        elif self.window_mode == 'ticks':
            far |= (self.frames - self.last_tick[ys_g, xs_g]) > self.window_ticks
        elif now is not None and self.window > 0:
            far |= (now - self.last_stamp[ys_g, xs_g]) > self.window
        if np.any(far):
            self.sum_z[ys_g[far], xs_g[far]] = 0.0
            self.cnt[ys_g[far], xs_g[far]] = 0
        self.stats.cells = int((self.cnt > 0).sum())
        return int(far.sum())

    # ------------------------------------------------------------------ query
    def extract(self, pose: np.ndarray, r_max: float) -> np.ndarray:
        """Fused surface points within r_max, in the current body frame."""
        pose = np.asarray(pose, dtype=float)
        ys, xs = np.nonzero(self.cnt > 0)
        if ys.size == 0:
            return np.empty((0, 3))
        wx = xs * self.res - self.half
        wy = ys * self.res - self.half
        d2 = (wx - pose[0]) ** 2 + (wy - pose[1]) ** 2
        m = d2 <= (r_max + 0.8) ** 2
        if not np.any(m):
            return np.empty((0, 3))
        z = self.sum_z[ys[m], xs[m]] / np.maximum(self.cnt[ys[m], xs[m]], 1)
        dx = wx[m] - pose[0]
        dy = wy[m] - pose[1]
        c, s = np.cos(pose[3]), np.sin(pose[3])
        bx = c * dx + s * dy
        by = -s * dx + c * dy
        return np.stack([bx, by, z - pose[2]], axis=1)

    def surface(self):
        """All map cells as (x, y, z) in the map frame (for plotting)."""
        ys, xs = np.nonzero(self.cnt > 0)
        wx = xs * self.res - self.half
        wy = ys * self.res - self.half
        z = self.sum_z[ys, xs] / np.maximum(self.cnt[ys, xs], 1)
        return np.stack([wx, wy, z], axis=1)

    def clear(self) -> None:
        """清空所有格子。**不重新绑定 pose 的情况下会把调用者的位姿一起清零。**

        以前这里写的是 ``self.pose[:] = 0.0``（原地写）。而 ``a3d_node`` 里
        ``self.pose = np.asarray(pose)`` 与 ``self.map.pose`` 可能是**同一个
        ndarray**，于是 ``map.clear()`` 会静默把节点的位姿也清成 (0,0) ——
        2026-11-30 实测：自愈清图瞬间位姿 (-9.48,-8.09) → (0,0)，
        ``dist`` 从 4.05 m 跳到 15.36 m（= |goal|），之后再也靠近不了目标。

        现在改成重新绑定：即使外部还持有旧引用，本对象也不再改它。
        调用方仍需自己保存位姿（见 ``a3d_node._start_recovery``）。
        """
        self.sum_z.fill(0.0)
        self.cnt.fill(0)
        self.last_stamp.fill(0.0)
        self.last_travel.fill(0.0)
        self.last_tick.fill(0)
        self.pose = np.zeros(4)      # 重新绑定，不再原地清零（见 docstring）
        self.last_odom = None
        self.travel = 0.0
        self.frames = 0
        self.stats = MapStats()
