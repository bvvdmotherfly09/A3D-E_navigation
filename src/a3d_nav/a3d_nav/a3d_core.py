"""Core A3D (Agoraphilic-3D) free-space attractive-field computation.

Pure NumPy, no ROS dependencies, so it can be unit-tested and reused.

Conventions
-----------
* Input points are expressed in a gravity-aligned robot frame:
  x forward, y left, z up, origin at `base_link`.
* Sectors are indexed i = 0..N-1; sector i points along
  alpha_i = i * 2*pi/N measured from +x (counter-clockwise).
* Inside sector i, points are expressed as (lateral, radial, z):
      lateral = -sin(alpha) * x + cos(alpha) * y
      radial  =  cos(alpha) * x + sin(alpha) * y
  The sector corridor is |lateral| <= R_w / 2, matching the paper's
  rectangular (non-polar) SS-Map corridors.
* The A3D paper defines theta_R = atan2(F_x, F_y) because its sectors are
  aligned with +Y; here sectors are aligned with +X, hence
  theta_R = atan2(F_y, F_x).  Both are consistent with their own frame.
"""

import math
from dataclasses import dataclass, field

import numpy as np


# --------------------------------------------------------------------------- #
# Parameters
# --------------------------------------------------------------------------- #
@dataclass
class A3DParams:
    n_sectors: int = 24
    robot_width: float = 0.57          # path width R_w = 3 x 190 mm chassis [m]
    robot_length: float = 0.28         # measured chassis length [m]
    r_min: float = 1.0                 # lidar 195 mm high / 5 deg tilt [m]
    r_max: float = 6.0                 # A3D potential-field radius; local SLAM stays R=15 m
    cell_size: float = 1.0             # radial cell length [m]

    # Asymmetric gravity-frame stability limits.  pitch > 0 = terrain rises
    # along +radial (uphill / 仰角); pitch < 0 = downhill / 俯角.
    r_pitch_up_deg: float = 20.0       # max uphill pitch
    r_pitch_down_deg: float = 12.0     # max downhill pitch (absolute)
    r_roll_deg: float = 10.0           # roll limit [-10, +10] deg

    min_points: int = 6                # minimum points for a plane fit
    max_cell_height_range: float = 0.45  # [m] vertical spread -> obstacle

    slope_mode: str = 'directional'    # 'directional' (thesis) | 'literal' (paper)
    steering_mode: str = 'sigmoid'     # 'sigmoid' | 'triangle' | 'squared' | 'paper'
    # Goal-attraction landscape.  Both the floor and the peak are raised:
    # the goal sector is strongly weighted, off-goal sectors retain a
    # nonzero attraction so a local terrain dip cannot make F_R collapse.
    lambda_min: float = 0.20
    lambda_max: float = 2.00
    sigmoid_k: float = 1.2             # logistic steepness per sector
    sigmoid_center_frac: float = 0.06  # 0.5 point at ~1.4 sectors for N=24
    # Hard traversability gate.  A path is selectable only if the nearest cell
    # is observed and flat, at least min_path_cells cells are observed, and
    # every observed cell has flatness=cos(pitch)*cos(roll) >= threshold.
    # pitches/rolls are absolute gravity-frame slopes (the cloud is levelled).
    flatness_threshold: float = 0.92
    # Hard goal-direction envelope [rad]: candidate paths farther than this
    # from the goal bearing are not selectable (prevents 180/-60 deg free paths).
    goal_envelope: float = 0.0
    min_path_cells: int = 2
    require_near_cell: bool = False
    h_mode: str = 'valid_mean'         # 'valid_mean' (visible cells) | 'paper'

    # DBSCAN occlusion filtering (paper module 2).  Works on the fused local
    # map points (dense), not on a single sparse Livox frame.
    dbscan_enabled: bool = False
    dbscan_eps: float = 0.35           # [m] neighbourhood radius on (lateral, radial)
    dbscan_min_samples: int = 3
    gap_threshold: float = 0.40        # [m] max forward gap between clusters

    @property
    def n_cells(self) -> int:
        return max(1, int(np.ceil((self.r_max - self.r_min) / self.cell_size)))

    @property
    def sector_angle(self) -> float:
        return 2.0 * np.pi / self.n_sectors


@dataclass
class A3DResult:
    angles: np.ndarray                 # (N,) sector direction [rad]
    h: np.ndarray                      # (N,) free-space coefficient
    ti: np.ndarray                     # (N,M) terrain free-space index
    pa: np.ndarray                     # (N,M) pitch slopes [rad]
    ra: np.ndarray                     # (N,M) roll slopes [rad]
    counts: np.ndarray                 # (N,M) points per cell
    lam: np.ndarray                    # (N,) steering factor
    attraction: np.ndarray             # (N,) lambda_i * h_i^2
    flatness: np.ndarray               # (N,) min cell flatness on the path
    candidates: np.ndarray             # (N,) traversability hard gate
    first_bad: np.ndarray              # (N,) first non-traversable cell index
    best_path: int                     # selected max-attraction path (-1 none)
    force: np.ndarray                  # (2,) resultant attractive force (candidates)
    sf_total: float                    # normalising force magnitude
    v_ratio: float                     # ||F_R|| / SF_total  in [0,1]
    theta: float                       # heading of the resultant force [rad]
    i_goal: int                        # sector aligned with the goal
    goal_bearing: float                # goal bearing in the level frame [rad]
    n_valid_cells: int = 0
    sector_debug: list = field(default_factory=list)
    cell_debug: dict = field(default_factory=dict)


# --------------------------------------------------------------------------- #
# Rotations / leveling
# --------------------------------------------------------------------------- #
def quat_is_identity(q, tol: float = 0.05) -> bool:
    """四元数是否"没在转"（≈ 单位四元数）。

    Livox Mid-360 的 IMU **不提供姿态**：``/livox/imu`` 的 ``orientation``
    恒为 (0,0,0,1)、``orientation_covariance`` 全 0。如果直接拿它算航向就永远是 0，
    地图会在机器人转弯时按"没转"插入点云（2026-11-29 室外实测：机器人转了
    360°，而地图 pose 的 yaw 全程 0.0°）。
    """
    if q is None:
        return True
    x, y, z, w = (float(v) for v in q)
    return (abs(x) + abs(y) + abs(z)) <= tol and abs(abs(w) - 1.0) <= tol


def pick_yaw(imu_q, odom_yaw: float, source: str = 'auto') -> float:
    """挑一个可用的航向。

    * ``source='odom'``：总是用 /odom 的 yaw（陀螺积分，推荐实车）；
    * ``source='imu'``：总是用 IMU 四元数；
    * ``source='auto'``（默认）：IMU 姿态恒为单位四元数（Livox 就是这样）时
      退回 /odom，否则用 IMU。
    """
    src = str(source or 'auto').lower()
    if src == 'odom':
        return float(odom_yaw)
    if src == 'imu':
        return float(quat_yaw_of(imu_q)) if imu_q is not None else float(odom_yaw)
    if imu_q is None or quat_is_identity(imu_q):
        return float(odom_yaw)
    return float(quat_yaw_of(imu_q))


def quat_yaw_of(q) -> float:
    """Yaw from a quaternion (x, y, z, w)."""
    x, y, z, w = (float(v) for v in q)
    return float(np.arctan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z)))


def quat_to_matrix(x: float, y: float, z: float, w: float) -> np.ndarray:
    """Quaternion (x, y, z, w) -> 3x3 rotation matrix."""
    n = np.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-9:
        return np.eye(3)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def align_up_to_z(up: np.ndarray) -> np.ndarray:
    """Minimal rotation mapping `up` to +Z (Rodrigues).  Yaw is preserved."""
    up = np.asarray(up, dtype=float)
    norm = np.linalg.norm(up)
    if norm < 1e-9:
        return np.eye(3)
    up = up / norm
    target = np.array([0.0, 0.0, 1.0])
    v = np.cross(up, target)
    c = float(np.dot(up, target))
    if np.linalg.norm(v) < 1e-9:
        if c > 0:
            return np.eye(3)
        return np.diag([1.0, -1.0, -1.0])
    vx = np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])
    return np.eye(3) + vx + vx @ vx * ((1.0 - c) / float(np.dot(v, v)))


def level_points(points: np.ndarray, up: np.ndarray) -> np.ndarray:
    """Rotate points so that `up` (in the same frame) becomes +Z."""
    R = align_up_to_z(up)
    return (R @ np.asarray(points, dtype=float).T).T


def up_from_imu_quaternion(qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Gravity-up direction in the robot frame from the IMU orientation.

    gz-sim's IMU orientation is expressed relative to its initial pose; if the
    robot starts level, R^T * [0,0,1] is the body-frame up vector.
    """
    R = quat_to_matrix(qx, qy, qz, qw)
    up = R.T @ np.array([0.0, 0.0, 1.0])
    return up / max(np.linalg.norm(up), 1e-9)


def smooth_up(acc: np.ndarray, prev: np.ndarray | None, dt: float,
              tau: float) -> np.ndarray | None:
    """加速度计重力方向的一阶低通（M2）。返回**单位向量**，`acc` 无效返回 prev。

    为什么必须低通（2026-11-30 实车实测）：

    加速度计测的是「重力 + 运动加速度」。履带一颠簸方向就偏几度，而
    ``a3d_node._gravity_up()`` 以前直接拿瞬时值做水平化，于是**每一帧整片点云
    被拧歪一个不同的角度**。这个角度误差在 r 米处直接变成 ``r·σ`` 的高程误差，
    同一片地面在不同帧被写进地图时 z 就差得很多。

    实测数据（`bags/a3d_20261130_122621`）：

    * 加速度计倾角抖动：pitch 1 s 窗 std **2.64°**、roll **3.43°**（合成 4.33°）；
    * 真实融合地图逐格 ``|Δz|`` 随距离**线性**增长（1–2 m: 0.063 → 6–9 m: 0.432 m），
      反解出角度误差 **2.4–2.6°** —— 与上面的抖动完全对得上，说明"地图糊开"
      的主因就是这个角度误差，而不是融合策略；
    * 只按"抖动"算，τ=1.0 s 可把倾角抖动从 4.33° 压到 **0.72°**（6×）；
    * 但在真实 bag 上做端到端 A/B（看地图每格 z 的跨帧 σ），最优并不在长 τ：
      τ=0.1→2.2×、**0.2→3.07×**、**0.3→3.05×**、0.5→2.50×、1.0→2.02×、3.0→1.56×。
      原因是 τ 太长会**滞后真实的俯仰变化**（车在不平地面是真的在俯仰的），
      滞后本身就是误差。所以要选 0.2–0.3 s，而不是"越大越好"。

    Parameters
    ----------
    acc : 加速度计原始读数（任意量纲；内部会归一化，并处理 z 方向）
    prev : 上一次的输出（单位向量），首次传 None
    dt : 距上一次的时间间隔 [s]
    tau : 时间常数 [s]；``<= 0`` 表示关闭低通（复现旧行为）

    Notes
    -----
    用一阶 IIR（EMA）+ 重新归一化。归一化保证输出仍是单位向量，
    否则限幅/夹角计算会漂。``dt`` 应取**IMU 实际采样间隔**（200 Hz → 5 ms），
    不是在雷达帧率上算，否则时间常数的物理含义会差 20 倍。
    """
    if acc is None:
        return prev
    a = np.asarray(acc, dtype=float)
    if not np.all(np.isfinite(a)):
        return prev
    if a[2] < 0.0:          # gz 上报比力，水平时 +z；这里统一成"朝上"
        a = -a
    n = float(np.linalg.norm(a))
    if n < 1e-6:
        return prev
    u = a / n
    if tau <= 0.0 or prev is None:
        return u
    dt = float(dt)
    if not np.isfinite(dt) or dt <= 0.0 or dt > 0.5:
        # 时间戳异常或中断太久：直接以新观测重启，别把旧值拖进来
        return u
    alpha = dt / (tau + dt)
    f = (1.0 - alpha) * np.asarray(prev, dtype=float) + alpha * u
    nf = float(np.linalg.norm(f))
    if nf < 1e-9:
        return u
    return f / nf


# --------------------------------------------------------------------------- #
# Terrain analysis
# --------------------------------------------------------------------------- #
def fit_plane_normal(points: np.ndarray) -> np.ndarray:
    """SVD least-squares plane normal (smallest singular vector)."""
    p = points - points.mean(axis=0)
    _, _, vt = np.linalg.svd(p, full_matrices=False)
    n = vt[-1]
    if n[2] < 0.0:
        n = -n
    return n


def slopes_from_normal(n: np.ndarray, mode: str = 'directional') -> tuple[float, float]:
    """Pitch/roll slopes in the sector frame (lateral, radial, z)."""
    if mode == 'literal':  # paper's literal equations (kept for the E1 comparison)
        pitch = np.arccos(np.clip(n[1], -1.0, 1.0))
        roll = np.arccos(np.clip(n[2], -1.0, 1.0))
        return float(pitch), float(roll)
    # Sector frame: x=lateral, y=radial, z=gravity-up.  A terrain rising
    # along +radial has n_y<0; define positive pitch = uphill.  A terrain
    # rising along +lateral has n_x<0; positive roll = that side.
    pitch = float(np.arctan2(-n[1], n[2]))
    roll = float(np.arctan2(-n[0], n[2]))
    return pitch, roll


def tfsi(pitch: float, roll: float, r_pitch_up: float,
         r_pitch_down: float, r_roll: float) -> float:
    """Terrain Free Space Index with asymmetric pitch limits.

    pitch > 0 is uphill (仰角, max +20 deg); pitch < 0 is downhill (俯角,
    max -12 deg).  roll is limited symmetrically to +/-10 deg.  Any cell
    outside the corresponding limit returns 0 (non-traversable).
    """
    if pitch >= 0.0:
        if pitch > r_pitch_up:
            return 0.0
        pi = 1.0 - pitch / max(r_pitch_up, 1e-9)
    else:
        if -pitch > r_pitch_down:
            return 0.0
        pi = 1.0 - (-pitch) / max(r_pitch_down, 1e-9)
    if abs(roll) > r_roll:
        return 0.0
    ri = 1.0 - abs(roll) / max(r_roll, 1e-9)
    return max(0.0, pi) * max(0.0, ri)


def sector_index(bearing: float, n_sectors: int) -> int:
    """Nearest sector index for a bearing in the level frame."""
    step = 2.0 * np.pi / n_sectors
    return int(np.round(bearing / step)) % n_sectors


def steering_weights(n_sectors: int, i_goal: int, mode: str = 'sigmoid',
                     lambda_min: float = 0.20, lambda_max: float = 2.00,
                     sigmoid_k: float = 1.2,
                     sigmoid_center_frac: float = 0.06) -> np.ndarray:
    """Steering factor lambda_i (Eq. 24 variant).

    'sigmoid' : concentrated logistic peak at the goal, with raised floor and
                ceiling [lambda_min, lambda_max]; this is the current mode.
    'triangle': max(0, 1 - 2/N * d_cyc)
    'squared' : triangle squared
    'paper'   : literal piecewise-linear, not wrapped (may be negative)
    """
    i = np.arange(n_sectors)
    d_raw = np.abs(i - (i_goal % n_sectors))
    if mode == 'paper':
        return 1.0 - 2.0 * d_raw / n_sectors
    d = np.minimum(d_raw, n_sectors - d_raw)
    if mode == 'sigmoid':
        d0 = max(1.0, sigmoid_center_frac * n_sectors)
        raw = 1.0 / (1.0 + np.exp(sigmoid_k * (d - d0)))
        raw0 = 1.0 / (1.0 + np.exp(-sigmoid_k * d0))
        w = np.clip(raw / max(raw0, 1e-9), 0.0, 1.0)
        return lambda_min + (lambda_max - lambda_min) * w
    tri = np.maximum(0.0, 1.0 - 2.0 * d / n_sectors)
    if mode == 'squared':
        return tri ** 2
    return tri


# --------------------------------------------------------------------------- #
# DBSCAN occlusion filtering (paper module 2)
# --------------------------------------------------------------------------- #
def dbscan_2d(points: np.ndarray, eps: float, min_samples: int) -> np.ndarray:
    """Minimal DBSCAN for small 2D point sets (no external dependency).

    Returns one label per point; -1 means noise.
    """
    n = len(points)
    labels = np.full(n, -1, dtype=int)
    if n == 0:
        return labels
    d2 = ((points[:, None, :] - points[None, :, :]) ** 2).sum(axis=2)
    neigh = d2 <= eps * eps
    core = neigh.sum(axis=1) >= min_samples
    cluster = 0
    for i in range(n):
        if labels[i] != -1 or not core[i]:
            continue
        labels[i] = cluster
        stack = [i]
        while stack:
            j = stack.pop()
            for k in np.nonzero(neigh[j])[0]:
                if labels[k] == -1:
                    labels[k] = cluster
                    if core[k]:
                        stack.append(k)
        cluster += 1
    return labels


def occlusion_filter(lateral: np.ndarray, radial: np.ndarray,
                     params: A3DParams):
    """Cluster a sector corridor and drop everything beyond a large gap.

    Clusters are ordered by their maximum radial extent; the first forward gap
    larger than `gap_threshold` truncates the sector (paper Eqs. 9-11).
    """
    pts = np.stack([lateral, radial], axis=1)
    labels = dbscan_2d(pts, params.dbscan_eps, params.dbscan_min_samples)
    clusters = []
    for k in range(labels.max() + 1):
        idx = np.nonzero(labels == k)[0]
        if idx.size:
            clusters.append(idx)
    clusters.sort(key=lambda idx: float(radial[idx].max()))

    kept = []
    prev = None
    broken = False
    for idx in clusters:
        if prev is not None:
            gap = float(radial[idx].min() - radial[prev].max())
            if gap > params.gap_threshold:
                broken = True
                break
        kept.append(idx)
        prev = idx

    keep = np.zeros(len(radial), dtype=bool)
    for idx in kept:
        keep[idx] = True
    # noise points are kept only in front of the last retained cluster
    if kept:
        r_max = float(radial[np.concatenate(kept)].max())
        keep |= (labels == -1) & (radial <= r_max)
    info = [{
        'label': int(k),
        'n': int(idx.size),
        'r_min': float(radial[idx].min()),
        'r_max': float(radial[idx].max()),
        'kept': any(idx is j or np.array_equal(idx, j) for j in kept),
    } for k, idx in enumerate(clusters)]
    info.sort(key=lambda d: d['r_min'])
    return keep, labels, info, broken


# --------------------------------------------------------------------------- #
# Full pipeline
# --------------------------------------------------------------------------- #
def evaluate(points: np.ndarray, params: A3DParams, goal_bearing: float,
             collect_debug: bool = False) -> A3DResult:
    """Run one A3D planning cycle.

    Parameters
    ----------
    points : (P,3) array in the gravity-aligned robot frame.
    goal_bearing : target bearing in the same frame [rad].
    """
    pts = np.asarray(points, dtype=float)
    n, m = params.n_sectors, params.n_cells
    angles = np.arange(n) * params.sector_angle
    ca, sa = np.cos(angles)[:, None], np.sin(angles)[:, None]

    lat = ca * pts[None, :, 1] - sa * pts[None, :, 0]     # (N,P)
    rad = ca * pts[None, :, 0] + sa * pts[None, :, 1]
    zz = np.broadcast_to(pts[None, :, 2], (n, pts.shape[0]))

    ti = np.zeros((n, m))
    pa = np.full((n, m), np.nan)
    ra = np.full((n, m), np.nan)
    counts = np.zeros((n, m), dtype=int)
    sector_debug = []
    cell_debug = {}
    sector_debug_by_index = {}

    half_w = 0.5 * params.robot_width
    r0 = params.r_min
    cs = params.cell_size
    r_pitch_up = np.radians(params.r_pitch_up_deg)
    r_pitch_down = np.radians(params.r_pitch_down_deg)
    r_roll = np.radians(params.r_roll_deg)

    for i in range(n):
        inside = (np.abs(lat[i]) <= half_w) & (rad[i] >= r0) & (rad[i] <= params.r_max)
        if not np.any(inside):
            continue
        r_i, l_i, z_i = rad[i][inside], lat[i][inside], zz[i][inside]

        keep_mask = np.ones(len(r_i), dtype=bool)
        labels = np.full(len(r_i), -1, dtype=int)
        clusters = []
        gap_found = False
        if params.dbscan_enabled and len(r_i) >= 8:
            keep_mask, labels, clusters, gap_found = occlusion_filter(l_i, r_i, params)
        if collect_debug:
            d = {
                'sector': i,
                'angle': float(angles[i]),
                'lateral': l_i.copy(),
                'radial': r_i.copy(),
                'z': z_i.copy(),
                'labels': labels.copy(),
                'keep': keep_mask.copy(),
                'clusters': clusters,
                'gap_found': bool(gap_found),
                'n_before': int(len(r_i)),
                'n_after': int(keep_mask.sum()),
            }
            sector_debug.append(d)
            sector_debug_by_index[i] = d
        if not np.any(keep_mask):
            continue
        r_i, l_i, z_i = r_i[keep_mask], l_i[keep_mask], z_i[keep_mask]
        for k in range(m):
            lo = r0 + k * cs
            sel = (r_i >= lo) & (r_i < lo + cs)
            cnt = int(sel.sum())
            counts[i, k] = cnt
            if cnt < params.min_points:
                continue
            zk = z_i[sel]
            if float(zk.max() - zk.min()) > params.max_cell_height_range:
                # vertical face / obstacle: treat as non-traversable
                if collect_debug:
                    cell = np.stack([l_i[sel], r_i[sel], zk], axis=1)
                    normal = fit_plane_normal(cell)
                    bp, br = slopes_from_normal(normal, params.slope_mode)
                    cell_debug[(i, k)] = {
                        'sector': i, 'cell': k,
                        'points': cell.copy(), 'normal': normal.copy(),
                        'centroid': cell.mean(axis=0),
                        'pitch': float(bp), 'roll': float(br),
                        'ti': 0.0, 'count': int(len(cell)), 'blocked': True,
                    }
                ti[i, k] = 0.0
                pa[i, k] = np.pi / 2
                ra[i, k] = np.pi / 2
                continue
            cell = np.stack([l_i[sel], r_i[sel], zk], axis=1)
            # robust fit: drop points far from the median height, fit, then
            # refit without points that deviate from the first plane
            med = np.median(zk)
            keep = np.abs(zk - med) <= 0.35
            if keep.sum() < params.min_points:
                continue
            cell = cell[keep]
            normal = fit_plane_normal(cell)
            resid = (cell - cell.mean(axis=0)) @ normal
            mad = np.median(np.abs(resid - np.median(resid))) + 1e-6
            keep2 = np.abs(resid - np.median(resid)) <= 3.0 * mad
            if keep2.sum() >= params.min_points:
                cell = cell[keep2]
                normal = fit_plane_normal(cell)
            pitch, roll = slopes_from_normal(normal, params.slope_mode)
            pa[i, k], ra[i, k] = pitch, roll
            ti[i, k] = tfsi(pitch, roll, r_pitch_up, r_pitch_down, r_roll)
            if collect_debug:
                cell_debug[(i, k)] = {
                    'sector': i, 'cell': k,
                    'points': cell.copy(),
                    'normal': normal.copy(),
                    'centroid': cell.mean(axis=0),
                    'pitch': float(pitch), 'roll': float(roll),
                    'ti': float(ti[i, k]), 'count': int(len(cell)),
                    'blocked': False,
                }

    # Cell truncation.  An observed cell whose TI is zero (pitch/roll/height
    # beyond the asymmetric limits) truncates the path: that cell and ALL FARTHER
    # cells are excluded from h_i, flatness and attraction.  Nearer cells remain
    # usable, so a path can still be followed up to the obstacle.
    observed = counts >= params.min_points
    bad = observed & (ti <= 1e-9)
    first_bad = np.where(bad.any(axis=1), bad.argmax(axis=1), m)
    cell_idx = np.arange(m)[None, :]
    usable = observed & (cell_idx < first_bad[:, None])
    n_usable = usable.sum(axis=1)

    # TFSH over the truncated usable cells only.
    h = np.where(n_usable >= 2,
                 (ti * usable).sum(axis=1) / np.maximum(n_usable, 1), 0.0)

    # Steering factor, TFSF and driving parameters
    i_goal = sector_index(goal_bearing, n)
    lam = steering_weights(n, i_goal, params.steering_mode,
                           params.lambda_min, params.lambda_max,
                           params.sigmoid_k, params.sigmoid_center_frac)
    unit = np.stack([np.cos(angles), np.sin(angles)], axis=1)

    # Absolute gravity-frame flatness over the same truncated usable cells.
    cell_flat = np.zeros((n, m))
    finite = usable & np.isfinite(pa) & np.isfinite(ra)
    cell_flat[finite] = np.clip(
        np.cos(pa[finite]) * np.cos(ra[finite]), 0.0, 1.0)

    flatness = np.zeros(n)
    for i in range(n):
        vv = usable[i]
        if np.any(vv):
            flatness[i] = float(cell_flat[i, vv].mean())
    near_ok = usable[:, 0] & (cell_flat[:, 0] >= params.flatness_threshold)
    candidates = ((flatness >= params.flatness_threshold)
                  & (n_usable >= params.min_path_cells))
    if params.require_near_cell:
        candidates &= near_ok

    # Goal attraction: the sigmoid lambda alone is not enough when a
    # high-free-space path points away from the goal.  Multiply by a positive
    # heading-alignment factor so the selected candidate actually reduces the
    # goal bearing (opposite paths get zero).
    alignment = np.maximum(0.0, np.cos(angles - goal_bearing))
    if params.goal_envelope > 0.0:
        # Hard goal-direction envelope: do not let a free rear/side path
        # (e.g. 180 deg or -60 deg) win just because its cos^2 is large.
        raw = np.asarray(angles, dtype=float) - float(goal_bearing)
        env = np.abs((raw + np.pi) % (2.0 * np.pi) - np.pi)
        candidates &= env <= params.goal_envelope

    attraction = lam * h ** 2 * alignment ** 2
    if np.any(candidates):
        masked = np.where(candidates, attraction, -np.inf)
        best_path = int(np.argmax(masked))
        theta = float(angles[best_path])
        v_ratio = float(np.clip(h[best_path], 0.0, 1.0))
        weighted = (attraction * candidates)[:, None] * unit
        force = weighted.sum(axis=0)
        sf_vec = (lam[candidates, None] * unit[candidates]).sum(axis=0)
        sf_total = float(np.linalg.norm(sf_vec))
    else:
        best_path = -1
        theta = 0.0
        v_ratio = 0.0
        force = np.zeros(2)
        sf_total = 0.0

    for i, d in sector_debug_by_index.items():
        d['flatness'] = float(flatness[i])
        d['candidate'] = bool(candidates[i])
        d['first_bad_cell'] = int(first_bad[i])
        d['n_usable_cells'] = int(n_usable[i])
    for (i, k), d in cell_debug.items():
        d['flatness'] = float(cell_flat[i, k])
        d['usable'] = bool(usable[i, k])

    return A3DResult(
        angles=angles, h=h, ti=ti, pa=pa, ra=ra, counts=counts, lam=lam,
        attraction=attraction, flatness=flatness, candidates=candidates,
        first_bad=first_bad, best_path=best_path, force=force, sf_total=sf_total,
        v_ratio=v_ratio, theta=theta,
        i_goal=i_goal, goal_bearing=goal_bearing,
        n_valid_cells=int(n_usable.sum()),
        sector_debug=sector_debug,
        cell_debug=cell_debug,
    )


# --------------------------------------------------------------------------- #
# Motion adaptation (A3D theta_R / v_R -> track setpoint)
# --------------------------------------------------------------------------- #
def motion_command(err: float, v_ratio: float, v_max: float, v_min: float,
                   turn_in_place: float, lookahead: float, max_yaw_rate: float,
                   vp_distance: float | None = None,
                   vp_bearing: float | None = None,
                   vp_close_dist: float = 3.0,
                   vp_turn_angle: float = math.radians(60.0)) -> tuple[float, float]:
    """Turn the selected free-space direction into (v, w) for the tracks.

    Two additions on top of the plain pure-pursuit law, both aimed at the
    "orbit around the virtual point" failure seen in the concave runs:

    * turn in place when the escape is badly misaligned with its virtual
      point (> ``vp_turn_angle``), using the *virtual point* bearing as the
      target rather than the selected sector;
    * drop the ``v_min`` cruise floor when the virtual point is closer than
      ``vp_close_dist`` so the last metres can be driven slowly.

    ``vp_distance``/``vp_bearing`` are None outside an escape.
    """
    close = vp_distance is not None and vp_distance < float(vp_close_dist)
    misaligned = vp_bearing is not None and abs(vp_bearing) > float(vp_turn_angle)
    aim = float(vp_bearing) if (misaligned and vp_bearing is not None) else float(err)

    if abs(err) > turn_in_place or misaligned:
        w = max(-0.6, min(0.6, 0.8 * aim))
        return 0.0, float(w)

    v = v_max * max(0.0, min(1.0, v_ratio)) * max(0.35, math.cos(err))
    if not close and v_max > 0.0:
        v = max(v, v_min)
    v = min(v, v_max) if v_max > 0.0 else v
    w = 2.0 * v * math.sin(err) / max(lookahead, 0.2)
    return float(v), float(max(-max_yaw_rate, min(max_yaw_rate, w)))
