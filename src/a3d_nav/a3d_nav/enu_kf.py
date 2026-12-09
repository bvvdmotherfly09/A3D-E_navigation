"""ENU-frame EKF: 车体增量 -> 预测, GNSS 位置 -> 观测.

State
-----
``x = [E, N, psi]``（可选第四个状态 ``s``：里程计尺度）

* ``E, N`` : base_link position in the GNSS ENU frame [m]
* ``psi``  : yaw of the odometry (``odom``) frame relative to ENU, i.e.
  ``yaw_enu = yaw_map + psi``.  The state stores the *frame* rotation, not the
  body yaw; this makes the prediction rotate frame-local increments directly.
* ``s``   : 每帧平移增量的尺度因子（``enable_scale``）。履带的轮径/打滑/齿距
  误差会整体放大或缩小里程，只有 GNSS 能观测到，所以做成状态。

Prediction 用的是同一时间窗内的**增量** ``(dx, dy, dpsi)``，它来自
「履带编码器位移 + 陀螺积分航向」（V3 里由 ``a3d_odom`` 合成到
``/a3d/body_odom``；V2 是 FAST-LIO 的帧间增量）。它刻意不用绝对位姿：
绝对位姿里已经含了要修掉的漂移。

GNSS 是位置观测，默认 0.2 Hz（每 5 s 一次）取**窗口内均值**：
均值把单点 GNSS 的 1–2 m 噪声压到 1/sqrt(N)，代价是观测时刻比当前时刻晚
约 2.5 s —— 所以更新的新息要对着「那个时刻的预测位置」算（``ref_e/ref_n``），
否则车一走，滤波器会把「这段时间该走的路」当成偏差积进状态。

更新前用 2D 卡方门控挡掉多径跳变（10 m 级），但**连续被拒**不代表 GNSS 错，
更可能是滤波器过度自信：每拒一次就放大位置方差（``inflate_position``），
连续拒满 ``reanchor_streak`` 次就直接以 GNSS 为准重锚（``reanchor``）。
2026-12-09 实测：没有这两步时，过程噪声给小了会让 GNSS 永久进不来，
位姿退化成纯航位推算，PC 上看到的就是"里程计尺度不对"。
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .gnss_align import wrap_angle


@dataclass
class EnuEkfParams:
    # ---- 状态：[E, N, psi]（+ s：里程计尺度，可选第四个状态）-----------------
    # ``s`` 乘在每一帧的平移增量上。履带里程计的尺度误差（轮径/打滑/齿距）是
    # 真实存在的，且只有 GNSS 能观测到它，所以做成状态而不是常量。
    enable_scale: bool = True
    # 过程噪声：不信任"里程计增量"到什么程度。
    # 2026-12-09 实测教训：sigma_trans=0.02 时 P 小到 ±2 cm，航向误差攒出来的
    # 0.3 m 偏差全被 9.21 的卡方门当"离群点"拒掉，GNSS 从此**永远**进不来，
    # 位姿退化成纯航位推算 → PC 上看到的就是"里程计尺度不对"。
    # 现在按「每帧 5 cm + 5% 行程」给，和实测的车体增量误差同量级。
    sigma_trans: float = 0.05          # [m] 每帧的常数项
    sigma_trans_rel: float = 0.05      # 相对行程的比例项
    sigma_yaw_deg: float = 0.05        # [deg] 每帧的 map 帧漂移
    sigma_scale: float = 0.004         # 尺度随机游走（每帧）
    min_scale: float = 0.60            # 尺度硬边界，防止它吃掉航向误差
    max_scale: float = 1.60
    scale_min_travel: float = 1.0      # [m] 走了这么远才允许尺度动
    # Measurement noise fallback when NavSatFix has no covariance.
    sigma_gnss: float = 1.50           # [m]
    min_sigma_gnss: float = 0.30       # [m] never trust a fix more than this
    # Innovation gate: 2D chi-square, 99% = 9.21; 3-sigma ~ 11.8.
    gate_chi2: float = 9.21
    # Initial uncertainty.
    init_pos_var: float = 25.0         # (5 m)^2
    init_yaw_var: float = math.radians(10.0) ** 2
    init_scale_var: float = 0.05 ** 2
    # Reject a LIO increment that is physically impossible; it is usually a
    # FAST-LIO relocalisation jump, not motion.
    max_lio_step: float = 0.50         # [m] per frame
    max_lio_dpsi: float = 0.60         # [rad] per frame


def zupt_increment(dx: float, dy: float, dpsi: float,
                   cmd_v: float, cmd_w: float,
                   v_eps: float = 0.03, w_eps: float = 0.10):
    """Suppress LIO translation while the tracks only turn in place / stand.

    FAST-LIO's x/y is weakly observable during pure rotation; an escape that
    turns in place for tens of seconds otherwise integrates metres of false
    translation.  The yaw increment stays, because it is observable.

    Returns ``(dx, dy, dpsi)``.
    """
    if abs(float(cmd_v)) >= v_eps:
        return dx, dy, dpsi
    if abs(float(cmd_w)) < w_eps:
        return 0.0, 0.0, 0.0      # standstill
    return 0.0, 0.0, dpsi         # rotation-only


def windowed_gnss(hist, now: float, window_s: float = 5.0,
                  agg: str = 'mean', min_fixes: int = 3,
                  max_age: float = 2.0, min_sigma: float = 0.3):
    """把最近 ``window_s`` 秒的 fix 聚合成**一个** GNSS 观测。

    ``hist`` 是 ``(stamp, e, n, sigma)`` 的序列（任意可迭代）。

    返回 ``(stamp_cen, e, n, sigma_eff, n_fix)``，``stamp_cen`` 是窗口内
    各 fix 时间戳的均值 —— 也就是这个观测"代表哪一刻的位置"，延迟观测的
    新息要对着那一刻的预测位置算。返回 ``None`` 表示这一轮不该修正。

    * ``agg='mean'``（默认）：均值，噪声降 1/sqrt(N)；
      ``agg='median'`` 抗离群，但效率只有 0.8 倍，sigma 按 1.253 补。
    * 窗口内点数 < ``min_fixes``、或最新 fix 比 ``now`` 早超过 ``max_age``
      都不修正 —— 宁可不修，也不要拿很旧的观测去纠正当下的位姿。
    """
    hist = list(hist)
    if not hist:
        return None
    # 只用「已经发生」的 fix（stamp <= now）：离线回放时 hist 里可能是整段 bag
    # 的 fix，不能拿未来的观测做修正；顺带容忍轻微乱序。
    past = [h for h in hist if float(h[0]) <= float(now) + 1e-6]
    if not past:
        return None
    t0 = float(now) - max(0.5, float(window_s))
    win = [h for h in past if float(h[0]) >= t0]
    if len(win) < max(1, int(min_fixes)):
        return None
    if abs(float(now) - float(past[-1][0])) > max(0.05, float(max_age)):
        return None
    arr = np.asarray([(h[1], h[2]) for h in win], dtype=float)
    if agg == 'median':
        e = float(np.median(arr[:, 0]))
        n = float(np.median(arr[:, 1]))
        eff = 1.253
    else:
        e = float(arr[:, 0].mean())
        n = float(arr[:, 1].mean())
        eff = 1.0
    sig = float(np.median([h[3] for h in win]))
    nfix = len(win)
    sig_eff = max(float(min_sigma), eff * sig / math.sqrt(max(1, nfix)))
    cen = float(np.mean([float(h[0]) for h in win]))
    return cen, e, n, sig_eff, nfix

class EnuEkf:
    """Small, dependency-free EKF: 车体增量预测 + GNSS 位置观测。"""

    def __init__(self, params: EnuEkfParams | None = None) -> None:
        self.p = params or EnuEkfParams()
        self.n = 4 if self.p.enable_scale else 3
        self.x = np.zeros(self.n, dtype=float)
        self.x[2] = 0.0
        if self.n == 4:
            self.x[3] = 1.0                  # 尺度初值 = 1（完全信里程计）
        self.P = np.eye(self.n, dtype=float)
        self.initialized = False
        self.reject_streak = 0
        self.accept_count = 0
        self.last_d2 = float('nan')
        self.travelled = 0.0                 # 累积行程，用于放开尺度状态

    # ------------------------------------------------------------------ state
    def initialize(self, e: float, n: float, psi: float = 0.0) -> None:
        self.x = np.zeros(self.n, dtype=float)
        self.x[0] = float(e)
        self.x[1] = float(n)
        self.x[2] = wrap_angle(psi)
        if self.n == 4:
            self.x[3] = 1.0
        self.P = np.diag([self.p.init_pos_var, self.p.init_pos_var,
                          self.p.init_yaw_var]
                         + ([self.p.init_scale_var] if self.n == 4 else [])
                         ).astype(float)
        self.initialized = True
        self.reject_streak = 0
        self.accept_count = 0
        self.travelled = 0.0

    def set_psi(self, psi: float, var: float | None = None) -> None:
        if not self.initialized:
            return
        self.x[2] = wrap_angle(psi)
        if var is not None:
            self.P[2, 2] = max(float(var), 1e-6)

    def set_position(self, e: float, n: float) -> None:
        if not self.initialized:
            return
        self.x[0] = float(e)
        self.x[1] = float(n)

    def reanchor(self, e: float, n: float) -> None:
        """Accept a persistent new GNSS offset as a new position anchor.

        Yaw is kept (it is observable from motion, not from a single position),
        while position covariance is inflated so the next fixes pull it in
        smoothly instead of teleporting.
        """
        if not self.initialized:
            self.initialize(e, n)
            return
        self.x[0] = float(e)
        self.x[1] = float(n)
        self.P[0, 0] = self.P[1, 1] = max(self.p.init_pos_var, 4.0)
        self.P[0, 1] = self.P[1, 0] = 0.0
        self.reject_streak = 0
        self.accept_count += 1

    def inflate_position(self, factor: float = 4.0) -> None:
        """放大位置方差，让下一次 GNSS 观测有机会通过卡方门。

        连续被拒不等于"GNSS 错了"——更常见的是滤波器过度自信（过程噪声给小了）。
        每拒一次就把位置方差放大一点，相当于承认"我不知道自己在哪"，
        这样即使中间判错了，几轮之后也能重新锁上，不会永久退化成航位推算。
        """
        if not self.initialized:
            return
        f = max(1.0, float(factor))
        self.P[0, 0] *= f
        self.P[1, 1] *= f
        self.P[0, 1] = self.P[1, 0] = 0.0

    # -------------------------------------------------------------- prediction
    def predict(self, dx: float, dy: float, dpsi: float = 0.0,
                dt: float = 0.1) -> bool:
        """Propagate with one body-frame increment.  False = rejected jump.

        ``(dx, dy)`` 是车体系（= odom 系，因为 odom 从零开始且和车体对齐）
        的位移增量，``dpsi`` 是同一时间窗内的车体转角。两者来自
        「履带编码器位移 + 陀螺积分航向」（``a3d_odom`` 的 ``/a3d/body_odom``）。
        """
        if not self.initialized:
            return False
        if not all(math.isfinite(v) for v in (dx, dy, dpsi, dt)):
            return False
        dist = math.hypot(dx, dy)
        if dist > self.p.max_lio_step or abs(dpsi) > self.p.max_lio_dpsi:
            return False

        psi = float(self.x[2])
        c, s = math.cos(psi), math.sin(psi)
        scale = float(self.x[3]) if self.n == 4 else 1.0
        de = scale * (c * dx - s * dy)
        dn = scale * (s * dx + c * dy)

        # Jacobian of the ENU prediction w.r.t. (E, N, psi[, scale]).
        F = np.eye(self.n, dtype=float)
        F[0, 2] = scale * (-s * dx - c * dy)
        F[1, 2] = scale * (c * dx - s * dy)
        if self.n == 4:
            F[0, 3] = c * dx - s * dy
            F[1, 3] = s * dx + c * dy

        self.x[0] += de
        self.x[1] += dn
        # ``psi`` is the map->ENU *frame* rotation, not the body yaw.  A body
        # rotation (dpsi) does not rotate the map frame, so it must NOT be
        # added here; global yaw is composed later as yaw_map + psi.
        self.x[2] = wrap_angle(psi)
        if self.n == 4:
            # 尺度只在真的走了路之后才允许动；静止时它的雅可比是 0，
            # 但随机游走噪声会让它慢慢爬，所以干脆冻住。
            self.travelled += dist
            if self.travelled >= self.p.scale_min_travel:
                self.x[3] = min(self.p.max_scale,
                                max(self.p.min_scale, float(self.x[3])))

        # Process noise scales with the travelled distance and the frame time.
        q_pos = (self.p.sigma_trans + self.p.sigma_trans_rel * dist) ** 2
        q_yaw = math.radians(self.p.sigma_yaw_deg) ** 2
        scale_f = max(1.0, float(dt) / 0.1)
        q = [q_pos * scale_f, q_pos * scale_f, q_yaw * scale_f]
        if self.n == 4:
            moving = self.travelled >= self.p.scale_min_travel and dist > 1e-4
            q.append((self.p.sigma_scale ** 2) * scale_f * (1.0 if moving else 0.0))
        self.P = F @ self.P @ F.T + np.diag(q)
        return True

    # ------------------------------------------------------------------ update
    def gnss_sigma(self, covariance_xx: float, covariance_yy: float) -> float:
        """Pick a measurement sigma from NavSatFix covariance, or the fallback."""
        vals = []
        for v in (covariance_xx, covariance_yy):
            try:
                f = float(v)
            except (TypeError, ValueError):
                continue
            if math.isfinite(f) and f > 0.0:
                vals.append(f)
        if vals:
            return max(self.p.min_sigma_gnss,
                       min(10.0, math.sqrt(max(vals))))
        return max(self.p.min_sigma_gnss, float(self.p.sigma_gnss))

    def update_gnss(self, e: float, n: float, sigma: float,
                    allow_yaw: bool = True,
                    ref_e: float | None = None,
                    ref_n: float | None = None) -> tuple[float, bool]:
        """Gated position update.  Returns ``(mahalanobis_d2, accepted)``.

        ``allow_yaw=False`` freezes the map->ENU yaw during the update.  A GNSS
        position fix only observes the frame rotation through the direction of
        motion, so on a straight segment the cross-covariance would otherwise
        let noise slowly rotate the global frame.  The node enables yaw updates
        only after enough recent turning.

        ``ref_e/ref_n`` = 观测所对应的**预测位置**（不是当前状态）。GNSS 观测是
        过去 5 s 的均值，本来就"晚"了约 2.5 s；如果不给这个参考点，滤波器会把
        「这段时间走的路」当成偏差积进状态里，车越快偏得越多。给了之后新息
        ``y = z - ref``，更新仍作用在当前状态上（延迟观测的一阶近似）。
        """
        if not self.initialized:
            self.initialize(e, n)
            return 0.0, True
        if not (math.isfinite(e) and math.isfinite(n)):
            return float('inf'), False

        sigma = max(self.p.min_sigma_gnss, min(10.0, float(sigma)))
        H = np.zeros((2, self.n), dtype=float)
        H[0, 0] = H[1, 1] = 1.0
        R = np.diag([sigma ** 2, sigma ** 2])
        re_ = self.x[0] if ref_e is None else float(ref_e)
        rn_ = self.x[1] if ref_n is None else float(ref_n)
        y = np.array([float(e) - re_, float(n) - rn_])
        S = H @ self.P @ H.T + R
        try:
            S_inv = np.linalg.inv(S)
        except np.linalg.LinAlgError:
            return float('inf'), False
        d2 = float(y @ S_inv @ y)
        self.last_d2 = d2
        if d2 > self.p.gate_chi2:
            self.reject_streak += 1
            return d2, False

        K = self.P @ H.T @ S_inv
        if not allow_yaw:
            K[2, :] = 0.0
        self.x = self.x + K @ y
        self.x[2] = wrap_angle(self.x[2])
        if self.n == 4:
            self.x[3] = min(self.p.max_scale,
                            max(self.p.min_scale, float(self.x[3])))
        # Joseph form keeps P symmetric positive definite.
        IKH = np.eye(self.n) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        self.reject_streak = 0
        self.accept_count += 1
        return d2, True

    # -------------------------------------------------------------- transforms
    def transform_map_pose(self, x_map: float, y_map: float,
                           yaw_map: float | None = None
                           ) -> tuple[float, float, float]:
        """Return ``(psi, tx, ty)`` such that p_enu = R(psi) p_map + t."""
        psi = wrap_angle(float(self.x[2]))
        c, s = math.cos(psi), math.sin(psi)
        tx = float(self.x[0]) - c * x_map + s * y_map
        ty = float(self.x[1]) - s * x_map - c * y_map
        return psi, tx, ty

    def map_to_enu(self, x_map, y_map, yaw_map):
        """Transform one map-frame pose into ENU."""
        psi, tx, ty = self.transform_map_pose(x_map, y_map, yaw_map)
        c, s = math.cos(psi), math.sin(psi)
        return (c * x_map - s * y_map + tx,
                s * x_map + c * y_map + ty,
                wrap_angle(yaw_map + psi))

    @property
    def position(self) -> np.ndarray:
        return self.x[:2].copy()

    @property
    def psi(self) -> float:
        return float(self.x[2])

    @property
    def pos_sigma(self) -> float:
        return float(math.sqrt(max(0.0, 0.5 * (self.P[0, 0] + self.P[1, 1]))))

    @property
    def odom_scale(self) -> float:
        """估计的里程计尺度（1.0 = 完全信编码器）。"""
        return float(self.x[3]) if self.n == 4 else 1.0

    @property
    def scale_sigma(self) -> float:
        return float(math.sqrt(max(0.0, self.P[3, 3]))) if self.n == 4 else 0.0
