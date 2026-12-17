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

GNSS 观测有两种形态，由 ``gnss_obs_mode`` 选：

* ``abs``（旧）—— 直接观测**绝对位置**。GNSS 的绝对解里含一个几十秒内基本
  不变的共模偏置（多径/电离层/星历，实测静止 20–55 s 均值漂移 0.2–0.5 m，
  坏的时候 1–4 m），绝对观测把这个偏置整块搬进位姿，于是位姿每修一次就跳
  一次。
* ``delta``（默认，0.05 Hz = 每 20 s）—— 观测两个**窗口均值之差**，也就是
  「这 20 s 走了多少」。共模偏置在差分里相消，剩下的是随机噪声（实测 20 s
  位移残差 0.1–0.3 m）；位移方向还能当长基线来观测帧旋转。代价是绝对位置
  的常数偏置**观测不到**，所以它不进状态，只在 ``pos_abs_var`` 里如实记账。

两种形态都用**窗口内均值**作观测值：均值把单点 GNSS 的噪声压到 1/sqrt(N)，
代价是观测时刻比当前时刻晚约 2.5 s —— 所以新息要对着「那个时刻的预测位置」
算（``ref_e/ref_n`` 或 ``pred_e/pred_n``），否则车一走，滤波器会把「这段时间
该走的路」当成偏差积进状态。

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
    # 增量（位移）观测的随机噪声：**一个窗口均值**的标准差。
    # 两个窗口相减 → 观测噪声方差 = 2 * delta_sigma^2。
    # 实测（2026-12-09 户外，1 Hz receiver）：20–40 s 位移残差 0.1–0.5 m，
    # 主要是偏置在 20 s 内的漂移 + 窗口质心近似误差，白噪声部分只有 cm 级。
    delta_sigma: float = 0.30          # [m]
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


def estimate_frame_psi(d_odom, d_gnss, min_dist: float = 0.0):
    """由一对（里程计位移, GNSS 位移）估计 odom->ENU 的帧旋转 ``psi``。

    ``d_gnss = R(psi) @ d_odom``，所以 ``psi = atan2(d_gnss) - atan2(d_odom)``。

    为什么需要它：``initial_psi`` 是"开机那一刻车头相对东北的方向"，没有磁力计
    就只能靠人现场标定。而**增量观测对帧旋转极其敏感**——走 10 m 时 10° 的
    旋转误差就是 1.7 m 的假位移，会被当成"里程计漂了"整块吃进位姿。所以用
    头一段足够长的位移对把它自动量出来。

    返回 ``None`` 表示这一对样本不可用（位移太短，方向噪声占主导）。
    """
    do = np.asarray(d_odom, dtype=float).reshape(-1)[:2]
    dg = np.asarray(d_gnss, dtype=float).reshape(-1)[:2]
    if not (np.all(np.isfinite(do)) and np.all(np.isfinite(dg))):
        return None
    if (float(np.hypot(*do)) < max(1e-6, float(min_dist))
            or float(np.hypot(*dg)) < 1e-6):
        return None
    psi = math.atan2(float(dg[1]), float(dg[0])) - math.atan2(float(do[1]),
                                                             float(do[0]))
    return wrap_angle(psi)


def rotate_goal_xy(gx: float, gy: float, pivot_x: float, pivot_y: float,
                   dpsi: float):
    """帧旋转变了 ``dpsi`` 之后，把**目标点重新表示**，使它在世界里不动。

    为什么需要：``initial_psi``（odom→ENU 的帧旋转）由"启动朝向协议 + 直行标定"
    决定，标定完成后它会变一个 ``dpsi``。板子手里那个目标（``goal_x/goal_y``）
    是 **ENU 坐标**，帧一转它就会绕**车当前位置**转过去 —— 世界里的目标点就跑了。

    推导：``p_enu(psi) = R(psi)·(p_odom − o) + E``（o = 车当前 odom 位姿，
    E = 车当前 ENU 位置）。让 p_odom 不变、psi 变 dpsi：

        p_new = R(dpsi)·(p_old − E) + E

    也就是绕"车当前 ENU 位置"转 dpsi。返回 ``(gx_new, gy_new)``。
    """
    c, s = math.cos(float(dpsi)), math.sin(float(dpsi))
    rx, ry = float(gx) - float(pivot_x), float(gy) - float(pivot_y)
    return (float(pivot_x) + c * rx - s * ry,
            float(pivot_y) + s * rx + c * ry)


class GnssFixFilter:
    """原始 fix 级门控 + 平滑（纯 Python、无 ROS，可离线复算）。

    为什么要有它（12-10 两段室外 bag 实测）：GNSS 1 Hz 原始相邻位移中位只有
    0.02–0.04 m（很平滑），但偶尔出现**多径/星历跳变**（10 m 级）以及缓慢的
    共模偏置（静止 20–55 s 均值漂移 0.2–1.4 m）。跳变太大的 fix 不应该进
    窗口，也不该进 EKF；合理的 fix 先做一阶平滑再交出去。

    * ``max_step``：单条 fix 相对**上一条已接受的 fix** 的最大跳变 [m]；
    * ``max_rate``：fix 间隔拉长（丢星、重启）时按速度放宽门限：允许
      ``max(max_step, max_rate * dt)``；
    * ``max_streak``：连续被拒这么多条后，**以最新 fix 重设基准**（换场地/
      被搬动/接收机重启时不能永久锁死）；0 = 永不重设；
    * ``alpha``：EMA 权重（0.4–0.5 合适；1.0 = 不平滑，即旧行为）。

    ``update()`` 返回 ``(smoothed, jump)``：``smoothed`` 为 ``None`` 表示这条
    fix 应被丢弃。
    """

    def __init__(self, max_step: float = 2.0, max_rate: float = 1.0,
                 max_streak: int = 30, alpha: float = 0.5) -> None:
        self.max_step = float(max_step)
        self.max_rate = float(max_rate)
        self.max_streak = int(max_streak)
        self.alpha = float(alpha)
        self.prev = None            # (stamp, e, n) 上一条被接受的 fix
        self.ema = None             # (e, n) 平滑后的输出
        self.jumps = 0              # 被拒（跳变）的条数
        self.streak = 0             # 连续被拒的条数
        self.accepts = 0
        self.reseeds = 0            # 连拒上限后重设基准的次数

    def reset(self) -> None:
        self.prev = None
        self.ema = None
        self.streak = 0

    def update(self, stamp: float, e: float, n: float):
        stamp, e, n = float(stamp), float(e), float(n)
        if self.prev is not None:
            t0, e0, n0 = self.prev
            dt = max(0.0, stamp - t0)
            step = math.hypot(e - e0, n - n0)
            limit = max(self.max_step, self.max_rate * dt)
            if step > limit:
                if self.max_streak > 0 and self.streak >= self.max_streak:
                    # 连拒到上限：认为整帧已经换了（换场地/被搬动/重启），
                    # 以最新 fix 重设基准，并把平滑器也复位。
                    self.reseeds += 1
                    self.streak = 0
                    self.prev = (stamp, e, n)
                    self.ema = (e, n)
                    self.accepts += 1
                    return self.ema, 'reseed'
                self.jumps += 1
                self.streak += 1
                return None, 'jump'
        self.streak = 0
        self.prev = (stamp, e, n)
        a = min(1.0, max(0.0, self.alpha))
        if self.ema is None or a >= 1.0:
            self.ema = (e, n)
        else:
            self.ema = ((1.0 - a) * self.ema[0] + a * e,
                        (1.0 - a) * self.ema[1] + a * n)
        self.accepts += 1
        return self.ema, ''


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
        # 绝对位置的**共模偏置**方差：``P`` 装的是"相对最近一次锚点"的不确定
        # 度，增量观测修不了这个共模项，所以单独记账，只用来如实报 σ。
        self.pos_abs_var = 0.0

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
        self.pos_abs_var = 0.0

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

        这是**绝对位置**观测（``gnss_obs_mode=abs``），会把 GNSS 的共模偏置
        整块搬进状态；长程任务用 :meth:`update_gnss_delta`。
        """
        if not self.initialized:
            self.initialize(e, n)
            return 0.0, True
        if not (math.isfinite(e) and math.isfinite(n)):
            return float('inf'), False

        sigma = max(self.p.min_sigma_gnss, min(10.0, float(sigma)))
        re_ = self.x[0] if ref_e is None else float(ref_e)
        rn_ = self.x[1] if ref_n is None else float(ref_n)
        y = np.array([float(e) - re_, float(n) - rn_])
        return self._position_update(
            y, np.diag([sigma ** 2, sigma ** 2]), allow_yaw)

    def update_gnss_delta(self, dz_e: float, dz_n: float, sigma: float,
                          anchor_e: float, anchor_n: float,
                          pred_e: float, pred_n: float,
                          allow_yaw: bool = False) -> tuple[float, bool]:
        """Gated **位移（增量）** update.  Returns ``(d2, accepted)``.

        参数都是 ENU 系、单位 m：

        * ``dz_e/dz_n`` —— GNSS 给出的位移：本次窗口均值 − 锚点窗口均值；
        * ``anchor_e/n`` —— 锚点时刻滤波器对位置的估计（已吃过上一次修正）；
        * ``pred_e/pred_n`` —— 本次窗口质心时刻的**预测**位置（来自预测历史）；
        * ``sigma`` —— 一个窗口均值的随机噪声（``delta_sigma``）。

        新息是**位移残差** ``y = dz − (pred − anchor)``：里程计在这 20 s 里偏
        了多少。观测只作用在位置上，噪声 ``R = 2σ²I``（两个窗口各一份随机
        噪声）。GNSS 的共模偏置在 ``dz`` 里已经相消，**不会**被搬进状态——这
        正是长程导航要的：轨迹跟着 GNSS 的位移走，不跟着绝对解的噪声跳。

        反过来，绝对位置的常数偏置这里观测不到，所以 ``pos_abs_var`` 不因这次
        更新而减小（:attr:`pos_sigma_abs` 会如实把它算进去）。

        位移观测天然是「长基线」：走 10 m 时 1° 的帧旋转误差 = 0.17 m 横向残差，
        所以它对 ``psi`` 的可观测性远好于绝对位置观测；``allow_yaw`` 默认 False
        只是沿用节点里保守的默认值。
        """
        if not self.initialized:
            return float('inf'), False
        if not all(math.isfinite(float(v)) for v in
                   (dz_e, dz_n, anchor_e, anchor_n, pred_e, pred_n)):
            return float('inf'), False
        sig = max(1e-3, min(10.0, float(sigma)))
        y = np.array([float(dz_e) - (float(pred_e) - float(anchor_e)),
                      float(dz_n) - (float(pred_n) - float(anchor_n))])
        return self._position_update(
            y, np.diag([2.0 * sig ** 2, 2.0 * sig ** 2]), allow_yaw)

    def _position_update(self, y: np.ndarray, R: np.ndarray,
                         allow_yaw: bool) -> tuple[float, bool]:
        """门控 + 位置观测的 KF 更新（``abs`` / ``delta`` 两种形态共用）。"""
        H = np.zeros((2, self.n), dtype=float)
        H[0, 0] = H[1, 1] = 1.0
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

    def shift_position(self, de: float, dn: float) -> None:
        """无观测信息地把位置挪 ``(de, dn)``，并如实增加同等方差。

        「挪状态」本身不增加"我在哪"的知识量，所以必须往 ``P`` 里补回
        ``d dᵀ``；否则下一次更新的卡方门会因为过度自信而误拒。
        """
        if not self.initialized:
            return
        d = np.array([float(de), float(dn)])
        if not np.all(np.isfinite(d)):
            return
        self.x[0] += d[0]
        self.x[1] += d[1]
        self.P[0:2, 0:2] += np.outer(d, d)

    def reset_anchor_cov(self, var: float) -> None:
        """增量模式：位置状态是"相对锚点"的，方差回到锚点观测的噪声量级。

        ``initialize`` 给的是 5 m（那是"绝对位置一无所知"），可增量模式下位置
        状态从锚点窗口均值起步，相对不确定度只有窗口均值的噪声（~0.6 m）。
        不重置的话前几次更新的卡方门会因为 P=25 m² 而形同虚设（10 m 的多径
        跳变 d2 只有 4，照样被放进来）。
        """
        if not self.initialized:
            return
        v = max(1e-4, float(var))
        self.P[0:2, :] = 0.0
        self.P[:, 0:2] = 0.0
        self.P[0, 0] = self.P[1, 1] = v

    def set_abs_var(self, var: float) -> None:
        """记录**绝对位置共模偏置**的方差（增量观测不可观测，只用于如实报 σ）。"""
        self.pos_abs_var = max(0.0, float(var))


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
        """位置不确定度（``P`` 里那部分：**相对最近一次锚点**）。"""
        return float(math.sqrt(max(0.0, 0.5 * (self.P[0, 0] + self.P[1, 1]))))

    @property
    def pos_sigma_abs(self) -> float:
        """绝对位置（ENU 里那个点）的 1σ，含 GNSS 共模偏置。

        增量模式下 ``P`` 会被压到很小（相对精度高），但绝对位置仍带着锚点继承
        下来的偏置 —— 报 0.3 m 会骗人，所以把这个共模项加回来。
        """
        rel = 0.5 * (self.P[0, 0] + self.P[1, 1])
        return float(math.sqrt(max(0.0, rel + self.pos_abs_var)))

    @property
    def odom_scale(self) -> float:
        """估计的里程计尺度（1.0 = 完全信编码器）。"""
        return float(self.x[3]) if self.n == 4 else 1.0

    @property
    def scale_sigma(self) -> float:
        return float(math.sqrt(max(0.0, self.P[3, 3]))) if self.n == 4 else 0.0
