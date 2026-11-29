#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""里程计用的纯函数/纯状态逻辑（无 ROS 依赖，可单元测试）。

对应交接书《里程计方案交接手册》的 **A. 立即（不改架构）** 一节：

* GNSS 质量门控：``fix`` / ``sats`` / ``hdop`` + 单帧跳变拒绝；
* 连续拒绝 → ``degraded``，**停止拉回**，只靠履带/IMU 短时推算；
* 拉回改成「按质量 + 死区 + 单次限幅」的加权互补，而不是固定 0.15；
* ENU → odom 的坐标系对齐（航向偏置），解决「位置用东/北、航向从 0 起」
  导致的位姿与航向不在同一坐标系里（画龙的根因之一）。

这里只放数学与状态机，ROS 相关的东西留在 ``a3d_odom.py``。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def wrap_pi(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (a + math.pi) % (2.0 * math.pi) - math.pi


# --------------------------------------------------------------------------- #
# GNSS 门控
# --------------------------------------------------------------------------- #
@dataclass
class GateConfig:
    min_sats: int = 8
    max_hdop: float = 1.5
    max_jump: float = 2.0          # 单帧位置跳变上限 [m]（多径 3-5 m 要拦住）
    degrade_after: int = 5         # 连续拒绝多少帧 → degraded
    recover_after: int = 5         # 连续通过多少帧 → 恢复 ok
    max_age: float = 3.0           # 多久没有有效 fix 算丢星 [s]
    # 重锚定：连续拒绝这么多次、且质量一直合格（多半是搬车/换场地）
    # → 接受这次大位移并把位姿重锚到 GNSS 上，避免永久锁死。
    # 0 = 关闭重锚（不推荐）
    relocalize_after: int = 10


@dataclass
class GateResult:
    accepted: bool
    state: str                     # 'ok' | 'degraded' | 'lost'
    reason: str = ''               # 拒绝原因：quality / jump / nofix
    gain_scale: float = 0.0        # 位置拉回权重（0 = 不拉）
    relocalized: bool = False      # True = 判定为「搬家/重定位」，调用方应直接重锚位姿
    innov: float = float('nan')    # 本帧新息（与推算位姿的差）[m]

    def __bool__(self) -> bool:    # 便于 if result:
        return self.accepted


class GnssGate:
    """GNSS 观测门控状态机。

    用法::

        gate = GnssGate(GateConfig())
        r = gate.check((de, dn), sats=12, hdop=0.9, fix_ok=True, now=t)
        if r:
            pose = correct_position(pose, target, gain=r.gain_scale, ...)
    """

    def __init__(self, cfg: GateConfig | None = None) -> None:
        self.cfg = cfg or GateConfig()
        self.state = 'lost'
        self.last_xy: tuple[float, float] | None = None
        self.last_ok_t = 0.0
        self.n_used = 0
        self.n_rejected = 0
        self.n_jump = 0
        self._reject_streak = 0
        self._accept_streak = 0

    # -- helpers ----------------------------------------------------------
    def _reject(self, reason: str) -> GateResult:
        self.n_rejected += 1
        if reason == 'jump':
            self.n_jump += 1
        self._reject_streak += 1
        self._accept_streak = 0
        if self._reject_streak >= self.cfg.degrade_after:
            self.state = 'degraded'
        return GateResult(False, self.state, reason, 0.0)

    def note_lost(self) -> None:
        """调用方发现 fix 超时（没有新消息）时打这个标记。"""
        self.state = 'lost'

    def check(self, xy: tuple[float, float] | None, *, sats: int,
              hdop: float | None, fix_ok: bool, now: float,
              predicted: tuple[float, float] | None = None) -> GateResult:
        """判定一帧 GNSS 观测是否可用。

        ``predicted``：当前**推算位姿**在同一坐标系下的位置（可选）。给了它就用
        「新息」（观测 − 推算）判跳变，这是自愈的：车继续走，推算位姿跟着走，
        下一次的新息仍然小。**不要**再用"距上一次被接受的观测"当基准 ——
        那样只要有一次大位移（搬车 / 换场地 / 长时间无 fix），基准就永远
        落在 20 m 外，之后每一帧都会被拒，门控永久锁死（2026-11-29 实测）。
        """
        if not fix_ok or xy is None:
            return self._reject('nofix')
        if now - self.last_ok_t > self.cfg.max_age and self.state != 'degraded':
            self.state = 'lost'
        # 质量门控
        if sats and sats < self.cfg.min_sats:
            return self._reject('quality')
        if hdop is not None and hdop > self.cfg.max_hdop:
            return self._reject('quality')

        # 跳变门控：优先用「新息」（对推算位姿），退化时才用上次接受的观测
        ref = predicted if predicted is not None else self.last_xy
        innov = float('nan')
        if ref is not None:
            innov = math.hypot(xy[0] - ref[0], xy[1] - ref[1])
            if innov > self.cfg.max_jump:
                res = self._reject('jump')
                res.innov = innov
                # 重锚定：连续被拒但质量一直合格 → 认为是搬车/换场地，
                # 接受这次位移并重置基准，避免永久锁死。
                if (self.cfg.relocalize_after > 0
                        and self._reject_streak >= self.cfg.relocalize_after):
                    self._accept(xy, now)
                    self.last_xy = (float(xy[0]), float(xy[1]))
                    return GateResult(True, 'ok', 'relocalize', 1.0,
                                      relocalized=True, innov=innov)
                return res

        was_degraded = self.state == 'degraded'
        self._accept(xy, now)
        self.last_xy = (float(xy[0]), float(xy[1]))
        gain = 1.0
        # 从 degraded 恢复的前几帧降权，避免一次性拽飞（首次启动不算）
        if was_degraded and self._accept_streak < self.cfg.recover_after:
            gain = 0.5
        return GateResult(True, self.state, 'ok', gain, innov=innov)

    def _accept(self, xy: tuple[float, float], now: float) -> None:
        self._accept_streak += 1
        self._reject_streak = 0
        self.last_ok_t = now
        self.n_used += 1
        self.state = 'ok'

    def age(self, now: float) -> float:
        return float('inf') if self.last_ok_t <= 0 else now - self.last_ok_t


# --------------------------------------------------------------------------- #
# ENU → odom 对齐
# --------------------------------------------------------------------------- #
class FrameAligner:
    """把 GNSS 的局部 ENU 位置对到 odom 坐标系。

    odom 的定义是「起步时车头为 +x，左为 +y，yaw=0」（REP-103），而 GNSS
    给的是东/北。两者差一个固定旋转 ``offset``：``heading_enu = yaw + offset``。

    实车上没有磁力计，所以 ``offset`` 用「走出一段直线后的 GNSS 航迹角」
    与「同一时刻 IMU 积分的 yaw」之差来定标：``offset = course - yaw``。
    定标之前不做位置修正（旧代码直接 ``x=de`` 就是这一步缺失）。
    """

    def __init__(self, align_dist: float = 1.0) -> None:
        self.align_dist = float(align_dist)
        self.origin: tuple[float, float] | None = None
        self.offset: float | None = None

    @property
    def aligned(self) -> bool:
        return self.offset is not None

    def update(self, enu: tuple[float, float], yaw: float) -> bool:
        """喂一个 ENU 观测与当时的 yaw；返回是否已对齐。"""
        if self.origin is None:
            self.origin = (float(enu[0]), float(enu[1]))
            return False
        if self.offset is not None:
            return True
        de = enu[0] - self.origin[0]
        dn = enu[1] - self.origin[1]
        if math.hypot(de, dn) < self.align_dist:
            return False
        self.offset = wrap_pi(math.atan2(dn, de) - float(yaw))
        return True

    def to_odom(self, enu: tuple[float, float]) -> tuple[float, float] | None:
        if self.origin is None or self.offset is None:
            return None
        de = enu[0] - self.origin[0]
        dn = enu[1] - self.origin[1]
        c, s = math.cos(self.offset), math.sin(self.offset)
        return (c * de + s * dn, -s * de + c * dn)


# --------------------------------------------------------------------------- #
# 指令 vs IMU 的「二重确认」
# --------------------------------------------------------------------------- #
@dataclass
class MotionGateConfig:
    """指令速度与 IMU 实测的交叉校验阈值。"""

    v_cmd_min: float = 0.06       # 指令线速度小于它不校验平移 [m/s]
    w_cmd_min: float = 0.10       # 指令角速度小于它不校验旋转 [rad/s]
    hold: float = 2.0             # 连续「没响应」多久判定为原地不动 [s]
    gyro_eps: float = 0.02        # 陀螺零偏抖动下限 [rad/s]
    gyro_frac: float = 0.20       # 实测角速度至少是指令的这个比例才算转了
    acc_eps: float = 0.06         # 低通水平加速度大于它才算「在加速」 [m/s^2]
    jitter_eps: float = 0.25      # 高频抖动大于它说明轮子在空转 [m/s^2]


@dataclass
class MotionVerdict:
    blocked: bool                 # True = 指令发了但车没动 → odom 按原地处理
    reason: str = ''              # '' | 'turn_no_response' | 'no_motion_evidence'
    turn_fail_s: float = 0.0      # 旋转「没响应」已持续多久
    lin_fail_s: float = 0.0       # 平移「没响应」已持续多久
    slip_suspect: bool = False    # 抖动很大但位移没证据：轮子在空转（打滑）

    def __bool__(self) -> bool:
        return self.blocked


class MotionGate:
    """用 Livox 内置 IMU 给「指令速度」做二重确认。

    背景：`a3d_odom` 的位置是按**指令速度**推算的（没有真实轮速反馈）。
    车被墙顶住、履带还在转时，odom 会一直前进，A3D 的
    「10 s 位移 < 0.5 m」看门狗永远不触发。这里用 IMU 做交叉校验：

    * **旋转**（强证据）：指令要求以 ``w_cmd`` 转，但陀螺实测
      ``|gyro_z| < max(gyro_eps, gyro_frac*|w_cmd|)`` 持续 ``hold`` 秒
      → ``turn_no_response``；
    * **平移**（弱证据）：指令要求走，但水平加速度低通 ≈ 0 **且** 高频抖动
      也小（说明履带没在动）持续 ``hold`` 秒 → ``no_motion_evidence``；
      若抖动很大（履带空转）则不算「原地不动」，只标 ``slip_suspect``，
      因为加速度计分不清「打滑」和「正常行驶的振动」。

    判定 ``blocked`` 时，调用方应把该帧的位移按 0 处理（原地不动）。
    """

    def __init__(self, cfg: MotionGateConfig | None = None) -> None:
        self.cfg = cfg or MotionGateConfig()
        self._turn_since: float | None = None
        self._lin_since: float | None = None

    @staticmethod
    def _elapsed(since: float | None, now: float) -> float:
        return 0.0 if since is None else max(0.0, now - since)

    def update(self, now: float, *, v_cmd: float, w_cmd: float, gyro: float,
               acc_lp: float, acc_jitter: float) -> MotionVerdict:
        cfg = self.cfg
        # ---- 旋转 ------------------------------------------------------
        turn_ok = True
        if abs(w_cmd) >= cfg.w_cmd_min:
            turn_ok = abs(gyro) >= max(cfg.gyro_eps,
                                       cfg.gyro_frac * abs(w_cmd))
        if turn_ok or abs(w_cmd) < cfg.w_cmd_min:
            self._turn_since = None
        elif self._turn_since is None:
            self._turn_since = now

        # ---- 平移 ------------------------------------------------------
        lin_ok = True
        slip = False
        if abs(v_cmd) >= cfg.v_cmd_min:
            moving = acc_lp >= cfg.acc_eps
            spinning = acc_jitter >= cfg.jitter_eps
            slip = spinning and not moving
            lin_ok = moving or spinning
        if lin_ok or abs(v_cmd) < cfg.v_cmd_min:
            self._lin_since = None
        elif self._lin_since is None:
            self._lin_since = now

        turn_fail = self._elapsed(self._turn_since, now)
        lin_fail = self._elapsed(self._lin_since, now)
        reason = ''
        if turn_fail >= cfg.hold:
            reason = 'turn_no_response'
        elif lin_fail >= cfg.hold:
            reason = 'no_motion_evidence'
        return MotionVerdict(blocked=bool(reason), reason=reason,
                             turn_fail_s=turn_fail, lin_fail_s=lin_fail,
                             slip_suspect=slip)


# --------------------------------------------------------------------------- #
# 加权互补拉回
# --------------------------------------------------------------------------- #
@dataclass
class PullConfig:
    gain: float = 0.15       # 基础拉回增益（每次 fix）
    deadband: float = 0.30   # 误差小于它不动，避免静止抖动
    max_step: float = 0.35   # 单次 fix 最大修正量 [m]
    max_var: float = 0.3     # 达到这个误差就按满增益拉（线性过渡）


def correct_position(pose_xy: tuple[float, float],
                     target_xy: tuple[float, float] | None,
                     *, gain_scale: float, cfg: PullConfig | None = None
                     ) -> tuple[tuple[float, float], tuple[float, float]]:
    """按质量权重把位姿往 GNSS 目标拉一步。

    返回 ``(new_xy, applied_delta)``。``gain_scale <= 0`` 或没有目标时原样返回。
    ``applied_delta`` 供 ``/odom/status`` 记录，便于现场判断"到底有没有被拉"。
    """
    cfg = cfg or PullConfig()
    if target_xy is None or gain_scale <= 0.0:
        return (float(pose_xy[0]), float(pose_xy[1])), (0.0, 0.0)
    ex = float(target_xy[0]) - float(pose_xy[0])
    ey = float(target_xy[1]) - float(pose_xy[1])
    err = math.hypot(ex, ey)
    if err <= cfg.deadband:
        return (float(pose_xy[0]), float(pose_xy[1])), (0.0, 0.0)
    # 误差越大越信任 GNSS（0..1），再乘质量权重
    ramp = min(1.0, (err - cfg.deadband) / max(cfg.max_var, 1e-6))
    step_gain = cfg.gain * ramp * float(gain_scale)
    dx, dy = ex * step_gain, ey * step_gain
    norm = math.hypot(dx, dy)
    if norm > cfg.max_step:
        k = cfg.max_step / norm
        dx, dy = dx * k, dy * k
    return (float(pose_xy[0]) + dx, float(pose_xy[1]) + dy), (dx, dy)


def deadband_velocity(v: float, w: float, eps: float = 0.02
                      ) -> tuple[float, float]:
    """极小速度清零，避免静止时积分出缓慢漂移。"""
    if abs(v) < eps:
        v = 0.0
    if abs(w) < eps:
        w = 0.0
    return (v, w)
