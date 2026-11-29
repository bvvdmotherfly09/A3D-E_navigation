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


@dataclass
class GateResult:
    accepted: bool
    state: str                     # 'ok' | 'degraded' | 'lost'
    reason: str = ''               # 拒绝原因：quality / jump / nofix
    gain_scale: float = 0.0        # 位置拉回权重（0 = 不拉）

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
              hdop: float | None, fix_ok: bool, now: float) -> GateResult:
        if not fix_ok or xy is None:
            return self._reject('nofix')
        if now - self.last_ok_t > self.cfg.max_age and self.state != 'degraded':
            self.state = 'lost'
        # 质量门控
        if sats and sats < self.cfg.min_sats:
            return self._reject('quality')
        if hdop is not None and hdop > self.cfg.max_hdop:
            return self._reject('quality')
        # 跳变门控（与上一次接受的观测比）
        if self.last_xy is not None:
            jump = math.hypot(xy[0] - self.last_xy[0], xy[1] - self.last_xy[1])
            if jump > self.cfg.max_jump:
                return self._reject('jump')

        self._accept_streak += 1
        self._reject_streak = 0
        self.last_xy = (float(xy[0]), float(xy[1]))
        self.last_ok_t = now
        self.n_used += 1
        if self.state != 'ok' and self._accept_streak >= self.cfg.recover_after:
            self.state = 'ok'
        return GateResult(True, self.state, 'ok', 1.0)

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
