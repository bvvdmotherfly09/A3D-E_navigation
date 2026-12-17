"""Pure geometry for the command-level odometry relay (unit tested).

The real chassis has no encoder topic yet (see README §9), so the relay
integrates the *commanded* body twist with the IMU heading.  That is dead
reckoning: good enough to fly the A3D field for a few tens of metres, not
enough for long runs.  Keeping the integration in one small function makes it
trivial to swap for an encoder/LIO source later.
"""
from __future__ import annotations

import math


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def integrate_pose(x: float, y: float, yaw: float,
                   v: float, w: float, dt: float) -> tuple[float, float, float]:
    """Midpoint integration of a unicycle model over ``dt``."""
    if dt <= 0.0:
        return x, y, yaw
    yaw_mid = yaw + 0.5 * w * dt
    return (x + v * math.cos(yaw_mid) * dt,
            y + v * math.sin(yaw_mid) * dt,
            wrap_angle(yaw + w * dt))


def track_speeds_to_twist(left_rps: float, right_rps: float,
                          wheel_radius: float = 0.025,
                          gauge: float = 0.15) -> tuple[float, float]:
    """Differential-drive inverse: track rps -> body (v, w)."""
    vl = left_rps * 2.0 * math.pi * wheel_radius
    vr = right_rps * 2.0 * math.pi * wheel_radius
    v = 0.5 * (vl + vr)
    w = (vr - vl) / gauge if gauge > 1e-6 else 0.0
    return v, w


def twist_to_track_rps(v: float, w: float, wheel_radius: float = 0.025,
                       gauge: float = 0.15) -> tuple[float, float]:
    """Body (v, w) -> track rps, the same conversion lower_bridge uses."""
    vl = v - 0.5 * w * gauge
    vr = v + 0.5 * w * gauge
    k = 2.0 * math.pi * wheel_radius
    return vl / k, vr / k


def integrate_wheel(x: float, y: float, yaw: float,
                    d_forward: float) -> tuple[float, float]:
    """Advance the pose by a body-frame forward displacement.

    The encoder measures distance along the *robot's* heading, so the increment
    is projected with the current yaw (no ``yaw + 0.5*w*dt`` midpoint term —
    that belongs to the commanded-twist path).
    """
    if d_forward == 0.0:
        return x, y
    return (x + d_forward * math.cos(yaw),
            y + d_forward * math.sin(yaw))


def gyro_yaw_integral(samples, t_now: float, window: float,
                      max_dt: float = 0.5):
    """陀螺 z 在 ``(t_now - window, t_now]`` 上的短窗积分（梯形法，[rad]）。

    ``samples`` 是 ``(t, wz)`` 的序列（时间升序，升序不重要这里会排序）。
    窗口内样本少于 2 个返回 ``None`` —— 调用方应当把 ``None`` 当作
    "IMU 不可用/样本不足"，**不拦**增量（宁可漏，不能因为没数据把运动判死）。
    大于 ``max_dt`` 的空档不积分（丢帧期间的角度不可知）。
    """
    t0 = float(t_now) - max(0.0, float(window))
    pts = sorted((float(t), float(w)) for t, w in samples
                 if t0 <= float(t) <= float(t_now))
    if len(pts) < 2:
        return None
    out = 0.0
    for i in range(1, len(pts)):
        dt = pts[i][0] - pts[i - 1][0]
        if 0.0 < dt <= max_dt:
            out += 0.5 * (pts[i][1] + pts[i - 1][1]) * dt
    return out


def validate_track_delta(d_yaw: float, dyaw_gyro,
                         gyro_ratio: float = 0.4,
                         yaw_eps: float = 0.01):
    """用 IMU 短窗积分校验履带的 raw delta（原地打滑时拒绝累计里程）。

    ``d_yaw`` 是履带实测的转角增量（左右履带差速 ``(dr - dl)/gauge``），
    ``dyaw_gyro`` 是同一时间窗内陀螺 z 的积分 —— 两者说的都是"机器到底
    转了没有"：

    * 履带说转了（``|d_yaw| >= yaw_eps``）而陀螺说几乎没转
      （``|dyaw_gyro| < gyro_ratio * |d_yaw|``）→ 原地打滑（履带空转/被挡住）
      → 这一条增量不入里程；
    * ``dyaw_gyro is None``（没 IMU、样本不足、时间戳太旧）→ **不拦**。

    实测（12-10 两段户外 bag，履带 ``dyaw`` vs 陀螺积分）：正常行驶时
    ``|gyro|/|dyaw_enc|`` 中位 0.73（履带换算的 gauge 偏小使比值略 <1），
    所以 ``gyro_ratio`` 取 0.4 只抓"差了 2.5 倍以上"的真打滑。
    返回 ``(accepted, reason)``，reason 为 ``''`` 或 ``'yaw_slip'``。
    """
    if dyaw_gyro is None:
        return True, ''
    dy = abs(float(d_yaw))
    g = abs(float(dyaw_gyro))
    if dy >= float(yaw_eps) and g < float(gyro_ratio) * dy:
        return False, 'yaw_slip'
    return True, ''


def track_pulses_to_deltas(dl: float, dr: float,
                           counts_per_rev: float = 1980.0,
                           wheel_radius: float = 0.025,
                           gauge: float = 0.150,
                           left_sign: float = -1.0) -> tuple[float, float]:
    """Encoder pulse deltas -> ``(d_forward_m, d_yaw_rad)``.

    ``dl``/``dr`` are raw counter deltas as reported by the lower controller
    (``T`` -> ``lp``/``rp``).  The firmware reports the *left* motor's speed
    negated (``TELEM l=-motors[0]->rps``) because that track is mounted
    mirrored, but it reports ``lp`` with the raw counter sign — hence
    ``left_sign=-1``.  Verify on the vehicle: push the robot forward by hand and
    both ``d_forward`` and the reported ``/a3d/odom_cmd`` must come out positive.
    """
    k = 2.0 * math.pi * wheel_radius / max(1.0, counts_per_rev)
    dl_m = left_sign * float(dl) * k
    dr_m = float(dr) * k
    d_forward = 0.5 * (dl_m + dr_m)
    d_yaw = (dr_m - dl_m) / gauge if gauge > 1e-6 else 0.0
    return d_forward, d_yaw
