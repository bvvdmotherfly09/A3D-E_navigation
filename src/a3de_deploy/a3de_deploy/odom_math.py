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
