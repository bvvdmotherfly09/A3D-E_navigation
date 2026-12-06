"""Track-command dead reckoning between FAST-LIO pose anchors.

A3D's control loop (fr2) is decoupled from FAST-LIO's pose rate (fr1): the
last commanded track (v, w) is integrated between anchors and every new LIO
pose hard-overwrites the integrated state.  The predictor is deliberately
tiny and ROS-free so it can be unit-tested.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class PredictorParams:
    enabled: bool = True
    max_dt: float = 0.25          # [s] cap one integration step
    v_scale: float = 1.0          # track forward scale (calibration)
    w_scale: float = 1.0          # track yaw-rate scale (calibration)
    reset_blend: float = 1.0      # 1.0 = hard overwrite at every anchor
    pose_rate_hz: float = 0.0     # anchor throttle; 0 = accept every LIO frame
    max_correction: float = 0.0   # [m] optional cap; 0 = trust the anchor


class PosePredictor:
    """Anchor/reset dead reckoning in the map frame.

    State is (x, y, yaw); z stays whatever the caller passes in, because the
    local map and the slope tests live in a gravity-aligned frame and z does
    not benefit from track integration.
    """

    def __init__(self, params: PredictorParams) -> None:
        self.p = params
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.valid = False
        self.stamp = 0.0            # stamp of the last accepted LIO frame
        self.resets = 0
        self.last_reset_wall = None
        self.reset_interval = 0.0   # EWMA of the wall-time anchor interval
        self.pred_err = 0.0         # last anchor-vs-prediction distance [m]
        self.pred_err_mean = 0.0
        self.pred_err_max = 0.0
        self.jumps = 0              # anchors beyond max_reset_jump
        self.clamped = 0            # anchors limited by max_correction
        self._n_err = 0

    # ------------------------------------------------------------------ state
    def pose(self) -> tuple[float, float, float]:
        return self.x, self.y, self.yaw

    @property
    def rate_hz(self) -> float:
        """Measured anchor rate from the reset intervals (0 if unknown)."""
        return 0.0 if self.reset_interval <= 0.0 else 1.0 / self.reset_interval

    # ---------------------------------------------------------------- integrate
    def predict(self, dt: float, v: float, w: float) -> None:
        """Advance the state by one inter-anchor step using the last command."""
        if not self.valid or not self.p.enabled or dt <= 0.0:
            return
        dt = min(float(dt), max(self.p.max_dt, 1e-3))
        v = float(v) * self.p.v_scale
        w = float(w) * self.p.w_scale
        yaw_mid = self.yaw + 0.5 * w * dt
        self.x += v * math.cos(yaw_mid) * dt
        self.y += v * math.sin(yaw_mid) * dt
        self.yaw = wrap_angle(self.yaw + w * dt)

    # -------------------------------------------------------------------- reset
    def allow_reset(self, stamp: float) -> bool:
        """True if a LIO frame may become the new anchor.

        `pose_rate_hz` throttles how often A3D consumes LIO pose updates; it
        does not change what FAST-LIO computes.
        """
        if not self.valid:
            return True
        # A fresh LIO frame is required; re-feeding the same pose every control
        # tick would freeze the dead reckoning (fr1 would follow fr2).
        if stamp <= self.stamp + 1e-9:
            return False
        if self.p.pose_rate_hz <= 0.0:
            return True
        return (stamp - self.stamp) >= (1.0 / self.p.pose_rate_hz) - 1e-6

    def reset(self, x: float, y: float, yaw: float, stamp: float,
              wall: float | None = None, max_jump: float = 3.0) -> float:
        """Pull the state towards a LIO anchor; returns the pre-reset error [m].

        With the default ``max_correction=0`` the anchor is trusted and the
        state is hard-overwritten.  A nonzero cap was found to make the
        predictor lag its own accumulated drift (5 m at the concave crest)
        rather than a LIO jump; ENU gating already rejects real LIO jumps.
        """
        err = 0.0
        dx = float(x) - self.x
        dy = float(y) - self.y
        if self.valid:
            err = math.hypot(dx, dy)
            self.pred_err = err
            self.pred_err_max = max(self.pred_err_max, err)
            self._n_err += 1
            self.pred_err_mean += (err - self.pred_err_mean) / self._n_err
            if err > max_jump:
                self.jumps += 1
            cap = float(self.p.max_correction)
            if cap > 0.0 and err > cap:
                dx *= cap / err
                dy *= cap / err
                self.clamped += 1

        blend = 1.0 if not self.valid else max(0.0, min(1.0, self.p.reset_blend))
        self.x += blend * dx
        self.y += blend * dy
        self.yaw = wrap_angle(self.yaw + blend * wrap_angle(float(yaw) - self.yaw))

        self.valid = True
        if wall is not None and self.last_reset_wall is not None:
            dt = float(wall) - self.last_reset_wall
            if dt > 1e-6:
                self.reset_interval = (0.8 * self.reset_interval + 0.2 * dt
                                       if self.reset_interval > 0.0 else dt)
        if wall is not None:
            self.last_reset_wall = float(wall)
        self.stamp = float(stamp)
        self.resets += 1
        return err

    # -------------------------------------------------------------------- stats
    def stats(self) -> dict:
        return {
            'resets': self.resets,
            'fr1_hz': round(self.rate_hz, 2),
            'pred_err_m': round(self.pred_err, 3),
            'pred_err_mean_m': round(self.pred_err_mean, 3),
            'pred_err_max_m': round(self.pred_err_max, 3),
            'jumps': self.jumps,
            'clamped': self.clamped,
        }
