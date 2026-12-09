"""Yaw fusion for the V1.5 LocalMap source.

V1.5 consumes a heading on every scan.  The original adapter copied the IMU
orientation straight into the map pose::

    pose[3] = imu_yaw

That is a *relative* heading.  A 6-axis MEMS IMU has no absolute yaw
reference, so a small gyro bias integrates into a large heading error.  This
module implements the P0 fix:

* standstill detection (``vx`` and ``/odom`` yaw rate) for zero-angular-rate
  updates (ZARU) of the gyro bias;
* a bias-corrected absolute yaw: ``yaw = imu_yaw + yaw_corr``, where
  ``yaw_corr`` integrates ``-bias``.  The IMU's own attitude filter stays the
  primary heading (it is smooth and tilt-compensated); only its slow bias
  integral is removed.

Wheel yaw is deliberately *not* integrated into the heading in P0.  The wheel
yaw integral accumulates track-width/slip error during turns, and feeding that
back into a 2.5D map is worse than a small bias.  It is used only to detect
standstill/slip and is kept in the status for P1.

The module is pure Python and ROS-free so the estimator can be unit-tested
without Gazebo.  It is not an ESKF; P1 can replace it with one without changing
the ``SourceV15`` interface.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


@dataclass
class YawFusionParams:
    """Tuning for :class:`YawFusion`.

    ``mode``:
        ``imu``   legacy behaviour: copy the IMU yaw every update.
        ``fused`` bias-corrected absolute yaw + ZARU (P0).
        ``odom``  integrate the wheel yaw rate only (diagnostic / fallback).
    """

    mode: str = 'imu'
    imu_yaw_offset: float = 0.0      # [rad] IMU -> base_link yaw offset
    imu_yaw_scale: float = 1.0       # gyro scale used by the bias estimator
    odom_yaw_scale: float = 1.0      # wheel yaw-rate scale (status/straight gate)
    slip_thresh: float = 0.10        # [rad/s] gyro/wheel disagreement -> slip
    slip_hold: float = 0.30          # [s] disagreement time before flagging slip
    straight_ang: float = 0.02       # [rad/s] straight-line status threshold
    straight_lin: float = 0.03       # [m/s] minimum speed for the straight gate
    static_lin: float = 0.02         # [m/s] standstill linear-speed threshold
    static_ang: float = 0.03         # [rad/s] standstill yaw-rate threshold
    static_hold: float = 1.0         # [s] standstill time before ZARU
    bias_tau: float = 5.0            # [s] gyro-bias averaging time constant
    bias_deadband: float = 0.0005    # [rad/s] ignore estimates below this
    max_bias: float = 0.50           # [rad/s] sanity bound on the bias
    max_dt: float = 0.20             # [s] cap one update step


class YawFusion:
    """Small, deterministic yaw estimator used by ``SourceV15``."""

    def __init__(self, params: YawFusionParams | None = None) -> None:
        self.p = params or YawFusionParams()
        self.yaw = 0.0
        self.yaw_odom = 0.0
        self.yaw_corr = 0.0
        self.bias = 0.0
        self.valid = False
        self.stamp = 0.0
        self.static = False
        self.static_time = 0.0
        self.slip = False
        self.slip_time = 0.0
        self.straight = False
        self.updates = 0
        self.slip_rejects = 0
        self._last_yaw_imu_raw: float | None = None
        self._static_sum = 0.0
        self._static_n = 0

    # ------------------------------------------------------------------ update
    def update(self, stamp: float, vx: float, wz_gyro: float | None,
               wz_odom: float, yaw_imu_raw: float) -> float:
        """Advance the estimate.

        Parameters
        ----------
        stamp:
            Sensor timestamp [s].  Non-monotonic/zero steps are ignored.
        vx:
            Forward speed from wheel odometry [m/s], used only for standstill
            detection.
        wz_gyro:
            Gyro z [rad/s], or ``None`` if the IMU did not provide it.
        wz_odom:
            Wheel-odometry yaw rate [rad/s].
        yaw_imu_raw:
            IMU orientation yaw [rad], before the extrinsic offset.
        """
        yaw_imu = wrap_angle(float(yaw_imu_raw) + self.p.imu_yaw_offset)
        if not self.valid:
            self.yaw = yaw_imu
            self.yaw_odom = yaw_imu
            self._last_yaw_imu_raw = float(yaw_imu_raw)
            self.valid = True
            self.stamp = float(stamp)
            self.updates += 1
            return self.yaw

        dt = float(stamp) - self.stamp
        if dt <= 0.0 or dt > self.p.max_dt:
            # A large gap means dropped messages; do not integrate across it.
            self.stamp = float(stamp)
            self._last_yaw_imu_raw = float(yaw_imu_raw)
            return self.yaw

        # Prefer the orientation delta over the raw gyro z.  The IMU's own
        # attitude filter removes most roll/pitch coupling, so its yaw delta
        # is a better body-yaw rate than the body-frame gyro z when the robot
        # pitches or rolls.  The gyro is the fallback when orientation is not
        # available.
        if self._last_yaw_imu_raw is not None:
            wz = wrap_angle(float(yaw_imu_raw) -
                            self._last_yaw_imu_raw) / dt
        elif wz_gyro is not None:
            wz = float(wz_gyro)
        else:
            wz = 0.0
        wz *= self.p.imu_yaw_scale

        # Standstill detection uses wheel odometry, not the gyro: a biased
        # gyro reads a nonzero rate while the robot is stationary, so a
        # gyro-only detector would never trigger.
        self.static = (abs(float(vx)) <= self.p.static_lin
                       and abs(float(wz_odom)) <= self.p.static_ang)
        # Bias estimation uses the raw gyro, not the orientation delta: the
        # delta is better for propagation (it is tilt-compensated) but its
        # quantization at the odom rate can bias a short standstill average.
        bias_rate = float(wz_gyro) if wz_gyro is not None else wz
        if self.static:
            if self.static_time < self.p.static_hold:
                self.static_time += dt
                self._static_sum += bias_rate
                self._static_n += 1
            else:
                # First time the hold expires: initialise the bias from the
                # mean of the standstill window instead of ramping from zero.
                # This removes most of the startup drift in one step.
                if self._static_n > 0:
                    self.bias = self._static_sum / self._static_n
                    self._static_sum = 0.0
                    self._static_n = 0
                alpha = 1.0 - math.exp(-dt / max(self.p.bias_tau, 1e-3))
                self.bias += alpha * (bias_rate - self.bias)
                self.bias = max(-self.p.max_bias,
                                min(self.p.max_bias, self.bias))
        else:
            self.static_time = 0.0
            self._static_sum = 0.0
            self._static_n = 0

        if self.p.mode == 'imu':
            # Legacy path: the IMU orientation is the heading.  Still track the
            # wheel yaw for diagnostics, but never correct it.
            self.yaw = yaw_imu
            self.yaw_odom = wrap_angle(
                self.yaw_odom + wz_odom * self.p.odom_yaw_scale * dt)
        elif self.p.mode == 'odom':
            self.yaw_odom = wrap_angle(
                self.yaw_odom + wz_odom * self.p.odom_yaw_scale * dt)
            self.yaw = self.yaw_odom
        else:
            # Bias-corrected absolute yaw.  The IMU's own attitude filter is
            # smooth and avoids integrating body gyro noise; the only thing it
            # gets wrong over time is the gyro-bias integral, which is exactly
            # what ``yaw_corr`` removes.  Below the deadband the estimate is
            # indistinguishable from noise, so leave the IMU yaw untouched;
            # this makes the fused path identical to the legacy one on an
            # ideal IMU (simulation).
            if abs(self.bias) < self.p.bias_deadband:
                self.bias = 0.0
                # Let any previously applied correction decay instead of
                # freezing an offset that is no longer supported by the data.
                self.yaw_corr = wrap_angle(
                    self.yaw_corr * math.exp(-dt / max(self.p.bias_tau, 1e-3)))
            else:
                self.yaw_corr = wrap_angle(self.yaw_corr - self.bias * dt)
            self.yaw = wrap_angle(yaw_imu + self.yaw_corr)
            self.yaw_odom = wrap_angle(
                self.yaw_odom + wz_odom * self.p.odom_yaw_scale * dt)
            # Keep wheel/gyro disagreement as a health flag.  P0 does not use
            # wheel yaw for the heading correction, so this is diagnostic and
            # the hook for P1's slip-aware fusion.
            disagreement = abs(wz_odom * self.p.odom_yaw_scale
                               - (wz - self.bias))
            if disagreement > self.p.slip_thresh:
                self.slip_time += dt
            else:
                self.slip_time = 0.0
            self.slip = self.slip_time >= self.p.slip_hold
            self.straight = (
                abs(float(vx)) >= self.p.straight_lin
                and abs(wz_odom * self.p.odom_yaw_scale) <= self.p.straight_ang
                and abs(wz - self.bias) <= self.p.straight_ang)
            if self.slip:
                self.slip_rejects += 1

        self.stamp = float(stamp)
        self._last_yaw_imu_raw = float(yaw_imu_raw)
        self.updates += 1
        return self.yaw

    # ------------------------------------------------------------------- stats
    def status(self) -> dict:
        return {
            'yaw_mode': self.p.mode,
            'yaw_deg': math.degrees(self.yaw),
            'yaw_odom_deg': math.degrees(self.yaw_odom),
            'yaw_bias_deg_s': math.degrees(self.bias),
            'yaw_static': self.static,
            'yaw_slip': self.slip,
            'yaw_straight': self.straight,
            'yaw_slip_rejects': self.slip_rejects,
        }
