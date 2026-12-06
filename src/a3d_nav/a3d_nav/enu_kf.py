"""ENU-frame EKF: LIO relative motion -> prediction, GNSS -> position update.

State
-----
``x = [E, N, psi]``

* ``E, N`` : base_link position in the GNSS ENU frame [m]
* ``psi``  : yaw of the LIO ``map`` frame relative to ENU, i.e.
  ``yaw_enu = yaw_map + psi``.  The state stores the *frame* rotation, not the
  body yaw; this makes the prediction rotate map-frame increments directly.

Prediction uses FAST-LIO's frame-to-frame *increment* ``(dx, dy, dpsi)`` in the
``map`` frame, rotated by ``psi`` into ENU.  It deliberately does not use the
absolute LIO pose: that pose already contains the drift we are trying to
correct.  LIO's ``/lio/odometry`` does not populate ``twist`` in this project,
so no LIO velocity is consumed here; velocity for telemetry is derived from
the filtered pose.

GNSS is a position measurement.  Updates are gated with the 2D chi-square
test before touching the state, and a persistent rejected offset can trigger a
deliberate re-anchor after a probation time.  Single-point GNSS (sigma ~1-2 m)
is the target; 10 m multipath spikes must be rejected, not averaged in.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np

from .gnss_align import wrap_angle


@dataclass
class EnuEkfParams:
    # Process noise: how much we distrust the LIO increment.
    sigma_trans: float = 0.05          # [m] constant part per LIO frame
    sigma_trans_rel: float = 0.02      # fraction of the travelled distance
    sigma_yaw_deg: float = 0.02        # [deg] per frame: slow map-frame drift
    # Measurement noise fallback when NavSatFix has no covariance.
    sigma_gnss: float = 1.50           # [m]
    min_sigma_gnss: float = 0.30       # [m] never trust a fix more than this
    # Innovation gate: 2D chi-square, 99% = 9.21; 3-sigma ~ 11.8.
    gate_chi2: float = 9.21
    # Initial uncertainty.
    init_pos_var: float = 25.0         # (5 m)^2
    init_yaw_var: float = math.radians(10.0) ** 2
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


class EnuEkf:
    """Small, dependency-free 3-state EKF used by the ENU bridge node."""

    def __init__(self, params: EnuEkfParams | None = None) -> None:
        self.p = params or EnuEkfParams()
        self.x = np.zeros(3, dtype=float)
        self.P = np.eye(3, dtype=float)
        self.initialized = False
        self.reject_streak = 0
        self.accept_count = 0
        self.last_d2 = float('nan')

    # ------------------------------------------------------------------ state
    def initialize(self, e: float, n: float, psi: float = 0.0) -> None:
        self.x = np.array([float(e), float(n), wrap_angle(psi)], dtype=float)
        self.P = np.diag([self.p.init_pos_var, self.p.init_pos_var,
                          self.p.init_yaw_var]).astype(float)
        self.initialized = True
        self.reject_streak = 0
        self.accept_count = 0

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

    # -------------------------------------------------------------- prediction
    def predict(self, dx: float, dy: float, dpsi: float = 0.0,
                dt: float = 0.1) -> bool:
        """Propagate with one LIO map-frame increment.  False = rejected jump."""
        if not self.initialized:
            return False
        if not all(math.isfinite(v) for v in (dx, dy, dpsi, dt)):
            return False
        dist = math.hypot(dx, dy)
        if dist > self.p.max_lio_step or abs(dpsi) > self.p.max_lio_dpsi:
            return False

        psi = float(self.x[2])
        c, s = math.cos(psi), math.sin(psi)
        de = c * dx - s * dy
        dn = s * dx + c * dy

        # Jacobian of the ENU prediction w.r.t. (E, N, psi).
        F = np.array([[1.0, 0.0, -s * dx - c * dy],
                      [0.0, 1.0,  c * dx - s * dy],
                      [0.0, 0.0, 1.0]], dtype=float)

        self.x[0] += de
        self.x[1] += dn
        # ``psi`` is the map->ENU *frame* rotation, not the body yaw.  A body
        # rotation (dpsi) does not rotate the map frame, so it must NOT be
        # added here; global yaw is composed later as yaw_map + psi.
        self.x[2] = wrap_angle(psi)

        # Process noise scales with the travelled distance and the frame time.
        q_pos = (self.p.sigma_trans + self.p.sigma_trans_rel * dist) ** 2
        q_yaw = math.radians(self.p.sigma_yaw_deg) ** 2
        scale = max(1.0, float(dt) / 0.1)
        Q = np.diag([q_pos * scale, q_pos * scale, q_yaw * scale])
        self.P = F @ self.P @ F.T + Q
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
                    allow_yaw: bool = True) -> tuple[float, bool]:
        """Gated position update.  Returns ``(mahalanobis_d2, accepted)``.

        ``allow_yaw=False`` freezes the map->ENU yaw during the update.  A GNSS
        position fix only observes the frame rotation through the direction of
        motion, so on a straight segment the cross-covariance would otherwise
        let noise slowly rotate the global frame.  The node enables yaw updates
        only after enough recent turning.
        """
        if not self.initialized:
            self.initialize(e, n)
            return 0.0, True
        if not (math.isfinite(e) and math.isfinite(n)):
            return float('inf'), False

        sigma = max(self.p.min_sigma_gnss, min(10.0, float(sigma)))
        H = np.array([[1.0, 0.0, 0.0],
                      [0.0, 1.0, 0.0]], dtype=float)
        R = np.diag([sigma ** 2, sigma ** 2])
        y = np.array([float(e) - self.x[0], float(n) - self.x[1]])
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
        # Joseph form keeps P symmetric positive definite.
        IKH = np.eye(3) - K @ H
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
