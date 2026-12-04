"""Robust 2D alignment between the LIO map frame and the GNSS ENU frame.

The navigation stack consumes a *global* ENU pose, but FAST-LIO's world frame
(``map``) is only locally consistent: it starts at an arbitrary yaw and drifts
over long runs.  This module estimates the rigid 2D transform

    p_enu = R(psi) * p_map + t

from paired LIO / GNSS positions.  It is deliberately pure NumPy so it can be
unit tested and reused by the real-robot deployment.

GNSS is single-point in this project (sigma ~ 1-2 m, occasional 10 m
multipath).  The fit therefore uses

* a closed-form Umeyama/Procrustes initialisation,
* IRLS with a Huber weight on the residuals,
* a minimum motion / pair-count gate (yaw is not observable while parked),
* a residual RMS gate so a bad window is never applied.

The online EKF (``enu_kf.py``) is the primary estimator; this module is used to
bootstrap the initial yaw and to re-check a candidate alignment.
"""
from __future__ import annotations

from dataclasses import dataclass
import math

import numpy as np


def wrap_angle(a: float) -> float:
    """Wrap an angle to (-pi, pi]."""
    return (float(a) + math.pi) % (2.0 * math.pi) - math.pi


def rotation_2d(psi: float) -> np.ndarray:
    """2x2 rotation matrix mapping map-frame vectors to ENU-frame vectors."""
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s], [s, c]], dtype=float)


@dataclass
class AlignResult:
    """Result of a robust map->ENU rigid fit."""

    psi: float
    tx: float
    ty: float
    rms: float
    n: int
    inlier_ratio: float = 1.0

    def apply(self, p_map) -> np.ndarray:
        """Transform one (x, y) point (or an (N,2) array) into ENU."""
        p = np.asarray(p_map, dtype=float)
        R = rotation_2d(self.psi)
        if p.ndim == 1:
            return R @ p[:2] + np.array([self.tx, self.ty])
        return p[:, :2] @ R.T + np.array([self.tx, self.ty])

    def apply_yaw(self, yaw_map: float) -> float:
        return wrap_angle(float(yaw_map) + self.psi)


def _weighted_fit(src: np.ndarray, dst: np.ndarray,
                  weights: np.ndarray) -> tuple[float, np.ndarray]:
    """Closed-form 2D rigid fit for fixed weights."""
    w = np.asarray(weights, dtype=float)
    sw = float(w.sum())
    if sw <= 0.0:
        raise ValueError('all weights are zero')
    mu_s = (w[:, None] * src).sum(axis=0) / sw
    mu_d = (w[:, None] * dst).sum(axis=0) / sw
    s = src - mu_s
    d = dst - mu_d
    H = (s * w[:, None]).T @ d           # 2x2 cross-covariance
    psi = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1])
    R = rotation_2d(psi)
    t = mu_d - R @ mu_s
    return psi, t


def fit_rigid_2d(src, dst, weights=None, iterations: int = 6,
                 huber_k: float = 1.5) -> AlignResult:
    """Robust 2D rigid transform mapping ``src`` (map) to ``dst`` (ENU).

    Parameters
    ----------
    src, dst : (N,2) arrays
    weights : optional base weights (e.g. 1/sigma^2)
    iterations : IRLS iterations after the closed-form initialisation
    huber_k : Huber threshold in units of the robust residual scale
    """
    src = np.asarray(src, dtype=float)
    dst = np.asarray(dst, dtype=float)
    if src.shape != dst.shape or src.ndim != 2 or src.shape[1] != 2:
        raise ValueError('src/dst must both be (N,2)')
    n = int(src.shape[0])
    if n < 2:
        raise ValueError('need at least two pairs')

    if weights is None:
        base = np.ones(n, dtype=float)
    else:
        base = np.asarray(weights, dtype=float).copy()
        if base.shape != (n,):
            raise ValueError('weights must have shape (N,)')
        base = np.maximum(base, 1e-12)
    base = base / base.max()

    psi, t = _weighted_fit(src, dst, base)
    w = base.copy()
    resid = dst - (src @ rotation_2d(psi).T + t)
    norm = np.linalg.norm(resid, axis=1)
    for _ in range(max(0, int(iterations))):
        sigma = 1.4826 * float(np.median(np.abs(norm - np.median(norm))))
        sigma = max(sigma, 1e-6)
        delta = huber_k * sigma
        huber = np.minimum(1.0, delta / np.maximum(norm, 1e-12))
        w = base * huber
        psi, t = _weighted_fit(src, dst, w)
        resid = dst - (src @ rotation_2d(psi).T + t)
        norm = np.linalg.norm(resid, axis=1)

    sigma = 1.4826 * float(np.median(np.abs(norm - np.median(norm))))
    sigma = max(sigma, 1e-6)
    inlier = norm <= max(3.0 * sigma, 0.25)   # at least a 0.25 m band
    inlier_ratio = float(inlier.mean()) if n else 0.0
    inlier_norm = norm[inlier] if np.any(inlier) else norm
    rms = float(np.sqrt(np.mean(inlier_norm ** 2))) if inlier_norm.size else 0.0
    return AlignResult(psi=wrap_angle(psi), tx=float(t[0]), ty=float(t[1]),
                       rms=rms, n=n, inlier_ratio=inlier_ratio)


@dataclass
class AlignerParams:
    window_s: float = 60.0
    max_pairs: int = 200
    min_pairs: int = 10
    min_dist: float = 5.0
    max_rms: float = 0.60
    huber_k: float = 1.5


class GnssAligner:
    """Sliding-window robust map->ENU alignment.

    The buffer is fed with one pair per *new* GNSS fix (not per control tick)
    so a 10 Hz fix stream does not bias the window.  ``fit()`` is intended for
    bootstrap and diagnostics; the online pose itself comes from the EKF.
    """

    def __init__(self, params: AlignerParams | None = None) -> None:
        self.p = params or AlignerParams()
        self._stamp: list[float] = []
        self._map: list[np.ndarray] = []
        self._yaw: list[float] = []
        self._enu: list[np.ndarray] = []
        self._sigma: list[float] = []

    def clear(self) -> None:
        self._stamp.clear()
        self._map.clear()
        self._yaw.clear()
        self._enu.clear()
        self._sigma.clear()

    def __len__(self) -> int:
        return len(self._stamp)

    def add(self, stamp: float, p_map, yaw_map: float, p_enu, sigma: float = 1.5) -> None:
        self._stamp.append(float(stamp))
        self._map.append(np.asarray(p_map, dtype=float)[:2].copy())
        self._yaw.append(float(yaw_map))
        self._enu.append(np.asarray(p_enu, dtype=float)[:2].copy())
        self._sigma.append(max(1e-6, float(sigma)))
        # keep a time window and a hard pair cap
        cutoff = self._stamp[-1] - max(1.0, self.p.window_s)
        while self._stamp and self._stamp[0] < cutoff:
            self._pop_front()
        while len(self._stamp) > max(2, self.p.max_pairs):
            self._pop_front()

    def _pop_front(self) -> None:
        self._stamp.pop(0)
        self._map.pop(0)
        self._yaw.pop(0)
        self._enu.pop(0)
        self._sigma.pop(0)

    @property
    def displacement(self) -> float:
        if len(self._map) < 2:
            return 0.0
        a = np.asarray(self._map)
        return float(np.max(np.linalg.norm(a - a[0], axis=1)))

    def fit(self) -> AlignResult | None:
        """Fit the current window, or return None if not observable/too noisy."""
        n = len(self._stamp)
        if n < self.p.min_pairs or self.displacement < self.p.min_dist:
            return None
        src = np.asarray(self._map, dtype=float)
        dst = np.asarray(self._enu, dtype=float)
        sigma = np.asarray(self._sigma, dtype=float)
        try:
            res = fit_rigid_2d(src, dst, weights=1.0 / (sigma ** 2),
                               huber_k=self.p.huber_k)
        except (ValueError, np.linalg.LinAlgError):
            return None
        if res.rms > self.p.max_rms or res.inlier_ratio < 0.6:
            return None
        return res
