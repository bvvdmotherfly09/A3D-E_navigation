"""Tests for the robust map<->ENU alignment (no ROS dependency)."""
import math

import numpy as np

from a3d_nav.gnss_align import (
    AlignerParams, GnssAligner, fit_rigid_2d, rotation_2d, wrap_angle)


def _make_pairs(n=40, psi=0.35, t=(3.0, -2.0), noise=0.05, seed=1):
    rng = np.random.default_rng(seed)
    src = np.stack([
        np.linspace(0.0, 18.0, n),
        2.0 * np.sin(np.linspace(0.0, 1.5 * math.pi, n)),
    ], axis=1)
    R = rotation_2d(psi)
    dst = src @ R.T + np.array(t) + rng.normal(0.0, noise, src.shape)
    return src, dst


def test_fit_rigid_2d_recovers_transform():
    src, dst = _make_pairs()
    res = fit_rigid_2d(src, dst)
    assert abs(res.psi - 0.35) < 0.02
    assert abs(res.tx - 3.0) < 0.10
    assert abs(res.ty + 2.0) < 0.10
    assert res.rms < 0.15
    assert res.inlier_ratio > 0.9


def test_fit_rigid_2d_rejects_outliers():
    src, dst = _make_pairs(n=50, noise=0.05, seed=3)
    dst[0] += np.array([10.0, 8.0])
    dst[1] += np.array([-9.0, 6.0])
    dst[2] += np.array([7.0, -7.0])
    res = fit_rigid_2d(src, dst)
    assert abs(res.psi - 0.35) < 0.03
    assert abs(res.tx - 3.0) < 0.15
    assert abs(res.ty + 2.0) < 0.15
    assert res.inlier_ratio > 0.8


def test_wrap_angle():
    assert abs(abs(wrap_angle(3 * math.pi)) - math.pi) < 1e-9
    assert abs(abs(wrap_angle(-3 * math.pi)) - math.pi) < 1e-9
    assert abs(wrap_angle(0.2) - 0.2) < 1e-12


def test_aligner_needs_motion():
    p = AlignerParams(min_pairs=5, min_dist=2.0)
    a = GnssAligner(p)
    for i in range(10):
        a.add(float(i), (0.0, 0.0), 0.0, (0.0, 0.0))
    assert a.fit() is None
    assert a.displacement == 0.0


def test_aligner_fits_after_motion():
    p = AlignerParams(min_pairs=8, min_dist=3.0, max_rms=1.0)
    a = GnssAligner(p)
    psi, t = 0.5, np.array([2.0, -1.0])
    R = rotation_2d(psi)
    for i in range(20):
        x = 0.5 * i
        p_map = np.array([x, 0.1 * x])
        p_enu = R @ p_map + t
        a.add(float(i), p_map, 0.0, p_enu, sigma=1.0)
    res = a.fit()
    assert res is not None
    assert abs(res.psi - psi) < 0.05
    assert abs(res.tx - t[0]) < 0.15
    assert abs(res.ty - t[1]) < 0.15


def test_transform_application():
    src, dst = _make_pairs(n=10)
    res = fit_rigid_2d(src, dst)
    out = res.apply(src)
    assert np.max(np.linalg.norm(out - dst, axis=1)) < 0.5
