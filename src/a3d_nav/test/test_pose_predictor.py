"""Unit tests for the pose predictor (no ROS, no simulation)."""

import math

import pytest

from a3d_nav.pose_predictor import PosePredictor, PredictorParams, wrap_angle


def make(**kw):
    p = PredictorParams(**kw)
    return PosePredictor(p)


def test_straight_line():
    pp = make()
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    for i in range(10):
        pp.predict(0.05, 0.2, 0.0)
    x, y, yaw = pp.pose()
    assert x == pytest.approx(0.1, abs=1e-9)
    assert y == pytest.approx(0.0, abs=1e-9)
    assert yaw == pytest.approx(0.0, abs=1e-9)


def test_arc():
    # v=0.2 m/s, w=1 rad/s -> radius 0.2 m, 90 deg in pi/2 s.
    pp = make()
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    dt = 0.01
    for _ in range(int((math.pi / 2) / dt)):
        pp.predict(dt, 0.2, 1.0)
    x, y, yaw = pp.pose()
    assert yaw == pytest.approx(math.pi / 2, abs=1e-3)
    assert x == pytest.approx(0.2, abs=1e-3)   # R sin(pi/2)
    assert y == pytest.approx(0.2, abs=1e-3)   # R (1 - cos(pi/2))


def test_dt_cap():
    pp = make(max_dt=0.25)
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    pp.predict(10.0, 1.0, 0.0)          # 10 s clamped to 0.25 s
    x, _, _ = pp.pose()
    assert x == pytest.approx(0.25, abs=1e-9)


def test_hard_reset_overwrites():
    pp = make(max_correction=0.0)      # no cap: test the raw overwrite
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    pp.predict(0.1, 0.3, 0.0)
    err = pp.reset(5.0, -2.0, 1.0, stamp=0.1, wall=0.1)
    assert pp.pose() == pytest.approx((5.0, -2.0, 1.0), abs=1e-9)
    assert err == pytest.approx(math.hypot(5.0 - 0.03, -2.0), abs=1e-6)
    assert pp.pred_err == pytest.approx(err)


def test_soft_reset_blend():
    pp = make(reset_blend=0.5, max_correction=0.0)
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    pp.reset(2.0, 0.0, 0.0, stamp=0.1)
    assert pp.pose()[0] == pytest.approx(1.0)
    pp.reset(2.0, 0.0, 0.0, stamp=0.2)
    assert pp.pose()[0] == pytest.approx(1.5)


def test_yaw_wrap():
    pp = make()
    pp.reset(0.0, 0.0, math.pi - 0.05, stamp=0.0)
    pp.predict(0.2, 0.0, 1.0)            # +0.2 rad crosses pi
    _, _, yaw = pp.pose()
    assert yaw == pytest.approx(-math.pi + 0.15, abs=1e-6)
    assert -math.pi <= yaw <= math.pi
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi, abs=1e-6)


def test_anchor_throttle():
    pp = make(pose_rate_hz=4.0)         # fr1 = 4 Hz -> one anchor per 0.25 s
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    assert not pp.allow_reset(0.10)
    assert not pp.allow_reset(0.24)
    assert pp.allow_reset(0.25)
    pp.reset(0.0, 0.0, 0.0, stamp=0.25)
    assert not pp.allow_reset(0.30)     # same-rate window not elapsed
    assert pp.allow_reset(0.50)


def test_same_frame_is_not_an_anchor():
    pp = make()                         # no throttle, but same stamp is stale
    pp.reset(0.0, 0.0, 0.0, stamp=7.0)
    assert not pp.allow_reset(7.0)
    assert pp.allow_reset(7.1)


def test_rate_estimate():
    pp = make()
    pp.reset(0.0, 0.0, 0.0, stamp=0.0, wall=0.0)
    for i in range(1, 21):
        pp.reset(0.0, 0.0, 0.0, stamp=i * 0.1, wall=i * 0.1)
    assert pp.rate_hz == pytest.approx(10.0, rel=0.05)
    s = pp.stats()
    assert s['resets'] == 21
    assert s['fr1_hz'] == pytest.approx(10.0, rel=0.05)


def test_disabled_does_not_move():
    pp = make(enabled=False)
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    pp.predict(0.5, 1.0, 1.0)
    assert pp.pose() == pytest.approx((0.0, 0.0, 0.0), abs=1e-12)


def test_correction_cap():
    pp = make(max_correction=0.10)
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    err = pp.reset(1.0, 0.0, 0.0, stamp=0.1)       # 1 m LIO jump
    assert err == pytest.approx(1.0, abs=1e-9)      # diagnostic keeps the real gap
    assert pp.pose()[0] == pytest.approx(0.10, abs=1e-9)
    assert pp.clamped == 1
    pp.reset(1.0, 0.0, 0.0, stamp=0.2)              # converges at 10 cm/anchor
    assert pp.pose()[0] == pytest.approx(0.20, abs=1e-9)


def test_small_correction_not_capped():
    pp = make(max_correction=0.10)
    pp.reset(0.0, 0.0, 0.0, stamp=0.0)
    pp.reset(0.03, 0.0, 0.0, stamp=0.1)
    assert pp.pose()[0] == pytest.approx(0.03, abs=1e-9)
    assert pp.clamped == 0
