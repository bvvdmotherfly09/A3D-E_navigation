"""Gravity-direction low-pass used by ``SourceV15`` (``gravity_lpf_tau``).

This is the board port of the fix validated on the M2 surface on 2026-11-30:
the instantaneous accelerometer direction rotates frame to frame, and every
levelled scan carries that jitter into the map's z (and into the slope gate).
"""
import math

import numpy as np

from a3d_nav.source_v15 import smooth_up


def tilt(deg: float, axis: str = 'y') -> np.ndarray:
    """Unit vector tilted ``deg`` off +z about ``axis``."""
    a = math.radians(deg)
    if axis == 'y':
        return np.array([math.sin(a), 0.0, math.cos(a)])
    return np.array([0.0, math.sin(a), math.cos(a)])


def test_zero_tau_is_the_upstream_behaviour():
    """tau=0 must reproduce V3 exactly: the current sample, normalised."""
    acc = np.array([0.0, 0.0, 9.80665])
    out = smooth_up(acc, np.array([1.0, 0.0, 0.0]), 0.005, 0.0)
    assert np.allclose(out, [0.0, 0.0, 1.0])


def test_output_is_unit_length():
    for deg in (0.0, 2.0, -7.0, 30.0):
        prev = None
        for _ in range(50):
            prev = smooth_up(tilt(deg), prev, 0.005, 0.3)
        assert abs(float(np.linalg.norm(prev)) - 1.0) < 1e-12


def test_converges_to_a_steady_sample():
    prev = None
    for _ in range(400):                       # 2 s at 200 Hz
        prev = smooth_up(tilt(3.0), prev, 0.005, 0.3)
    assert abs(math.degrees(math.asin(prev[0])) - 3.0) < 0.05


def test_jitter_is_attenuated():
    """Alternating +-2 deg must come out much flatter than the raw input."""
    prev = None
    outs, raws = [], []
    for i in range(600):
        sample = tilt(2.0 if i % 2 else -2.0)
        prev = smooth_up(sample, prev, 0.005, 0.3)
        if i > 100:                            # past the transient
            outs.append(math.degrees(math.asin(prev[0])))
            raws.append(math.degrees(math.asin(sample[0])))
    assert np.std(outs) < 0.25 * np.std(raws)
    assert abs(float(np.mean(outs))) < 0.5     # centred on the true (0 deg) up


def test_restarts_on_a_stale_dt():
    prev = smooth_up(tilt(0.0), None, 0.005, 0.3)
    out = smooth_up(tilt(20.0), prev, 1.0, 0.3)   # dt > 0.5 s: restart
    assert abs(math.degrees(math.asin(out[0])) - 20.0) < 1e-6


def test_a_gap_resets_the_time_constant():
    prev = smooth_up(tilt(0.0), None, 0.005, 0.3)
    out = smooth_up(tilt(20.0), prev, 0.0, 0.3)   # dt == 0: restart
    assert abs(math.degrees(math.asin(out[0])) - 20.0) < 1e-6


def test_zero_acceleration_keeps_the_previous_estimate():
    prev = tilt(5.0)
    assert np.allclose(smooth_up(np.zeros(3), prev, 0.005, 0.3), prev)
    assert smooth_up(np.zeros(3), None, 0.005, 0.3) is None


def test_non_finite_acceleration_keeps_the_previous_estimate():
    prev = tilt(5.0)
    assert np.allclose(
        smooth_up(np.array([np.nan, 0.0, 1.0]), prev, 0.005, 0.3), prev)


def test_flips_when_the_driver_reports_down_pointing_g():
    """Some drivers report -g on z at rest; both must yield up = +z."""
    up_a = smooth_up(np.array([0.0, 0.0, 9.80665]), None, 0.005, 0.3)
    up_b = smooth_up(np.array([0.0, 0.0, -9.80665]), None, 0.005, 0.3)
    assert np.allclose(up_a, up_b)
    assert up_a[2] > 0.0
