import math

import numpy as np

from a3de_deploy.odom_math import (integrate_pose, track_speeds_to_twist,
                                   twist_to_track_rps, wrap_angle)


def test_straight_line_integration():
    x, y, yaw = 0.0, 0.0, 0.0
    for _ in range(100):
        x, y, yaw = integrate_pose(x, y, yaw, 0.26, 0.0, 0.05)
    assert abs(x - 1.3) < 1e-6
    assert abs(y) < 1e-9
    assert abs(yaw) < 1e-9


def test_turn_in_place_keeps_position():
    x, y, yaw = 0.5, -0.2, 0.0
    for _ in range(100):
        x, y, yaw = integrate_pose(x, y, yaw, 0.0, 0.4, 0.05)
    assert abs(x - 0.5) < 1e-9 and abs(y + 0.2) < 1e-9
    assert abs(yaw - 2.0) < 1e-6


def test_yaw_wraps():
    # the convention is [-pi, pi), so odd multiples of pi map to -pi
    assert abs(abs(wrap_angle(3 * math.pi)) - math.pi) < 1e-9
    assert abs(abs(wrap_angle(-3 * math.pi)) - math.pi) < 1e-9
    assert abs(wrap_angle(2 * math.pi)) < 1e-9
    assert abs(wrap_angle(0.1) - 0.1) < 1e-12


def test_track_conversion_round_trip():
    for v, w in [(0.2, 0.0), (0.0, 0.4), (0.26, -0.2), (0.1, 0.15)]:
        l, r = twist_to_track_rps(v, w)
        v2, w2 = track_speeds_to_twist(l, r)
        assert abs(v2 - v) < 1e-9
        assert abs(w2 - w) < 1e-9


def test_track_speeds_match_the_bridge_formula():
    """lower_bridge uses v +- 0.5*omega*gauge; keep the two in step."""
    v, w, gauge, wheel = 0.26, 0.3, 0.15, 0.025
    l, r = twist_to_track_rps(v, w, wheel, gauge)
    assert abs(l - (v - 0.5 * w * gauge) / (2 * math.pi * wheel)) < 1e-12
    assert abs(r - (v + 0.5 * w * gauge) / (2 * math.pi * wheel)) < 1e-12


def test_zero_dt_is_a_noop():
    assert integrate_pose(1.0, 2.0, 0.3, 0.5, 0.5, 0.0) == (1.0, 2.0, 0.3)
