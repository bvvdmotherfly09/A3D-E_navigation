import math

import pytest

from a3d_nav.odom_math import (integrate_pose, integrate_wheel,
                               track_pulses_to_deltas, track_speeds_to_twist,
                               twist_to_track_rps, wrap_angle)

# --------------------------------------------------------------- V3 upstream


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


# ------------------------------------------------- encoder (measured) odometry


def test_wheel_forward_along_heading():
    x, y = integrate_wheel(0.0, 0.0, 0.0, 0.5)
    assert abs(x - 0.5) < 1e-12 and abs(y) < 1e-12
    # heading 90 deg (north): forward displacement goes +y
    x, y = integrate_wheel(1.0, 1.0, math.pi / 2, 0.5)
    assert abs(x - 1.0) < 1e-12 and abs(y - 1.5) < 1e-12
    # heading pi (west): forward displacement goes -x
    x, y = integrate_wheel(1.0, 1.0, math.pi, 0.5)
    assert abs(x - 0.5) < 1e-12 and abs(y - 1.0) < 1e-12


def test_wheel_zero_displacement_is_a_noop():
    assert integrate_wheel(1.0, 2.0, 0.3, 0.0) == (1.0, 2.0)


def test_pulses_one_revolution_equals_wheel_circumference():
    """1980 counts = 1 rev = 2*pi*0.025 m of track travel."""
    d, dyaw = track_pulses_to_deltas(-1980.0, 1980.0)
    assert abs(d - 2 * math.pi * 0.025) < 1e-9
    assert abs(dyaw) < 1e-12          # both tracks the same -> straight


def test_pulses_left_sign_makes_forward_positive():
    """Firmware reports the left motor's rps negated; the counters follow it."""
    forward, _ = track_pulses_to_deltas(-1980.0, 1980.0)
    backward, _ = track_pulses_to_deltas(1980.0, -1980.0)
    assert forward > 0.0
    assert backward < 0.0
    assert abs(forward + backward) < 1e-12


def test_pulses_turn_geometry():
    """Right track only forward -> positive (CCW) yaw, half the distance."""
    d, dyaw = track_pulses_to_deltas(0.0, 1980.0)
    per_rev = 2 * math.pi * 0.025
    assert abs(d - 0.5 * per_rev) < 1e-9
    assert abs(dyaw - per_rev / 0.150) < 1e-9


def test_pulses_and_track_speeds_agree():
    """The encoder path and the rps path must describe the same motion."""
    l_rps, r_rps = 1.2, 1.5
    dt = 0.1
    v, w = track_speeds_to_twist(l_rps, r_rps)
    counts = 1980.0 * dt
    d, dyaw = track_pulses_to_deltas(-l_rps * counts, r_rps * counts)
    assert abs(d - v * dt) < 1e-9
    assert abs(dyaw - w * dt) < 1e-9


def test_pulses_reject_zero_gauge():
    d, dyaw = track_pulses_to_deltas(-1980.0, 1980.0, gauge=0.0)
    assert dyaw == 0.0
    assert abs(d - 2 * math.pi * 0.025) < 1e-9
