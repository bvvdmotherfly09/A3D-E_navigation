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


# ------------------------------------- IMU 短窗积分校验履带 raw delta（12-10 加）


def test_gyro_yaw_integral_trapezoid():
    from a3d_nav.odom_math import gyro_yaw_integral
    # 常速 0.5 rad/s 跑 0.3 s → 0.15 rad
    s = [(0.0, 0.5), (0.1, 0.5), (0.2, 0.5), (0.3, 0.5)]
    assert abs(gyro_yaw_integral(s, 0.3, 0.3) - 0.15) < 1e-9
    # 变速：0.0→0.2 线性，0.5 s → 平均 0.1 * 0.5 = 0.05
    s = [(0.0, 0.0), (0.5, 0.2)]
    assert abs(gyro_yaw_integral(s, 0.5, 0.5) - 0.05) < 1e-9


def test_gyro_yaw_integral_needs_two_samples():
    from a3d_nav.odom_math import gyro_yaw_integral
    assert gyro_yaw_integral([], 1.0, 0.3) is None
    assert gyro_yaw_integral([(1.0, 0.5)], 1.0, 0.3) is None
    # 窗口外的样本不算
    s = [(0.0, 0.5), (0.1, 0.5)]
    assert gyro_yaw_integral(s, 1.0, 0.3) is None


def test_gyro_yaw_integral_skips_long_gaps():
    from a3d_nav.odom_math import gyro_yaw_integral
    # 中间 1 s 空档（> max_dt）不积分，不能凭空补角度
    s = [(0.0, 0.5), (1.0, 0.5), (1.1, 0.5)]
    v = gyro_yaw_integral(s, 1.1, 2.0)
    assert abs(v - 0.05) < 1e-9


def test_validate_track_delta_accepts_normal_turning():
    from a3d_nav.odom_math import validate_track_delta
    ok, why = validate_track_delta(0.05, 0.045)
    assert ok and why == ''


def test_validate_track_delta_rejects_in_place_slip():
    from a3d_nav.odom_math import validate_track_delta
    # 履带说转了 0.05 rad，陀螺短窗只积出 0.005 rad → 原地打滑
    ok, why = validate_track_delta(0.05, 0.005)
    assert not ok and why == 'yaw_slip'


def test_validate_track_delta_ignores_tiny_yaw():
    from a3d_nav.odom_math import validate_track_delta
    # 直行（dyaw 小于 eps）不判，哪怕陀螺是 0
    ok, why = validate_track_delta(0.002, 0.0)
    assert ok and why == ''


def test_validate_track_delta_passes_without_imu():
    from a3d_nav.odom_math import validate_track_delta
    ok, why = validate_track_delta(0.05, None)
    assert ok and why == ''


def test_validate_track_delta_tolerance_on_gauge_mismatch():
    """实测 |gyro|/|dyaw_enc| 中位 0.73（履带换算 gauge 偏小），不能误杀。"""
    from a3d_nav.odom_math import validate_track_delta
    ok, _ = validate_track_delta(0.05, 0.73 * 0.05)
    assert ok
