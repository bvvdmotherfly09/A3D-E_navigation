import math

import numpy as np

from a3d_nav.a3d_core import (A3DParams, align_up_to_z, evaluate, motion_command,
                              quat_to_matrix, steering_weights)


def plane_points(slope_deg: float, r0: float = 1.1, r1: float = 7.9,
                 width: float = 0.4) -> np.ndarray:
    """Points on z = tan(slope) * x inside the forward sector corridor."""
    xs = np.linspace(r0, r1, 40)
    ys = np.linspace(-width / 2, width / 2, 8)
    X, Y = np.meshgrid(xs, ys)
    Z = np.tan(np.radians(slope_deg)) * X
    return np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)


def flat_disk(n: int = 720, r0: float = 1.1, r1: float = 7.9) -> np.ndarray:
    ang = np.linspace(0, 2 * np.pi, n, endpoint=False)
    rr = np.linspace(r0, r1, 20)
    A, R = np.meshgrid(ang, rr)
    return np.stack([(R * np.cos(A)).ravel(), (R * np.sin(A)).ravel(),
                     np.zeros(A.size)], axis=1)


def test_steering_triangle():
    lam = steering_weights(20, 5, 'triangle')
    assert lam[5] == 1.0
    assert abs(lam[0] - 0.5) < 1e-12      # d=5
    assert abs(lam[10] - 0.5) < 1e-12
    assert lam[15] == 0.0                 # opposite sector
    # symmetry around the goal, wrapping included
    assert abs(lam[4] - lam[6]) < 1e-12
    assert abs(lam[1] - lam[9]) < 1e-12


def test_sigmoid_goal_peak_and_floor():
    lam = steering_weights(24, 0, 'sigmoid', 0.2, 2.0, 1.2, 0.06)
    assert abs(lam[0] - 2.0) < 1e-12
    assert lam[0] > lam[1] > lam[2] > lam[3]
    assert abs(lam[12] - 0.2) < 0.02
    assert abs(lam[1] - lam[23]) < 1e-12


def test_paper_steering_can_be_negative():
    lam = steering_weights(20, 0, 'paper')
    assert lam[0] == 1.0
    assert lam[10] == 0.0
    assert lam[15] < 0.0


def test_leveling():
    up = np.array([math.sin(math.radians(20)), 0.0, math.cos(math.radians(20))])
    R = align_up_to_z(up)
    assert np.allclose(R @ up, [0, 0, 1], atol=1e-9)
    # a vector along the tilt axis stays horizontal
    p = np.array([0.0, 1.0, 0.0])
    assert np.allclose(R @ p, p, atol=1e-9)


def test_quat_yaw():
    R = quat_to_matrix(0.0, 0.0, math.sin(math.pi / 4), math.cos(math.pi / 4))
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-9)


def test_flat_is_traversable():
    p = A3DParams()
    pts = flat_disk()
    res = evaluate(pts, p, 0.0)
    assert res.h.min() > 0.95
    assert abs(res.theta) < 0.1
    assert res.v_ratio > 0.95
    assert res.i_goal == 0


def roll_plane_points(roll_deg: float, r0: float = 1.1, r1: float = 7.9,
                      width: float = 0.4) -> np.ndarray:
    """Points on a lateral slope z = tan(roll) * y (sector 0)."""
    xs = np.linspace(r0, r1, 40)
    ys = np.linspace(-width / 2, width / 2, 8)
    X, Y = np.meshgrid(xs, ys)
    Z = np.tan(np.radians(roll_deg)) * Y
    return np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)


def test_8deg_uphill_pitch_is_traversable():
    p = A3DParams()
    res = evaluate(plane_points(8.0), p, 0.0)
    assert 0.55 < res.h[0] < 0.65        # 1 - 8/20 = 0.60
    assert abs(math.degrees(res.pa[0, 2]) - 8.0) < 1.0
    assert res.candidates[0]


def test_21deg_uphill_is_blocked_by_20deg_limit():
    p = A3DParams()
    res = evaluate(plane_points(21.0), p, 0.0)
    assert res.h[0] == 0.0
    assert not res.candidates[0]


def test_4deg_downhill_is_traversable():
    p = A3DParams()
    res = evaluate(plane_points(-4.0), p, 0.0)
    assert res.h[0] > 0.0
    assert res.candidates[0]


def test_13deg_downhill_is_blocked_by_12deg_limit():
    p = A3DParams()
    res = evaluate(plane_points(-13.0), p, 0.0)
    assert math.degrees(res.pa[0, 2]) < 0.0
    assert res.h[0] == 0.0
    assert not res.candidates[0]


def test_bad_far_cell_truncates_only_farther_cells():
    # Flat for r<4, then a 30-deg slope; near cells must remain usable.
    xs = np.linspace(1.1, 7.9, 60)
    ys = np.linspace(-0.2, 0.2, 8)
    X, Y = np.meshgrid(xs, ys)
    Z = np.where(X < 4.0, 0.0, np.tan(np.radians(30.0)) * (X - 4.0))
    pts = np.stack([X.ravel(), Y.ravel(), Z.ravel()], axis=1)
    p = A3DParams()
    res = evaluate(pts, p, 0.0)
    assert res.h[0] > 0.9                 # near flat cells remain
    assert res.candidates[0]
    assert res.first_bad[0] == 3


def test_roll_limits_are_plus_minus_10deg():
    p = A3DParams()
    ok = evaluate(roll_plane_points(8.0), p, 0.0)
    bad = evaluate(roll_plane_points(11.0), p, 0.0)
    assert ok.h[0] > 0.0 and ok.candidates[0]
    assert bad.h[0] == 0.0 and not bad.candidates[0]


def test_path0_is_body_forward():
    p = A3DParams()
    assert p.n_sectors == 24
    assert abs(p.sector_angle * 0) < 1e-12


def test_flat_path_is_candidate_and_max_attraction():
    p = A3DParams()
    res = evaluate(flat_disk(), p, 0.0)
    assert res.candidates[0]
    assert res.best_path == 0
    assert res.attraction[0] >= np.max(np.where(res.candidates, res.attraction, -1))


def test_25deg_path_is_rejected_by_flatness_threshold():
    p = A3DParams()
    res = evaluate(plane_points(25.0), p, 0.0)
    assert not res.candidates[0]
    assert res.flatness[0] < p.flatness_threshold


def test_30deg_slope_blocks_sector():
    p = A3DParams()
    res = evaluate(plane_points(30.0), p, 0.0)
    assert res.h[0] == 0.0


def test_literal_slope_mode_marks_flat_as_blocked():
    # Reproduces the paper's literal slope equations and their inconsistency.
    p = A3DParams(slope_mode='literal')
    res = evaluate(plane_points(0.0), p, 0.0)
    assert res.h[0] == 0.0


def test_vertical_wall_cell_is_blocked():
    p = A3DParams()
    x = np.full(50, 3.5)
    y = np.linspace(-0.2, 0.2, 50)
    z = np.linspace(0.0, 1.0, 50)
    pts = np.stack([x, y, z], axis=1)
    res = evaluate(pts, p, 0.0)
    assert res.h[0] == 0.0
    assert res.pa[0, 2] == math.pi / 2


def test_side_goal_turns_force():
    p = A3DParams()
    res = evaluate(flat_disk(), p, math.pi / 2)
    assert res.i_goal == p.n_sectors // 4
    assert abs(math.degrees(res.theta) - 90.0) < 2.0


def test_dbscan_occlusion_filter_drops_far_cluster():
    from a3d_nav.a3d_core import occlusion_filter

    p = A3DParams(dbscan_enabled=True, dbscan_eps=0.3, dbscan_min_samples=3,
                  gap_threshold=0.5)
    r1 = np.repeat(np.arange(2.0, 3.6, 0.1), 7)
    l1 = np.tile(np.linspace(-0.3, 0.3, 7), 16)
    r2 = np.repeat(np.arange(5.0, 6.6, 0.1), 7)
    l2 = np.tile(np.linspace(-0.3, 0.3, 7), 16)
    rad = np.concatenate([r1, r2])
    lat = np.concatenate([l1, l2])
    keep, labels, info, gap = occlusion_filter(lat, rad, p)
    assert gap
    assert keep[:len(r1)].all()
    assert not keep[len(r1):].any()


def test_local_map_registration_recovers_translation():
    from a3d_nav.local_map import LocalMap

    m = LocalMap(res=0.1, half_extent=10.0, radius=6.0)
    gx, gy = np.meshgrid(np.arange(-3, 3.01, 0.1), np.arange(-3, 3.01, 0.1))
    gz = -0.7 + 0.10 * gx + 0.05 * gy + 0.15 * np.sin(gx) * np.cos(gy)
    world = np.stack([gx.ravel(), gy.ravel(), gz.ravel()], axis=1)
    m.insert(world, np.zeros(4))

    # robot moved +0.5, +0.2: body points are world points minus the shift
    body = world.copy()
    body[:, 0] -= 0.5
    body[:, 1] -= 0.2
    pose, stats = m.register(body, np.array([0.6, 0.3, 0.0, 0.0]), iters=10, mode="4dof")
    assert abs(pose[0] - 0.5) < 0.06
    assert abs(pose[1] - 0.2) < 0.06
    assert abs(pose[2]) < 0.06


# --------------------------------------------------------------------------- #
# Motion adaptation (theta_R / v_R -> track setpoint)
# --------------------------------------------------------------------------- #
def test_motion_turns_in_place_when_virtual_point_is_off_heading():
    v, w = motion_command(0.05, 0.8, 0.28, 0.18, 1.1, 1.0, 0.8,
                          vp_distance=4.0, vp_bearing=math.radians(90.0))
    assert v == 0.0
    assert w > 0.0


def test_motion_turns_in_place_on_large_error():
    v, w = motion_command(1.5, 0.8, 0.28, 0.18, 1.1, 1.0, 0.8)
    assert v == 0.0
    assert abs(w) > 0.0


def test_motion_drops_the_cruise_floor_close_to_the_virtual_point():
    v_far, _ = motion_command(0.05, 0.05, 0.28, 0.18, 1.1, 1.0, 0.8,
                              vp_distance=6.0, vp_bearing=0.05)
    v_near, _ = motion_command(0.05, 0.05, 0.28, 0.18, 1.1, 1.0, 0.8,
                               vp_distance=2.0, vp_bearing=0.05)
    assert v_far >= 0.18          # cruise floor applies on the open road
    assert v_near < 0.18          # ... but not for the last metres to the point


def test_motion_plain_pursuit_without_a_virtual_point():
    v, w = motion_command(0.1, 0.8, 0.28, 0.18, 1.1, 1.0, 0.8)
    assert 0.18 <= v <= 0.28
    assert w > 0.0


# --------------------------------------------------------------------------- #
# 航向来源：Livox Mid-360 的 IMU 不提供姿态（2026-11-29 实车发现）
# --------------------------------------------------------------------------- #
def test_quat_is_identity_detects_livox_imu():
    from a3d_nav.a3d_core import quat_is_identity
    assert quat_is_identity((0.0, 0.0, 0.0, 1.0))       # Livox 恒发这个
    assert quat_is_identity((0.0, 0.0, 0.0, -1.0))
    assert quat_is_identity(None)
    assert not quat_is_identity((0.0, 0.0, 0.383, 0.924))   # 真转了 45°
    assert not quat_is_identity((0.10, 0.0, 0.0, 0.995))   # 11° 侧倾，超过噪声容差


def test_pick_yaw_falls_back_to_odom_when_imu_has_no_attitude():
    """IMU 只有角速度时，航向必须退回 /odom，否则地图 yaw 会永远钉在 0。"""
    from a3d_nav.a3d_core import pick_yaw
    odom_yaw = math.radians(30.0)
    assert abs(pick_yaw((0.0, 0.0, 0.0, 1.0), odom_yaw) - odom_yaw) < 1e-9
    assert abs(pick_yaw(None, odom_yaw) - odom_yaw) < 1e-9
    # 显式 odom / imu
    assert abs(pick_yaw((0.0, 0.0, 0.383, 0.924), odom_yaw, 'odom')
               - odom_yaw) < 1e-9
    q45 = (0.0, 0.0, math.sin(math.radians(22.5)), math.cos(math.radians(22.5)))
    assert abs(pick_yaw(q45, odom_yaw, 'imu') - math.radians(45.0)) < 1e-9
    # auto 且 IMU 有姿态 → 用 IMU
    assert abs(pick_yaw(q45, odom_yaw, 'auto') - math.radians(45.0)) < 1e-9
