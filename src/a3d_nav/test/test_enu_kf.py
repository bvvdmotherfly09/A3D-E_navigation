"""Tests for the ENU EKF (LIO increment prediction + gated GNSS update)."""
import math

import numpy as np

from a3d_nav.enu_kf import EnuEkf, EnuEkfParams, zupt_increment


def _straight_step(ekf, dx, dy, dpsi=0.0, n=1, dt=0.1):
    for _ in range(n):
        assert ekf.predict(dx, dy, dpsi, dt)


def test_initialize_and_predict_identity():
    ekf = EnuEkf()
    ekf.initialize(10.0, -4.0, 0.0)
    _straight_step(ekf, 0.028, 0.0, n=10)
    assert abs(ekf.x[0] - (10.0 + 0.28)) < 1e-6
    assert abs(ekf.x[1] + 4.0) < 1e-6
    assert abs(ekf.x[2]) < 1e-9


def test_predict_rotates_by_psi():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, math.pi / 2.0)
    # map +x is ENU +y when psi = +90 deg
    _straight_step(ekf, 0.1, 0.0)
    assert abs(ekf.x[0]) < 1e-6
    assert abs(ekf.x[1] - 0.1) < 1e-6


def test_body_yaw_increment_does_not_rotate_map_frame():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    _straight_step(ekf, 0.1, 0.0, dpsi=0.3)
    assert abs(ekf.x[2]) < 1e-9
    # global yaw is composed outside: yaw_map + psi
    assert abs((0.3 + ekf.x[2]) - 0.3) < 1e-9


def test_gnss_update_reduces_covariance():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    p0 = ekf.P[0, 0]
    d2, ok = ekf.update_gnss(0.0, 0.0, 1.5)
    assert ok
    assert d2 < 9.21
    assert ekf.P[0, 0] < p0


def test_ten_metre_jump_rejected():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    # let the filter settle on the true position
    for _ in range(20):
        ekf.predict(0.028, 0.0)
        assert ekf.update_gnss(ekf.x[0], ekf.x[1], 1.0)[1]
    x_before = ekf.position.copy()
    d2, ok = ekf.update_gnss(10.0, 10.0, 1.0)
    assert not ok
    assert d2 > 9.21
    assert np.allclose(ekf.position, x_before)
    assert ekf.reject_streak == 1


def test_reanchor_moves_position_and_inflates_covariance():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    ekf.predict(0.028, 0.0)
    ekf.reanchor(4.0, -3.0)
    assert abs(ekf.x[0] - 4.0) < 1e-9
    assert abs(ekf.x[1] + 3.0) < 1e-9
    assert ekf.P[0, 0] >= 4.0


def test_transform_map_pose_roundtrip():
    ekf = EnuEkf()
    ekf.initialize(10.0, 5.0, 0.3)
    x_map, y_map, yaw_map = 2.0, -1.0, 0.1
    e, n, yaw_enu = ekf.map_to_enu(x_map, y_map, yaw_map)
    psi, tx, ty = ekf.transform_map_pose(x_map, y_map, yaw_map)
    c, s = math.cos(psi), math.sin(psi)
    assert abs(c * x_map - s * y_map + tx - e) < 1e-9
    assert abs(s * x_map + c * y_map + ty - n) < 1e-9
    assert abs(yaw_enu - 0.4) < 1e-9


def test_lio_jump_rejected():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    assert not ekf.predict(10.0, 0.0, 0.0)
    assert not ekf.predict(0.0, 0.0, 2.0)


def test_sigma_from_covariance():
    p = EnuEkfParams(sigma_gnss=2.0, min_sigma_gnss=0.3)
    ekf = EnuEkf(p)
    assert abs(ekf.gnss_sigma(0.0, 0.0) - 2.0) < 1e-9
    assert abs(ekf.gnss_sigma(4.0, 4.0) - 2.0) < 1e-9
    assert abs(ekf.gnss_sigma(100.0, 100.0) - 10.0) < 1e-9


def test_freeze_yaw_update():
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    for _ in range(10):
        ekf.predict(0.028, 0.0)
    ekf.update_gnss(1.0, 0.0, 1.0, allow_yaw=False)
    assert abs(ekf.psi) < 1e-12


def test_noise_and_ten_metre_jump_sequence():
    """1 m GNSS noise + a 10 m jump for 5 s must not move the estimate 10 m."""
    rng = np.random.default_rng(4)
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    true_x = 0.0
    for k in range(300):
        step = 0.028
        true_x += step
        # LIO has a 1% scale error: the filter must absorb it with GNSS.
        ekf.predict(step * 1.01, 0.0)
        z = true_x + rng.normal(0.0, 1.0)
        if 100 <= k < 150:       # 10 m multipath step for 5 s
            z += 10.0
        ekf.update_gnss(z, rng.normal(0.0, 1.0), 1.0)
    # after the jump ends the estimate must be within a few metres, not 10 m.
    assert abs(ekf.x[0] - true_x) < 3.0
    assert ekf.reject_streak < 200


def test_zupt_rotation_only_keeps_yaw():
    assert zupt_increment(1.2, -0.4, 0.3, 0.0, 0.6) == (0.0, 0.0, 0.3)


def test_zupt_standstill_zeroes_everything():
    assert zupt_increment(1.2, -0.4, 0.3, 0.0, 0.01) == (0.0, 0.0, 0.0)


def test_zupt_passthrough_when_driving():
    assert zupt_increment(1.2, -0.4, 0.3, 0.2, 0.0) == (1.2, -0.4, 0.3)
