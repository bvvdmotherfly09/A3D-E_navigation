"""Pure-function tests for the V1.5 source adapter's body->world transform."""
import math

import numpy as np

from a3d_nav.source_v15 import SourceV15, body_to_world
from a3d_nav.yaw_fusion import YawFusion, YawFusionParams, wrap_angle


def test_identity_pose():
    pts = np.array([[1.0, 2.0, 3.0], [-0.5, 0.25, 0.0]])
    out = body_to_world(pts, np.array([0.0, 0.0, 0.0, 0.0]))
    np.testing.assert_allclose(out, pts)


def test_yaw_90_rotation():
    pts = np.array([[1.0, 0.0, 0.0]])
    out = body_to_world(pts, np.array([10.0, 20.0, 0.5, math.pi / 2.0]))
    # +x body -> +y world
    np.testing.assert_allclose(out, np.array([[10.0, 21.0, 0.5]]), atol=1e-9)


def test_translation_and_z():
    pts = np.array([[0.0, 0.0, 1.0]])
    out = body_to_world(pts, np.array([-3.0, 4.0, 0.2, 0.0]))
    np.testing.assert_allclose(out, np.array([[-3.0, 4.0, 1.2]]), atol=1e-9)


def test_empty():
    out = body_to_world(np.empty((0, 3)), np.zeros(4))
    assert out.shape == (0, 3)


def test_world_to_enu_rigid_transform():
    pts = np.array([[1.0, 0.0, 2.0], [0.0, 1.0, -1.0]])
    out = SourceV15._world_to_enu(pts, math.pi / 2.0, 10.0, 20.0)
    # +x odom -> +y ENU, then translate
    np.testing.assert_allclose(out, np.array([[10.0, 21.0, 2.0],
                                              [9.0, 20.0, -1.0]]),
                               atol=1e-9)


def test_wrap_angle():
    assert abs(wrap_angle(0.0)) < 1e-12
    assert abs(wrap_angle(2.0 * math.pi) - 0.0) < 1e-12
    assert abs(abs(wrap_angle(-math.pi)) - math.pi) < 1e-12
    assert abs(wrap_angle(math.pi + 0.1) - (-math.pi + 0.1)) < 1e-12


def test_static_gyro_bias_is_estimated_and_removed():
    """A stationary biased gyro must not integrate the whole bias into yaw."""
    dt = 0.02
    bias = 0.10
    est = YawFusion(YawFusionParams(
        mode='fused', static_hold=0.5, bias_tau=1.0))
    for i in range(1, 2501):                 # 50 s at 50 Hz
        t = i * dt
        est.update(t, 0.0, bias, 0.0, bias * t)
    assert abs(est.bias - bias) < 5e-3
    # The unavoidable drift during the first static_hold is bounded.
    assert abs(est.yaw) < 0.12


def test_fused_removes_a_static_bias_that_legacy_integrates():
    """The P0 value: same input, legacy drifts, fused stays bounded."""
    dt = 0.02
    bias = 0.05
    legacy = YawFusion(YawFusionParams(mode='imu'))
    fused = YawFusion(YawFusionParams(mode='fused', static_hold=0.5,
                                      bias_tau=1.0))
    for i in range(1, 2001):                 # 40 s at 50 Hz
        t = i * dt
        yaw_imu = bias * t
        legacy.update(t, 0.0, bias, 0.0, yaw_imu)
        fused.update(t, 0.0, bias, 0.0, yaw_imu)
    assert abs(legacy.yaw) > 1.5
    assert abs(fused.yaw) < 0.12


def test_fused_with_zero_bias_matches_the_imu():
    """An ideal IMU must pass through unchanged; fused is opt-in, not a filter
    that invents a correction when there is no bias."""
    dt = 0.02
    est = YawFusion(YawFusionParams(mode='fused', static_hold=999.0))
    for i in range(1, 1001):                 # 20 s at 50 Hz
        t = i * dt
        est.update(t, 0.2, 0.0, 0.0, 0.0)
    assert abs(est.bias) < 1e-9
    assert abs(est.yaw) < 1e-9


def test_imu_mode_is_legacy_passthrough_with_offset():
    est = YawFusion(YawFusionParams(mode='imu', imu_yaw_offset=0.5))
    est.update(1.0, 0.0, 0.0, 0.0, 0.0)
    assert abs(est.yaw - 0.5) < 1e-12
    est.update(1.02, 0.0, 0.0, 0.0, 0.1)
    assert abs(est.yaw - 0.6) < 1e-12


def test_slip_is_detected_without_dragging_yaw():
    """A wheel yaw rate that disagrees with the gyro is flagged, not followed."""
    dt = 0.02
    est = YawFusion(YawFusionParams(
        mode='fused', static_hold=999.0,
        slip_thresh=0.15, slip_hold=0.5))
    for i in range(1, 151):                  # 3 s at 50 Hz
        t = i * dt
        est.update(t, 0.2, 0.0, 0.5, 0.0)    # wheel says turning, gyro says no
    assert est.slip
    assert abs(est.yaw) < 0.35               # not the 1.5 rad of the wheel yaw


def test_large_timestamp_gap_is_not_integrated():
    est = YawFusion(YawFusionParams(mode='fused'))
    est.update(1.0, 0.0, 0.0, 0.0, 0.0)
    yaw = est.yaw
    est.update(2.0, 0.0, 0.0, 0.0, 0.0)      # 1 s > max_dt
    assert est.yaw == yaw


# ------------------------------- 位置修正限速（重锚不许一帧跳 3.5 m，12-10 加）


def _slew_obj(slew_mps):
    import types

    from a3d_nav.enu_kf import EnuEkf
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    return types.SimpleNamespace(ekf=ekf, gnss_slew_mps=slew_mps,
                                 pos_slew=None, _slew_stamp=None)


def test_slew_spreads_a_3p5m_reanchor_over_frames():
    obj = _slew_obj(2.0)
    SourceV15._slew_to(obj, 3.53, 0.0)
    # 排队的那一帧不能立刻跳
    assert abs(obj.ekf.x[0]) < 1e-9
    steps = []
    t = 0.0
    x_prev = float(obj.ekf.x[0])
    for _ in range(30):
        t += 0.1                      # 10 Hz 云帧
        SourceV15._slew_tick(obj, t)
        steps.append(abs(float(obj.ekf.x[0]) - x_prev))
        x_prev = float(obj.ekf.x[0])
    assert abs(obj.ekf.x[0] - 3.53) < 1e-6
    assert obj.pos_slew is None
    # 单帧步长 ≤ 2 m/s * 0.1 s = 0.2 m（+ 尾数）
    assert max(steps) <= 0.2 + 1e-9
    assert abs(sum(steps) - 3.53) < 1e-6


def test_slew_disabled_keeps_the_old_one_frame_jump():
    obj = _slew_obj(0.0)
    SourceV15._slew_to(obj, 3.5, 0.0)
    assert abs(obj.ekf.x[0] - 3.5) < 1e-9
    assert obj.pos_slew is None


# --------------------------- gnss_correct=false：不走 GNSS 位置修正（12-17 加）


def _enu_obj(gnss_correct):
    from collections import deque
    import types

    from a3d_nav.enu_kf import EnuEkf
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, math.pi / 2.0)
    calls = {'delta': 0, 'abs': 0, 'filtered': 0}

    def _g(now):
        calls['filtered'] += 1
        return (now, 0.5, 0.0, 0.3, 5)

    obj = types.SimpleNamespace(
        ekf=ekf, gnss_correct=gnss_correct, pos_slew=None, _slew_stamp=None,
        gnss_update_hz=0.2, last_gnss_update=-1.0, gnss_obs_mode='delta',
        enu_ready=True, last_enu_pose=None, last_enu_stamp=None,
        enu_pred=deque(maxlen=50), _filtered_gnss=_g,
        _gnss_delta_update=lambda s, g: calls.__setitem__('delta', calls['delta'] + 1),
        _gnss_abs_update=lambda s, g: calls.__setitem__('abs', calls['abs'] + 1),
    )
    obj._slew_tick = lambda stamp: SourceV15._slew_tick(obj, stamp)
    return obj, calls


def test_gnss_correct_false_skips_the_position_update():
    obj, calls = _enu_obj(gnss_correct=False)
    out = SourceV15._update_enu(obj, np.array([0.3, 0.0, 0.0, 0.0]), 10.0)
    assert out is not None
    assert calls == {'delta': 0, 'abs': 0, 'filtered': 0}, calls
    assert obj.last_gnss_update == -1.0          # 连"该更新了"都没判
    # 位姿只靠 odom 递推：psi=+90° ⇒ ENU = (−y, x)，位置状态没被 GNSS 动过
    assert abs(obj.ekf.x[0]) < 1e-9 and abs(obj.ekf.x[1]) < 1e-9
    pose_enu = out[0]                            # (e, n, z, yaw)
    assert abs(pose_enu[0]) < 1e-9 and abs(pose_enu[1]) < 1e-9


def test_gnss_correct_true_still_runs_the_delta_update():
    obj, calls = _enu_obj(gnss_correct=True)
    SourceV15._update_enu(obj, np.array([0.3, 0.0, 0.0, 0.0]), 10.0)
    assert calls['delta'] == 1 and calls['filtered'] == 1
    assert obj.last_gnss_update == 10.0
