"""Tests for the ENU EKF (LIO increment prediction + gated GNSS update)."""
import math

import numpy as np

from a3d_nav.enu_kf import (EnuEkf, EnuEkfParams, estimate_frame_psi,
                            rotate_goal_xy, wrap_angle, windowed_gnss,
                            zupt_increment)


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


# ---------------------------------------------------------------- 0.2 Hz 观测
def test_windowed_gnss_mean_reduces_sigma():
    """5 个 1 m 噪声的 fix 取均值 → sigma 降 1/sqrt(5)，质心时刻是平均时间。"""
    from a3d_nav.enu_kf import windowed_gnss
    hist = [(10.0 + i, 1.0 * i, -0.5 * i, 1.0) for i in range(5)]
    cen, e, n, sig, nfix = windowed_gnss(hist, 14.0, window_s=5.0,
                                        min_fixes=3, max_age=2.0)
    assert nfix == 5
    assert abs(cen - 12.0) < 1e-9                 # (10+11+12+13+14)/5
    assert abs(e - 2.0) < 1e-9                    # 0+1+2+3+4 = 10 → /5
    assert abs(n + 1.0) < 1e-9
    assert abs(sig - max(0.3, 1.0 / math.sqrt(5))) < 1e-9


def test_windowed_gnss_skips_when_too_few_or_stale():
    from a3d_nav.enu_kf import windowed_gnss
    # 窗口内只有 2 个点（min_fixes=3）→ 不修正
    assert windowed_gnss([(1.0, 0, 0, 1.0), (2.0, 0, 0, 1.0)], 2.0,
                         window_s=5.0, min_fixes=3) is None
    # 最新 fix 已经 3 s 前（max_age=2.0）→ 不修正
    hist = [(0.0, 0, 0, 1.0), (1.0, 0, 0, 1.0), (2.0, 0, 0, 1.0)]
    assert windowed_gnss(hist, 5.0, window_s=5.0, min_fixes=3, max_age=2.0) is None
    # 窗口外的老点不算数
    hist = [(0.0, 9, 9, 1.0), (10.0, 0, 0, 1.0), (11.0, 0, 0, 1.0), (12.0, 0, 0, 1.0)]
    out = windowed_gnss(hist, 12.0, window_s=5.0, min_fixes=3, max_age=2.0)
    assert out is not None and abs(out[1]) < 1e-9


def test_windowed_gnss_ignores_future_fixes():
    """离线回放时 hist 里可能有整段 bag 的 fix，不能拿未来的观测。"""
    from a3d_nav.enu_kf import windowed_gnss
    hist = [(1.0 + i, 0.0, 0.0, 1.0) for i in range(10)]   # 到 10 s
    out = windowed_gnss(hist, 3.0, window_s=5.0, min_fixes=3, max_age=2.0)
    assert out is not None
    assert abs(out[0] - 2.0) < 1e-9                       # 只用 1,2,3 s


def test_reject_then_inflate_recovers():
    """连续被拒 → 放大位置方差 → 同一偏差的观测最终能进来。"""
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    for _ in range(10):
        ekf.predict(0.028, 0.0)
        ekf.update_gnss(ekf.x[0], ekf.x[1], 0.6)          # 先收敛
    # 真实位置突然跳到 3 m 外（外部重定位 / 拖车），一开始应被拒
    accepted = False
    for _ in range(6):
        d2, ok = ekf.update_gnss(3.0, 0.0, 0.6)
        if ok:
            accepted = True
            break
        ekf.inflate_position(4.0)
    assert accepted, '一直放大方差也应该能重新锁上'
    # 第一次进来时增益还小（P 被放大到有限值，R=0.36），继续正常更新应收敛过去
    for _ in range(8):
        ekf.update_gnss(3.0, 0.0, 0.6)
    assert abs(ekf.x[0] - 3.0) < 0.2, f'x={ekf.x[0]:.2f}'


def test_scale_state_learns_over_reading_odometry():
    """里程计多算 25%（草地打滑）时，尺度状态应收敛到约 0.8。"""
    rng = np.random.default_rng(7)
    p = EnuEkfParams(enable_scale=True, sigma_scale=0.001,
                     sigma_trans=0.05, sigma_trans_rel=0.05,
                     sigma_gnss=1.0, min_sigma_gnss=0.6)
    ekf = EnuEkf(p)
    step_true = 0.025                    # 每帧真实前进 2.5 cm
    step_odom = step_true / 0.8          # 里程计报 3.1 cm
    true_x = 0.0
    ekf.initialize(0.0, 0.0, 0.0)
    fix = []
    t = 0.0
    for k in range(1000):                # 10 Hz × 100 s
        true_x += step_true
        ekf.predict(step_odom, 0.0, 0.0, 0.1)
        t += 0.1
        fix.append((t, true_x + rng.normal(0.0, 0.8), 0.0, 0.8))
        if int(round(t * 10)) % 50 == 0:                    # 0.2 Hz
            from a3d_nav.enu_kf import windowed_gnss
            g = windowed_gnss(fix, t, window_s=5.0, min_fixes=3, max_age=2.0)
            if g is not None:
                ekf.update_gnss(g[1], g[2], g[3], allow_yaw=False)
    assert abs(ekf.odom_scale - 0.8) < 0.12, f'scale={ekf.odom_scale:.3f}'
    assert abs(ekf.x[0] - true_x) < 1.0, f'x={ekf.x[0]:.2f} true={true_x:.2f}'


# --------------------------------------------------------------- 增量观测模式
def _drive(ekf, step, n, dt=0.1):
    """走 n 帧，每帧车体系 x 方向 step 米（psi=0 → 就是 ENU +x）。"""
    for _ in range(n):
        assert ekf.predict(step, 0.0, 0.0, dt)


def test_delta_update_removes_odom_scale_error():
    """里程计多报 10%，位移观测把它一次截掉（绝对观测做不到这么干净）。"""
    ekf = EnuEkf(EnuEkfParams(gate_chi2=13.8))
    ekf.initialize(0.0, 0.0, 0.0)
    _drive(ekf, 0.11, 100)                  # 真实走了 10 m，里计报了 11 m
    assert abs(ekf.x[0] - 11.0) < 0.2
    d2, ok = ekf.update_gnss_delta(10.0, 0.0, 0.30,
                                   anchor_e=0.0, anchor_n=0.0,
                                   pred_e=11.0, pred_n=0.0)
    assert ok, d2
    assert abs(ekf.x[0] - 10.0) < 0.1, ekf.x[0]
    assert abs(ekf.x[1]) < 1e-6


def test_delta_update_ignores_common_mode_bias():
    """GNSS 整体带 (5, 3) m 的共模偏置时，轨迹与无偏置时**逐点相同**。

    这是增量观测的核心卖点：偏置在 dz 的差分里相消，绝对值根本没进状态。
    """
    def run(bias_e, bias_n):
        ekf = EnuEkf(EnuEkfParams(gate_chi2=13.8))
        ekf.initialize(bias_e, bias_n, 0.0)
        g_prev = (bias_e, bias_n)            # 锚点窗口的 GNSS 均值
        a_pe, a_pn = float(ekf.x[0]), float(ekf.x[1])
        for k in range(1, 6):                # 5 格 × 20 s
            _drive(ekf, 0.11, 100)           # 里程计报 11 m，真实 10 m
            pred_e, pred_n = float(ekf.x[0]), float(ekf.x[1])
            g_now = (bias_e + 10.0 * k, bias_n)   # GNSS 报告的绝对位置（含偏置）
            ekf.update_gnss_delta(g_now[0] - g_prev[0], g_now[1] - g_prev[1],
                                  0.30, a_pe, a_pn, pred_e, pred_n)
            shift = ekf.x[:2] - np.array([pred_e, pred_n])
            a_pe, a_pn = pred_e + shift[0], pred_n + shift[1]
            g_prev = g_now
        return ekf

    a = run(0.0, 0.0)
    b = run(5.0, 3.0)
    # 形状完全一致，只差初始化时的那个常数（= 共模偏置本身）
    assert abs((b.x[0] - a.x[0]) - 5.0) < 1e-6
    assert abs((b.x[1] - a.x[1]) - 3.0) < 1e-6
    # 两者都跟着真实位移走：5 格 × 10 m
    assert abs((a.x[0]) - 50.0) < 0.5


def test_delta_update_rejects_inconsistent_jump():
    """位移残差 10 m（多径跳变/坐标跳变）必须被卡方门挡住。"""
    ekf = EnuEkf(EnuEkfParams(gate_chi2=13.8))
    ekf.initialize(0.0, 0.0, 0.0)
    ekf.reset_anchor_cov(0.6 ** 2)          # 锚点相对方差 = 窗口均值噪声
    # 先正常修两格，把 P 收到实测量级
    for k in range(2):
        _drive(ekf, 0.1, 100)
        pred = float(ekf.x[0])
        assert ekf.update_gnss_delta(10.0, 0.0, 0.30, 10.0 * k, 0.0,
                                     pred, 0.0)[1]
    _drive(ekf, 0.1, 100)
    x_before = ekf.position.copy()
    d2, ok = ekf.update_gnss_delta(30.0, 0.0, 0.30,
                                   anchor_e=20.0, anchor_n=0.0,
                                   pred_e=float(ekf.x[0]), pred_n=0.0)
    assert not ok
    assert d2 > 13.8
    assert np.allclose(ekf.position, x_before)


def test_delta_update_does_not_claim_absolute_accuracy():
    """增量观测不改善绝对精度：pos_sigma 会降，pos_sigma_abs 不会。"""
    ekf = EnuEkf(EnuEkfParams(gate_chi2=13.8))
    ekf.initialize(0.0, 0.0, 0.0)
    ekf.set_abs_var(0.6 ** 2)
    _drive(ekf, 0.1, 100)
    rel0 = ekf.pos_sigma
    for k in range(1, 4):
        pred = float(ekf.x[0])
        ekf.update_gnss_delta(10.0, 0.0, 0.30, 10.0 * (k - 1), 0.0,
                              pred, 0.0)
        _drive(ekf, 0.1, 100)
    assert ekf.pos_sigma < rel0 + 1e-9          # 相对精度确实变好了
    assert ekf.pos_abs_var == 0.6 ** 2          # 共模偏置没有被"修掉"
    assert ekf.pos_sigma_abs >= math.sqrt(0.6 ** 2) - 1e-9
    assert ekf.pos_sigma_abs > ekf.pos_sigma    # 绝对 σ 仍是偏置量级


def test_shift_position_inflates_variance():
    """无信息地挪状态必须往 P 里补回 d·dᵀ，否则下一次会被自己的门拒掉。"""
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, 0.0)
    p0 = float(ekf.P[0, 0])
    ekf.shift_position(1.0, 0.0)
    assert abs(ekf.x[0] - 1.0) < 1e-12
    assert abs(float(ekf.P[0, 0]) - (p0 + 1.0)) < 1e-12
    assert abs(float(ekf.P[0, 1])) < 1e-12


def test_windowed_gnss_centroid_is_the_representative_time():
    """窗口均值的代表时刻是各 fix 时间戳的均值（延迟观测对齐要用它）。"""
    # stamp 10..20 各一个 fix，值 e = i（按时戳递增 1 m）
    hist = [(10.0 + i, float(i), 0.0, 0.5) for i in range(11)]
    out = windowed_gnss(hist, 20.0, window_s=5.0, min_fixes=3, max_age=2.0)
    assert out is not None
    cen, e, n, sig, nfix = out
    # 窗口 = [15, 20] → 6 个 fix，质心时刻 17.5 s，均值 7.5（i=5..10）
    assert nfix == 6
    assert abs(cen - 17.5) < 1e-9
    assert abs(e - 7.5) < 1e-9


# ------------------------------------------------------- odom→ENU 帧旋转标定
def test_estimate_frame_psi_recovers_rotation():
    """d_gnss = R(psi) d_odom，反解 psi。"""
    for deg in (0.0, 30.0, -105.0, 167.0, -179.0):
        psi = math.radians(deg)
        d_o = np.array([3.0, -1.5])
        c, s = math.cos(psi), math.sin(psi)
        d_g = np.array([c * d_o[0] - s * d_o[1], s * d_o[0] + c * d_o[1]])
        got = estimate_frame_psi(d_o, d_g, min_dist=1.0)
        assert got is not None
        err = abs(wrap_angle(got - psi))
        assert err < 1e-9, (deg, math.degrees(got))


def test_estimate_frame_psi_rejects_short_baseline():
    """位移太短时方向噪声占主导，宁可返回 None 也不要瞎给。"""
    assert estimate_frame_psi((0.1, 0.0), (0.1, 0.0), min_dist=5.0) is None
    assert estimate_frame_psi((float('nan'), 0.0), (1.0, 0.0)) is None
    assert estimate_frame_psi((0.0, 0.0), (10.0, 0.0), min_dist=0.0) is None


def test_psi_error_breaks_delta_observation():
    """帧旋转错 10° 时，10 m 的位移观测会报出 1.7 m 的假残差。

    这就是为什么增量观测必须先把 initial_psi 标定出来（节点里 gnss_psi_auto）。
    """
    ekf = EnuEkf()
    ekf.initialize(0.0, 0.0, math.radians(-10.0))    # psi 错 10°
    _drive(ekf, 0.1, 100)                            # 里程计说走了 10 m
    resid = math.hypot(10.0 - ekf.x[0], 0.0 - ekf.x[1])
    assert 1.5 < resid < 1.9, resid


# ------------------------------------------------- 启动朝向协议 / 目标重新配准
def test_north_startup_protocol_makes_imu_forward_north():
    """协议：开机车头朝正北 ⇒ psi=+90° ⇒ 车体前进方向在 ENU 里就是 +N。"""
    psi = math.pi / 2.0                       # 启动协议值
    ekf = EnuEkf(EnuEkfParams(enable_scale=False))
    ekf.initialize(0.0, 0.0, psi)
    _drive(ekf, 0.1, 100)                     # 车体 x 方向走 10 m（车头朝北）
    assert abs(ekf.x[0]) < 1e-6, ekf.x[0]     # E 不动
    assert abs(ekf.x[1] - 10.0) < 0.2, ekf.x[1]   # N 走 10 m
    # 车体朝右（yaw_map=+90°=朝西）→ ENU 航向 = yaw_map + psi = 180° = 西
    e, n, yaw = ekf.map_to_enu(0.0, 0.0, math.pi / 2.0)
    assert abs(abs(wrap_angle(yaw)) - math.pi) < 1e-9, math.degrees(yaw)
    # 反过来：psi=0（不按协议、也不标定）时，同样的前进方向是"东"，错 90°
    ekf0 = EnuEkf(EnuEkfParams(enable_scale=False))
    ekf0.initialize(0.0, 0.0, 0.0)
    _drive(ekf0, 0.1, 100)
    assert abs(ekf0.x[0] - 10.0) < 0.2 and abs(ekf0.x[1]) < 1e-6


def test_estimate_frame_psi_recovers_the_protocol_value():
    """按协议摆车（车头朝北）直行 → 标定出来的 psi 就是 +90°。"""
    d_o = (5.0, 0.0)                          # 里程计：车体 x 走 5 m
    d_g = (0.0, 5.0)                          # GNSS：向北 5 m
    got = estimate_frame_psi(d_o, d_g)
    assert got is not None
    assert abs(wrap_angle(got - math.pi / 2.0)) < 1e-9, math.degrees(got)


def test_goal_reregistration_keeps_the_world_point():
    """帧旋转改了 Δ 之后，目标要绕**车当前位置**转回 Δ，世界位置不变。"""
    # 车在 ENU (2, 1)，目标在 (12, 1)（东 10 m）。psi 从协议值 +90° 修到 +95°
    pivot = (2.0, 1.0)
    goal = (12.0, 1.0)
    dpsi = math.radians(5.0)
    gx, gy = rotate_goal_xy(goal[0], goal[1], pivot[0], pivot[1], dpsi)
    # 相对矢量转了 +5°：距离不变、方位角 +5°
    r0 = math.hypot(goal[0] - pivot[0], goal[1] - pivot[1])
    r1 = math.hypot(gx - pivot[0], gy - pivot[1])
    assert abs(r0 - r1) < 1e-9, (r0, r1)
    a0 = math.atan2(goal[1] - pivot[1], goal[0] - pivot[0])
    a1 = math.atan2(gy - pivot[1], gx - pivot[0])
    assert abs(wrap_angle(a1 - a0 - dpsi)) < 1e-9
    # 再转回来必须回到原点（可逆）
    bx, by = rotate_goal_xy(gx, gy, pivot[0], pivot[1], -dpsi)
    assert abs(bx - goal[0]) < 1e-9 and abs(by - goal[1]) < 1e-9
    # Δ=0 时不动
    assert rotate_goal_xy(goal[0], goal[1], *pivot, 0.0) == goal


# --------------------------------------------- GNSS 原始 fix 级门控 + 平滑


def test_gnss_filter_passes_and_smooths():
    from a3d_nav.enu_kf import GnssFixFilter
    f = GnssFixFilter(max_step=2.0, max_rate=1.0, alpha=0.5)
    out, why = f.update(0.0, 0.0, 0.0)            # 第一条：直接收
    assert out is not None and why == ''
    assert out == (0.0, 0.0)
    out, why = f.update(1.0, 0.1, 0.0)            # 平滑：0.5*0 + 0.5*0.1
    assert why == '' and abs(out[0] - 0.05) < 1e-12
    assert f.accepts == 2 and f.jumps == 0


def test_gnss_filter_rejects_a_big_jump():
    from a3d_nav.enu_kf import GnssFixFilter
    f = GnssFixFilter(max_step=2.0, max_rate=1.0, alpha=0.5, max_streak=0)
    f.update(0.0, 0.0, 0.0)
    out, why = f.update(1.0, 20.0, 0.0)           # 20 m 跳变 → 拒
    assert out is None and why == 'jump'
    assert f.jumps == 1 and f.streak == 1
    # 被拒的 fix 不影响基准：下一条回到正常位置仍被接受
    out, why = f.update(2.0, 0.1, 0.0)
    assert out is not None and why == '' and f.streak == 0


def test_gnss_filter_widens_gate_when_gap_is_long():
    from a3d_nav.enu_kf import GnssFixFilter
    f = GnssFixFilter(max_step=2.0, max_rate=1.0, alpha=1.0, max_streak=0)
    f.update(0.0, 0.0, 0.0)
    # 30 s 没 fix（丢星）：按 1 m/s 放宽到 30 m，10 m 的位移应当接受
    out, why = f.update(30.0, 10.0, 0.0)
    assert out is not None and why == ''


def test_gnss_filter_reseeds_after_max_streak():
    from a3d_nav.enu_kf import GnssFixFilter
    f = GnssFixFilter(max_step=2.0, max_rate=1.0, alpha=0.5, max_streak=3)
    f.update(0.0, 0.0, 0.0)
    for i in range(3):
        out, why = f.update(1.0 + i, 50.0, 0.0)
        assert out is None and why == 'jump'
    out, why = f.update(10.0, 50.0, 0.0)          # 连拒满 3 条 → 重设基准
    assert out is not None and why == 'reseed'
    assert f.reseeds == 1 and f.streak == 0
    assert out == (50.0, 0.0)                     # 平滑器也复位
