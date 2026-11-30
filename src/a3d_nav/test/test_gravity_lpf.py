"""M2 回归测试：重力方向必须低通，否则融合地图的逐格高程会被抹开。

现场证据（`bags/a3d_20261130_122621`）：

* `/livox/imu` 加速度计倾角抖动：pitch 1 s 窗 std **2.64°**、roll **3.43°**
  （合成 4.33°）——`_gravity_up()` 以前直接拿这个瞬时值做水平化；
* 真实融合地图的 0.20 m 小格 `|Δz|` 随距离**线性**增长
  （1–2 m: 0.063 → 3–4 m: 0.208 → 6–9 m: 0.432 m），反解角度误差 **2.4–2.6°**，
  与上面的抖动对得上 ⇒ 高程误差就是 `r · σ_angle`；
* 逐格 z 极差因此从"单帧 0.100 m"退化到"融合图 0.315–0.436 m"，
  `max_cell_height_range = 0.45 m` 把 **17%–47%** 的 cell 判成"立面"，
  扇区在第 0 格就被截断（34%），`valid_cells` 只剩 21/120。

本文件锁三件事：
1. `smooth_up()` 的数学行为（单位向量、τ/dt 语义、异常输入）；
2. 它对真实形态的白噪声确实有 ≥3× 的压制；
3. 节点的 `_gravity_up()` 真的用上了它，且掉线/关闭时能安全退回。
"""
import math

import numpy as np
import pytest

from a3d_nav.a3d_core import smooth_up


# ------------------------------------------------------------------ 纯函数
def test_passthrough_when_tau_is_zero():
    """τ<=0 = 关闭低通，必须逐帧原样返回（复现旧行为，便于 A/B）。"""
    rng = np.random.default_rng(0)
    prev = None
    for _ in range(200):
        acc = np.array([0.05, 0.02, 9.81]) + rng.normal(0, 0.3, 3)
        out = smooth_up(acc, prev, 1 / 200, 0.0)
        u = acc / np.linalg.norm(acc)
        assert np.allclose(out, u, atol=1e-9)
        prev = out


def test_output_is_always_a_unit_vector():
    rng = np.random.default_rng(1)
    prev = None
    for _ in range(500):
        acc = np.array([0.0, 0.0, 9.81]) + rng.normal(0, 1.5, 3)
        prev = smooth_up(acc, prev, 1 / 200, 1.0)
        assert abs(float(np.linalg.norm(prev)) - 1.0) < 1e-9


def test_converges_to_the_true_gravity_direction():
    """给定一个恒定方向（倾斜安装 5°），低通必须收敛到它，而不是停在中途。"""
    tilt = math.radians(5.0)
    true_up = np.array([0.0, -math.sin(tilt), math.cos(tilt)])
    acc = true_up * 9.81
    prev = None
    for _ in range(2000):                      # 10 s @ 200 Hz
        prev = smooth_up(acc, prev, 1 / 200, 1.0)
    assert np.allclose(prev, true_up, atol=1e-6)


def test_negative_z_acceleration_is_flipped():
    """gz 上报比力，水平时 +z；z 为负时要翻成正的，否则方向反了 180°。"""
    acc = np.array([0.0, 0.0, -9.81])
    out = smooth_up(acc, None, 1 / 200, 1.0)
    assert np.allclose(out, [0.0, 0.0, 1.0], atol=1e-9)


def test_none_and_nan_inputs_keep_the_previous_value():
    good = np.array([0.0, 0.0, 1.0])
    assert np.allclose(smooth_up(None, good, 0.005, 1.0), good)
    assert np.allclose(smooth_up([np.nan, 0.0, 1.0], good, 0.005, 1.0), good)
    assert np.allclose(smooth_up([0.0, 0.0, 0.0], good, 0.005, 1.0), good)


def test_abnormal_dt_restarts_instead_of_dragging_the_old_value():
    """时间戳异常/长时间中断（dt 非法或 >0.5 s）时应直接以新观测重启。"""
    old = np.array([1.0, 0.0, 0.0])
    new = np.array([0.0, 0.0, 9.81])
    for bad_dt in (0.0, -0.01, 5.0, float('nan')):
        out = smooth_up(new, old, bad_dt, 1.0)
        assert np.allclose(out, [0.0, 0.0, 1.0], atol=1e-9), bad_dt


def _tilt_deg(u) -> float:
    """相对 +Z 的倾角。用 atan2 而不是 acos：acos 在 z→1 附近会钳位，压扁方差。"""
    return math.degrees(math.atan2(math.hypot(float(u[0]), float(u[1])), float(u[2])))


def test_any_lowpass_beats_no_lowpass_by_a_wide_margin():
    """只要开低通就大幅变平；但 τ 并非越大越好（不要断言单调）。

    实测（tests 输出）：τ=0 → 3.75°，τ=0.3 → 0.42°，τ=1.0 → 0.32°，τ=3.0 → 0.39°。
    τ=3 s 反而比 τ=1 s 略差，因为时间常数长到一定程度后，白噪声的**低频成分**
    会以缓慢漂移的形式穿过去 —— 这也是为什么参数默认取 1.0 s 而不是越大越好。
    """
    rng = np.random.default_rng(7)
    accs = np.array([0.0, 0.0, 9.81])[None, :] + rng.normal(0, 1.0, (2000, 3))
    sigmas = []
    for tau in (0.0, 0.3, 1.0, 3.0):
        prev = None
        tilt = []
        for a in accs:
            prev = smooth_up(a, prev, 1 / 200, tau)
            tilt.append(_tilt_deg(prev))
        sigmas.append(float(np.std(tilt)))
    assert sigmas[0] >= 5.0 * sigmas[1], sigmas
    assert sigmas[0] >= 5.0 * sigmas[2], sigmas
    assert sigmas[0] >= 5.0 * sigmas[3], sigmas


def test_noise_rejection_matches_the_field_measurement():
    """真实形态的抖动下，τ=1 s 应把倾角 std 压到 1/3 以下。

    现场是 pitch σ 2.64° / roll σ 3.43° 的抖动叠在恒定的 5° 安装倾角上。
    这里用同量级的合成抖动复现该形态，要求至少 3× 压制
    （实测真机数据是 4.33° → 0.72°，6×）。
    """
    rng = np.random.default_rng(11)
    tilt = math.radians(5.0)
    base = np.array([0.0, -math.sin(tilt), math.cos(tilt)]) * 9.81
    # 抖动折算成加速度：横向 ±1.2 m/s^2 ≈ ±7°，与现场 2.6°~3.4° 的 std 同量级
    n = 4000
    accs = base[None, :] + rng.normal(0, 0.6, (n, 3))

    def tilt_std(tau):
        prev = None
        out = []
        for a in accs:
            prev = smooth_up(a, prev, 1 / 200, tau)
            out.append(_tilt_deg(prev))
        return float(np.std(out))

    raw, sm = tilt_std(0.0), tilt_std(1.0)
    assert raw > 1.0, f'合成抖动的参考 std 太小（{raw:.3f}°），测试没意义'
    assert raw / sm >= 3.0, f'τ=1 s 只压了 {raw / sm:.2f}×（要求 ≥3×）'


# ------------------------------------------------- 节点侧：真的用上了吗
class _Node:
    """只装配 `_gravity_up()` 需要的字段，不启动 ROS。"""

    def __init__(self, tau=1.0):
        from a3d_nav.a3d_node import A3DNode
        self._gravity_up = A3DNode._gravity_up.__get__(self)
        self._warned = []

        class _L:
            def warning(self, msg, **kw):
                self._warned.append(msg) if False else None
        self._log = _L()

        def get_logger():
            outer = self

            class _Lg:
                def warning(self, m, **kw):
                    outer._warned.append(m)
            return _Lg()

        self.get_logger = get_logger
        self.gravity_lpf_tau = tau
        self.cloud_imu_q = (0.0, 0.0, 0.0, 1.0)   # Livox：恒单位四元数
        self.imu_q = (0.0, 0.0, 0.0, 1.0)
        self.cloud_imu_acc = np.array([0.0, 0.0, 9.81])
        self.imu_acc = np.array([0.0, 0.0, 9.81])
        self._grav_up_lp = np.array([0.0, -0.0872, 0.9962])   # 5° 倾斜的低通值
        self._grav_up_wall = 1000.0    # 注意：别用 1e18，float64 的 ULP 是 128，
                                       # 1e18+5.0 == 1e18 会让"过期"测试假通过
        self._grav_up_lp_stale_warned = False


def test_node_uses_the_filtered_gravity(monkeypatch):
    import time as _t
    n = _Node(tau=1.0)
    monkeypatch.setattr(_t, 'monotonic', lambda: 1000.0 + 0.1)   # 新鲜
    up = n._gravity_up()
    assert np.allclose(up, n._grav_up_lp, atol=1e-12), '应返回低通值，而不是瞬时值'
    assert not np.allclose(up, [0, 0, 1], atol=1e-6)
    assert n._warned == []


def test_node_falls_back_to_instant_accel_when_the_filter_is_stale(monkeypatch):
    import time as _t
    n = _Node(tau=1.0)
    monkeypatch.setattr(_t, 'monotonic', lambda: 1000.0 + 5.0)   # 超过 0.5 s 没更新
    up = n._gravity_up()
    assert np.allclose(up, [0.0, 0.0, 1.0], atol=1e-9), '掉线就该退回瞬时加速度计'
    assert any('重力低通不可用' in m for m in n._warned), '应告警一次'


def test_node_respects_tau_zero(monkeypatch):
    import time as _t
    n = _Node(tau=0.0)
    monkeypatch.setattr(_t, 'monotonic', lambda: 1000.0 + 0.1)
    up = n._gravity_up()
    assert np.allclose(up, [0.0, 0.0, 1.0], atol=1e-9), 'τ=0 必须复现旧行为'
    assert n._warned == []


def test_node_still_prefers_a_real_imu_attitude():
    """IMU 若真的提供姿态（非单位四元数），仍以四元数为准，低通不参与。"""
    n = _Node(tau=1.0)
    s = math.sin(math.radians(12) / 2)        # 用 12°，避免和 _grav_up_lp 的 5° 巧合相等
    c = math.cos(math.radians(12) / 2)
    n.cloud_imu_q = (s, 0.0, 0.0, c)
    up = n._gravity_up()
    assert not np.allclose(up, n._grav_up_lp, atol=1e-6)
    assert abs(float(np.linalg.norm(up)) - 1.0) < 1e-9
