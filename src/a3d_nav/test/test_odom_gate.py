import math

from a3d_nav.odom_gate import (FrameAligner, GateConfig, GnssGate, PullConfig,
                               correct_position, deadband_velocity, wrap_pi)


def test_wrap_pi():
    # 等价角（-pi 与 +pi 都合法），只要求折回同一方向
    for raw in (3 * math.pi, -3 * math.pi, 7.0, -7.0):
        w = wrap_pi(raw)
        assert -math.pi - 1e-12 <= w <= math.pi + 1e-12
        assert abs(math.cos(raw) - math.cos(w)) < 1e-9
        assert abs(math.sin(raw) - math.sin(w)) < 1e-9
    assert abs(wrap_pi(0.5) - 0.5) < 1e-12


def test_gate_accepts_good_fix():
    g = GnssGate(GateConfig())
    r = g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=1.0)
    assert r.accepted and r.state == 'ok' or r.state in ('lost', 'ok')
    assert r.gain_scale == 1.0
    assert g.n_used == 1


def test_gate_rejects_low_sats_and_high_hdop():
    g = GnssGate(GateConfig(min_sats=8, max_hdop=1.5))
    r = g.check((0.0, 0.0), sats=4, hdop=0.8, fix_ok=True, now=1.0)
    assert not r.accepted and r.reason == 'quality'
    r = g.check((0.0, 0.0), sats=12, hdop=2.5, fix_ok=True, now=1.1)
    assert not r.accepted and r.reason == 'quality'
    assert g.n_rejected == 2


def test_gate_rejects_jump():
    g = GnssGate(GateConfig(max_jump=2.0))
    assert g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=1.0).accepted
    r = g.check((5.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=1.1)
    assert not r.accepted and r.reason == 'jump'
    assert g.n_jump == 1
    # 小步移动仍然接受
    r = g.check((0.3, 0.0), sats=12, hdop=0.8, fix_ok=True, now=1.2)
    assert r.accepted


def test_gate_degrades_after_streak_then_recovers():
    cfg = GateConfig(degrade_after=3, recover_after=2)
    g = GnssGate(cfg)
    for i in range(3):
        r = g.check(None, sats=0, hdop=None, fix_ok=False, now=1.0 + i)
    assert not r.accepted
    assert g.state == 'degraded'
    # 恢复：连续两次好 fix
    for i in range(2):
        r = g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=10.0 + i)
    assert r.accepted and r.state == 'ok'


def test_gate_nofix_reason():
    g = GnssGate(GateConfig())
    r = g.check(None, sats=0, hdop=None, fix_ok=False, now=0.0)
    assert not r.accepted and r.reason == 'nofix'


def test_aligner_needs_distance_then_maps_enu_to_odom():
    a = FrameAligner(align_dist=1.0)
    # 起点（原点）不允许对齐
    assert a.update((0.0, 0.0), 0.0) is False
    assert not a.aligned and a.to_odom((0.0, 0.0)) is None
    # 走了 1 m：车实际朝东（course=0），IMU yaw 也是 0 → offset=0
    assert a.update((1.0, 0.0), 0.0) is True
    x, y = a.to_odom((2.0, 0.0))
    assert abs(x - 2.0) < 1e-9 and abs(y) < 1e-9


def test_aligner_rotates_when_heading_is_not_east():
    a = FrameAligner(align_dist=1.0)
    a.update((0.0, 0.0), 0.0)
    # 车向北开，但 IMU yaw 仍是 0（odom 定义 +x = 起步航向）
    assert a.update((0.0, 1.0), 0.0) is True
    assert abs(a.offset - math.pi / 2) < 1e-9
    x, y = a.to_odom((0.0, 3.0))     # 沿 ENU 北 3 m
    assert abs(x - 3.0) < 1e-9 and abs(y) < 1e-9   # 对应 odom 的 +x 3 m


def test_correct_position_deadband_and_weight():
    cfg = PullConfig(gain=0.15, deadband=0.3, max_step=0.35)
    # 误差在死区内：不动
    (xy, d) = correct_position((0.0, 0.0), (0.1, 0.0), gain_scale=1.0, cfg=cfg)
    assert xy == (0.0, 0.0) and d == (0.0, 0.0)
    # 质量权重 0：不动
    (xy, d) = correct_position((0.0, 0.0), (2.0, 0.0), gain_scale=0.0, cfg=cfg)
    assert xy == (0.0, 0.0)
    # 正常拉回：朝目标走一小步且不超过 max_step
    (xy, d) = correct_position((0.0, 0.0), (2.0, 0.0), gain_scale=1.0, cfg=cfg)
    assert xy[0] > 0.0 and xy[0] < 2.0
    assert math.hypot(*d) <= cfg.max_step + 1e-9
    # 巨大误差也被限幅
    (xy, d) = correct_position((0.0, 0.0), (50.0, 0.0), gain_scale=1.0, cfg=cfg)
    assert math.hypot(*d) <= cfg.max_step + 1e-9


def test_correct_position_no_target():
    (xy, d) = correct_position((1.0, 2.0), None, gain_scale=1.0)
    assert xy == (1.0, 2.0) and d == (0.0, 0.0)


def test_deadband_velocity():
    assert deadband_velocity(0.01, -0.01) == (0.0, 0.0)
    v, w = deadband_velocity(0.2, -0.5)
    assert v == 0.2 and w == -0.5
