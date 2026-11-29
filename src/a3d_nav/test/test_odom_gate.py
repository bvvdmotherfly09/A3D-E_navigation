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


# --------------------------------------------------------------------------- #
# 指令 vs IMU 的二重确认
# --------------------------------------------------------------------------- #
from a3d_nav.odom_gate import MotionGate, MotionGateConfig  # noqa: E402


def test_motion_gate_normal_rotation_passes():
    g = MotionGate(MotionGateConfig(hold=2.0))
    v = g.update(0.0, v_cmd=0.0, w_cmd=0.6, gyro=0.55, acc_lp=0.0, acc_jitter=0.0)
    assert not v.blocked
    v = g.update(3.0, v_cmd=0.0, w_cmd=0.6, gyro=0.6, acc_lp=0.0, acc_jitter=0.0)
    assert not v.blocked and v.reason == ''


def test_motion_gate_blocks_when_turn_not_executed():
    g = MotionGate(MotionGateConfig(hold=2.0))
    # 指令要求转 0.6 rad/s，陀螺一直≈0 → 2 s 后判定位原地不动
    assert not g.update(0.0, v_cmd=0.0, w_cmd=0.6, gyro=0.0,
                        acc_lp=0.0, acc_jitter=0.0).blocked
    assert not g.update(1.0, v_cmd=0.0, w_cmd=0.6, gyro=0.0,
                        acc_lp=0.0, acc_jitter=0.0).blocked
    v = g.update(2.1, v_cmd=0.0, w_cmd=0.6, gyro=0.0, acc_lp=0.0, acc_jitter=0.0)
    assert v.blocked and v.reason == 'turn_no_response'


def test_motion_gate_blocks_when_forward_not_executed():
    g = MotionGate(MotionGateConfig(hold=2.0))
    for t in (0.0, 1.0):
        assert not g.update(t, v_cmd=0.28, w_cmd=0.0, gyro=0.0,
                            acc_lp=0.0, acc_jitter=0.01).blocked
    v = g.update(2.2, v_cmd=0.28, w_cmd=0.0, gyro=0.0,
                 acc_lp=0.0, acc_jitter=0.01)
    assert v.blocked and v.reason == 'no_motion_evidence'


def test_motion_gate_recovery_clears_block():
    g = MotionGate(MotionGateConfig(hold=2.0))
    g.update(0.0, v_cmd=0.28, w_cmd=0.0, gyro=0.0, acc_lp=0.0, acc_jitter=0.0)
    assert g.update(2.5, v_cmd=0.28, w_cmd=0.0, gyro=0.0,
                    acc_lp=0.0, acc_jitter=0.0).blocked
    # IMU 出现真实加速 → 立刻恢复
    v = g.update(2.6, v_cmd=0.28, w_cmd=0.0, gyro=0.0,
                 acc_lp=0.3, acc_jitter=0.05)
    assert not v.blocked


def test_motion_gate_slip_does_not_freeze():
    """履带空转（抖动大）时加速度计无法分辨打滑与行驶，只标记不冻结。"""
    g = MotionGate(MotionGateConfig(hold=2.0))
    for t in (0.0, 1.0, 2.5):
        v = g.update(t, v_cmd=0.28, w_cmd=0.0, gyro=0.0,
                     acc_lp=0.02, acc_jitter=0.6)
    assert not v.blocked
    assert v.slip_suspect


def test_motion_gate_ignores_idle_commands():
    g = MotionGate(MotionGateConfig(hold=2.0))
    v = g.update(5.0, v_cmd=0.0, w_cmd=0.0, gyro=0.0,
                 acc_lp=0.0, acc_jitter=0.0)
    assert not v.blocked


# --------------------------------------------------------------------------- #
# 新息门控 + 重锚定（2026-11-29 室外测试后加）
# --------------------------------------------------------------------------- #
def test_gate_innovation_uses_predicted_not_last_fix():
    """车一直往前走：新息始终很小 → 全部接受（旧实现会因"距上次接受"太大而锁死）。"""
    g = GnssGate(GateConfig(max_jump=2.0, relocalize_after=10))
    # 观测与推算同步前进，每帧新息 0.05 m
    for k in range(50):
        x = 0.5 * k
        r = g.check((x + 0.05, 0.0), sats=12, hdop=0.8, fix_ok=True,
                    now=float(k), predicted=(x, 0.0))
        assert r.accepted, r
    assert g.state == 'ok' and g.n_rejected == 0


def test_gate_latches_up_without_predicted_regression():
    """不传 predicted 时仍用「上次接受」当基准 —— 这正是会锁死的旧行为。"""
    g = GnssGate(GateConfig(max_jump=2.0, relocalize_after=0))
    assert g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=0.0).accepted
    # 机器人被搬了 20 m：之后每帧都被判 jump，且不许重锚 → 永久拒绝
    for k in range(1, 8):
        r = g.check((20.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=float(k))
        assert not r.accepted and r.reason == 'jump'
    assert g.state == 'degraded'
    assert g.n_used == 1          # used 不再增长（与实测 used 卡住一致）


def test_gate_relocalizes_after_streak_with_good_quality():
    """连续被拒但质量合格（搬车/换场地）→ 第 relocalize_after 帧重锚并接受。"""
    g = GnssGate(GateConfig(max_jump=2.0, relocalize_after=4))
    g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=0.0)
    got = None
    for k in range(1, 8):
        r = g.check((22.0, 0.0), sats=20, hdop=0.9, fix_ok=True,
                    now=float(k), predicted=(0.0, 0.0))
        if r.accepted:
            got = (k, r)
            break
        assert r.reason == 'jump'
    assert got is not None
    k, r = got
    assert k == 4 and r.relocalized and r.reason == 'relocalize'
    # 重锚后基准已更新 → 下一帧正常接受
    r2 = g.check((22.1, 0.0), sats=20, hdop=0.9, fix_ok=True,
                 now=float(k + 1), predicted=(22.0, 0.0))
    assert r2.accepted and not r2.relocalized


def test_gate_bad_quality_never_relocalizes():
    """质量不合格时不许重锚（避免把多径当真值搬走位姿）。"""
    g = GnssGate(GateConfig(max_jump=2.0, relocalize_after=3))
    g.check((0.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=0.0)
    for k in range(1, 10):
        r = g.check((22.0, 0.0), sats=4, hdop=3.0, fix_ok=True,
                    now=float(k), predicted=(0.0, 0.0))
        assert not r.accepted and r.reason == 'quality'


def test_gate_innovation_recorded():
    g = GnssGate(GateConfig(max_jump=2.0))
    r = g.check((1.0, 0.0), sats=12, hdop=0.8, fix_ok=True, now=0.0,
                predicted=(0.4, 0.0))
    assert r.accepted and abs(r.innov - 0.6) < 1e-9
