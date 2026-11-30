"""2026-11-30 实车 bug 的回归测试：启动 360° 自转不能被一个 ERR 打成"已完成"。

现场日志（`.a3d_run/lower.log`）：

    [INFO]  spin: L,90.0 (remaining 270.0 deg)
    [WARN]  lower reply: ERR            ← 只发了第一段
    [INFO]  startup spin done; A3D navigation may start

`_handle_reply` 当时把 `ERR` 当成"这段转完了"处理（`_finish_spin()`），
于是 A3D 收到 `startup_spin_done` 就在**一张初始地图都没建**的情况下开跑，
这是"可用 path 非常少"的一个直接来源。

这里不启动 ROS 节点（`LowerBridge` 的构造会 create_node/publisher），
而是把状态机需要的属性手工喂进去，直接驱动 `_handle_reply` / `tick`。
"""
import math

import pytest

from geometry_msgs.msg import Twist

from a3d_nav.lower_bridge import LowerBridge


class _Logger:
    def __init__(self):
        self.lines = []

    def _rec(self, level, msg, **kw):
        self.lines.append((level, str(msg)))

    def info(self, msg, **kw): self._rec('info', msg, **kw)
    def warning(self, msg, **kw): self._rec('warning', msg, **kw)
    def error(self, msg, **kw): self._rec('error', msg, **kw)
    def debug(self, msg, **kw): self._rec('debug', msg, **kw)
    def fatal(self, msg, **kw): self._rec('fatal', msg, **kw)

    def text(self):
        return '\n'.join(m for _l, m in self.lines)

    def count(self, level=None):
        return sum(1 for l, _ in self.lines if level is None or l == level)


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, msg):
        self.sent.append(msg.data)


class _Transport:
    def __init__(self, replies=None):
        self.out = []
        self.inbox = list(replies or [])

    def send(self, line):
        self.out.append(line)

    def poll(self):
        out, self.inbox = self.inbox, []
        return out

    def close(self):
        pass


def _make_bridge(replies=None, **over):
    """绕过 Node.__init__，只装配自转状态机需要的字段。"""
    b = object.__new__(LowerBridge)
    b.log = _Logger()
    b.get_logger = lambda: b.log
    b.transport = _Transport(replies)
    b.spin_done_pub = _Pub()

    b.clock = 0.0
    b.now_s = lambda: b.clock

    b.ready = True
    b.busy = False
    b.current_action = None
    b.last_action = '-'
    b.action_start = 0.0
    b.last_direct_line = None
    b.last_direct_send = 0.0
    b.pending_turn = 0.0
    b.pending_dist = 0.0
    b.zero_since = None
    b.stopped = True
    b.cmd_count = 0
    b.n_forward = 0
    b.n_turn = 0
    b.n_stop = 0

    b.startup_spin_deg = 360.0
    b.startup_spin_chunk_deg = 90.0
    b.startup_spin_timeout = 20.0
    b.startup_spin_err_retry = 2
    b.startup_spin_fallback = 'direct'
    b.startup_spin_settle = 0.0
    b.startup_spin_direct_w = 0.6

    b.control_mode = 'direct'
    b.rate_hz = 20.0
    b.setpoint = Twist()
    b.setpoint_time = 0.0
    b.setpoint_timeout = 0.5
    b.command_timeout = 6.0
    b.wait_for_done = True
    b.turn_min_deg = 2.0
    b.turn_max_deg = 5.0
    b.turn_hold_deg = 0.5
    b.forward_min_mm = 15.0
    b.forward_max_mm = 50.0
    b.wheel_radius = 0.025
    b.track_gauge = 0.15
    b.max_rps_left = 2.0
    b.max_rps_right = 1.9
    b.last_log = 0.0

    b.spin_remaining = 0.0
    b.spin_started = False
    b.spin_active = False
    b.spin_pending_deg = 0.0
    b.spin_angle_done = 0.0
    b.spin_err = 0
    b.spin_settle_until = 0.0
    b.spin_direct_active = False
    b.spin_direct_start = 0.0
    b.spin_direct_until = 0.0

    b._estop_latched = False
    b._estop_active = lambda: False
    b._ready_probed = True
    b._ready_probe_t = 0.0
    b.t_start = 0.0

    for k, v in over.items():
        setattr(b, k, v)
    return b


def _turn_commands(b):
    return [c for c in b.transport.out if c[:1] in 'LR']


# --------------------------------------------------------------------------
def test_first_chunk_is_sent_once_the_spin_starts():
    b = _make_bridge()
    b.tick()
    assert _turn_commands(b) == ['L,90']
    assert b.spin_pending_deg == 90.0
    # 还没收到 DONE，剩余角度不能被扣掉
    assert b.spin_remaining == 360.0


def test_done_advances_the_remaining_angle():
    b = _make_bridge()
    b.tick()                       # L,90 发出
    b._handle_reply('DONE 90')
    assert b.spin_angle_done == 90.0
    assert b.spin_remaining == 270.0
    b.tick()
    assert _turn_commands(b) == ['L,90', 'L,90']


def test_a_single_err_does_not_finish_the_spin():
    """核心回归：以前 ERR 会直接 `_finish_spin()`，车一转没转就开跑。"""
    b = _make_bridge()
    b.tick()
    b._handle_reply('ERR')
    assert b.spin_active is True, 'ERR 之后自转必须还在进行'
    assert b.spin_done_pub.sent == [], 'ERR 不能立刻 publish startup_spin_done'
    assert b.spin_remaining == 360.0, '失败的一段不能扣角度'
    assert b.spin_err == 1


def test_err_is_retried_the_same_chunk():
    b = _make_bridge()
    b.tick()
    b._handle_reply('ERR')
    b.tick()                       # 重试
    assert _turn_commands(b) == ['L,90', 'L,90']
    assert b.spin_pending_deg == 90.0


def test_err_retries_exhausted_falls_back_to_direct_rotation():
    b = _make_bridge()
    b.tick()
    for _ in range(b.startup_spin_err_retry + 1):
        b._handle_reply('ERR')
        b.tick()
    assert b.spin_direct_active is True, '重试耗尽后应退回 V 直控'
    assert b.spin_done_pub.sent == []
    b.tick()
    v = [c for c in b.transport.out if c.startswith('V,')]
    assert v, '退路必须真的发 V,l,r'
    left, right = (float(x) for x in v[-1].split(',')[1:])
    assert left < 0 < right, 'L 方向：左履带后退、右履带前进'


def test_direct_fallback_turns_the_full_remaining_angle_then_finishes():
    b = _make_bridge()
    b.tick()
    for _ in range(b.startup_spin_err_retry + 1):
        b._handle_reply('ERR')
        b.tick()
    assert b.spin_direct_active is True
    # 推进到开环计时结束
    b.clock = b.spin_direct_until + 0.01
    b.tick()
    assert b.spin_direct_active is False
    assert b.spin_angle_done == pytest.approx(360.0)
    assert b.spin_done_pub.sent == [True]
    assert 'S' in b.transport.out
    assert 'navigation may start' in b.log.text()
    # 转满了 → 正常 done，不是 PARTIAL
    assert 'PARTIAL' not in b.log.text()


def test_partial_spin_is_reported_when_fallback_is_disabled():
    b = _make_bridge(startup_spin_fallback='none')
    b.tick()
    for _ in range(b.startup_spin_err_retry + 1):
        b._handle_reply('ERR')
        b.tick()
    assert b.spin_done_pub.sent == [True]
    assert b.spin_angle_done == 0.0
    txt = b.log.text()
    assert 'PARTIAL' in txt, '只转了 0° 必须显式告警，不能静默'
    assert 'ERROR' in txt.upper() or b.log.count('error') >= 1


def test_chunk_timeout_also_retries_instead_of_declaring_done():
    b = _make_bridge()
    b.tick()                       # L,90
    b.clock = b.startup_spin_timeout + 1.0
    b.tick()                       # 超时
    assert b.spin_done_pub.sent == []
    assert b.spin_active is True
    assert 'S' in b.transport.out


def test_settle_delay_holds_the_first_chunk():
    b = _make_bridge(startup_spin_settle=0.3)
    b.tick()                       # _start_spin 只设置 settle，不发指令
    assert _turn_commands(b) == []
    b.clock = 0.2
    b.tick()
    assert _turn_commands(b) == []
    b.clock = 0.31
    b.tick()
    assert _turn_commands(b) == ['L,90']


def test_full_spin_with_healthy_chassis_turns_360_in_four_chunks():
    b = _make_bridge()
    for _ in range(20):
        b.tick()
        if b.spin_done_pub.sent:
            break
        b._handle_reply('DONE')
    assert _turn_commands(b) == ['L,90'] * 4
    assert b.spin_angle_done == pytest.approx(360.0)
    assert 'PARTIAL' not in b.log.text()


def test_warn_is_still_only_a_hint():
    """11-29 修过的坑不能退回去：`WARN YAW fallback encoder` 后面还会有 DONE。"""
    b = _make_bridge()
    b.tick()
    b._handle_reply('WARN YAW fallback encoder')
    assert b.spin_active is True
    assert b.busy is True, 'WARN 不能把 busy 清掉'
    b._handle_reply('DONE')
    assert b.spin_remaining == 270.0
