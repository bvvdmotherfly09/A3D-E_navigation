#!/usr/bin/env python3
"""Bridge A3D's continuous motion setpoint to the STM32 action protocol.

The lower controller (Hiwonder RRC / STM32F407) does not accept a continuous
``v, omega`` stream on its tested UART1 interface.  It accepts small relative
actions::

    F,<mm>   B,<mm>   L,<deg>   R,<deg>   S   ?

This node integrates A3D's ``/a3d/motion_setpoint`` (linear.x [m/s],
angular.z [rad/s]) and emits a sequence of small actions.  It waits for the
lower controller's ``DONE`` before sending the next action, so a distance/angle
action is completed rather than constantly interrupted.  The action sizes are
parameters; keeping them small approximates a continuous path while remaining
inside the lower controller's angle controller.

Transports:
  * ``sim``    : ROS topics /lower/cmd and /lower/reply, consumed by
                 ``lower_emulator`` in Gazebo.
  * ``serial`` : the real UART1 TTL link, 115200 8N1, ASCII lines.
"""

import math
import os
import queue
import threading
import time
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, String


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


class SimTransport:
    """Transport used when validating the protocol in Gazebo."""

    def __init__(self, node: Node) -> None:
        self.node = node
        self.replies = deque()
        self.pub = node.create_publisher(String, node.cmd_topic, 10)
        node.create_subscription(String, node.reply_topic, self._on_reply, 50)

    def _on_reply(self, msg: String) -> None:
        self.replies.append(msg.data.strip())

    def send(self, line: str) -> None:
        self.pub.publish(String(data=line))

    def poll(self):
        out = []
        while self.replies:
            out.append(self.replies.popleft())
        return out

    def close(self) -> None:
        pass


class SerialTransport:
    """UART1 TTL transport (pyserial)."""

    def __init__(self, port: str, baud: int) -> None:
        import serial  # imported lazily so the sim path has no pyserial dep

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.reset_input_buffer()
        self.replies = queue.Queue()
        self.stop_event = threading.Event()
        self.thread = threading.Thread(target=self._reader, daemon=True)
        self.thread.start()

    def _reader(self) -> None:
        while not self.stop_event.is_set():
            try:
                line = self.ser.readline()
            except Exception:  # noqa: BLE001 - serial unplug / driver error
                break
            if line:
                self.replies.put(line.decode(errors='ignore').strip())

    def send(self, line: str) -> None:
        self.ser.write((line + '\n').encode('ascii'))
        self.ser.flush()

    def poll(self):
        out = []
        while True:
            try:
                out.append(self.replies.get_nowait())
            except queue.Empty:
                break
        return out

    def close(self) -> None:
        self.stop_event.set()
        self.thread.join(timeout=0.5)
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass


class LowerBridge(Node):
    def __init__(self) -> None:
        super().__init__('lower_bridge')
        self.transport_name = str(self.declare_parameter('transport', 'sim').value)
        self.cmd_topic = str(self.declare_parameter('cmd_topic', '/lower/cmd').value)
        self.reply_topic = str(self.declare_parameter('reply_topic', '/lower/reply').value)
        self.setpoint_topic = str(
            self.declare_parameter('setpoint_topic', '/a3d/motion_setpoint').value)
        self.port = str(self.declare_parameter('port', '/dev/ttyUSB0').value)
        self.baud = int(self.declare_parameter('baud', 115200).value)
        self.rate_hz = float(self.declare_parameter('rate_hz', 20.0).value)

        self.turn_min_deg = float(self.declare_parameter('turn_min_deg', 2.0).value)
        self.turn_max_deg = float(self.declare_parameter('turn_max_deg', 5.0).value)
        self.turn_hold_deg = float(
            self.declare_parameter('turn_hold_deg', 0.5).value)
        self.forward_min_mm = float(self.declare_parameter('forward_min_mm', 15.0).value)
        self.forward_max_mm = float(self.declare_parameter('forward_max_mm', 50.0).value)

        self.setpoint_timeout = float(
            self.declare_parameter('setpoint_timeout', 0.5).value)
        self.command_timeout = float(
            self.declare_parameter('command_timeout', 6.0).value)
        self.wait_for_done = bool(
            self.declare_parameter('wait_for_done', True).value)
        # 'actions' = F/L/R small actions (old safe path)
        # 'direct'  = latest firmware V,<l>,<r> direct track rps at 30 Hz
        self.control_mode = str(
            self.declare_parameter('control_mode', 'direct').value).lower()
        self.wheel_radius = float(self.declare_parameter('wheel_radius', 0.025).value)
        self.track_gauge = float(self.declare_parameter('track_gauge', 0.15).value)
        self.max_rps_left = float(self.declare_parameter('max_rps_left', 2.0).value)
        self.max_rps_right = float(self.declare_parameter('max_rps_right', 1.9).value)
        self.startup_spin_deg = float(
            self.declare_parameter('startup_spin_deg', 360.0).value)
        # 下位机对 L,180 回 ERR（实测），L,90 正常 → 默认按 90 分块
        self.startup_spin_chunk_deg = float(
            self.declare_parameter('startup_spin_chunk_deg', 90.0).value)
        self.startup_spin_timeout = float(
            self.declare_parameter('startup_spin_timeout', 20.0).value)
        # 自转健壮性（2026-11-30 实测：`L,90` 也会被回 ERR，而以前 ERR 直接
        # 宣布"自转完成"，A3D 就在只有半张图的情况下开跑）。
        #   err_retry : 同一段角度指令失败后原地重试几次
        #   fallback  : 'direct' = 重试耗尽后退回 V,l,r 开环转完（自愈的 360° 就这么转）
        #               'none'   = 直接放弃并把"只转了多少度"写进日志
        #   settle    : 发第一段前等多久（刚解除停机闩锁时立刻发角度指令会吃 ERR）
        self.startup_spin_err_retry = int(
            self.declare_parameter('startup_spin_err_retry', 2).value)
        self.startup_spin_fallback = str(
            self.declare_parameter('startup_spin_fallback', 'direct').value).lower()
        self.startup_spin_settle = float(
            self.declare_parameter('startup_spin_settle', 0.3).value)
        self.startup_spin_direct_w = float(
            self.declare_parameter('startup_spin_direct_w', 0.6).value)

        self.transport = None
        if self.transport_name == 'sim':
            self.transport = SimTransport(self)
        else:
            try:
                self.transport = SerialTransport(self.port, self.baud)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().fatal(
                    f'cannot open serial {self.port}@{self.baud}: {exc}')
                raise

        self.setpoint = Twist()
        self.setpoint_time = 0.0
        self.ready = False
        self._ready_probed = False
        self._ready_probe_t = 0.0
        self.t_start = self.now_s()
        self.busy = False
        self.current_action = None
        self.last_action = '-'
        self.last_direct_line = None
        self.last_direct_send = 0.0
        self.action_start = 0.0
        self.pending_turn = 0.0
        self.pending_dist = 0.0
        self.zero_since = None
        self.stopped = True
        self.last_log = 0.0
        self.cmd_count = 0
        self.spin_remaining = 0.0
        self.spin_started = False
        self.spin_active = False
        self.spin_pending_deg = 0.0     # 已在执行、尚未收到 DONE 的那一段
        self.spin_angle_done = 0.0      # 已确认转过的角度（用于"只转了多少"的告警）
        self.spin_err = 0               # 当前段连续失败次数
        self.spin_settle_until = 0.0
        self.spin_direct_active = False  # 退路：V 直控开环自转中
        self.spin_direct_start = 0.0
        self.spin_direct_until = 0.0
        self.n_forward = 0
        self.n_turn = 0
        self.n_stop = 0

        # 紧急停机闩锁：web_ui.py 的 /estop 和 PC 的「停止」按钮都会写这个文件。
        # 以前只有 cmd_vel_uart.py 看这个闩锁，lower_bridge 不看，所以按下停机后
        # A3D 继续发 /cmd_vel，车又会被开起来（RUNBOOK 待办 #1）。
        self.estop_path = str(
            self.declare_parameter('estop_file',
                                   '/home/cat/work_space_A3DE/.estop').value)
        self._estop_latched = False
        self._estop_checked = 0.0

        spin_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.spin_done_pub = self.create_publisher(
            Bool, '/a3d/startup_spin_done', spin_qos)
        self.create_subscription(Twist, self.setpoint_topic, self.on_setpoint, 10)
        self.create_timer(1.0 / max(self.rate_hz, 1.0), self.tick)

        self.get_logger().info(
            f'lower bridge: transport={self.transport_name} '
            f'setpoint={self.setpoint_topic} rate={self.rate_hz:.0f}Hz '
            f'mode={self.control_mode}')
        if self.control_mode == 'direct':
            self.get_logger().info(
                f'direct V mode: wheel_r={self.wheel_radius:.3f}m '
                f'gauge={self.track_gauge:.3f}m, '
                f'rps limits L={self.max_rps_left:.2f}/R={self.max_rps_right:.2f}')

    # ------------------------------------------------------------------ helpers
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def on_setpoint(self, msg: Twist) -> None:
        self.setpoint = msg
        self.setpoint_time = self.now_s()
        if abs(msg.linear.x) > 1e-4 or abs(msg.angular.z) > 1e-4:
            self.zero_since = None
            self.stopped = False

    def _send(self, line: str, expect_done: bool = True) -> None:
        try:
            self.transport.send(line)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(f'send failed: {exc}')
            self.ready = False
            return
        self.busy = bool(expect_done)
        self.action_start = self.now_s()
        self.current_action = line
        self.last_action = line
        self.cmd_count += 1
        if line.startswith('S'):
            self.n_stop += 1
        elif line[0] in 'FB':
            self.n_forward += 1
        else:
            self.n_turn += 1
        self.get_logger().debug(f'-> {line}')

    def _stop(self) -> None:
        self._send('S', expect_done=False)
        self.pending_turn = 0.0
        self.pending_dist = 0.0
        self.zero_since = None
        self.last_direct_line = None
        self.stopped = True

    def _mark_ready(self, line: str) -> None:
        if not self.ready:
            self.get_logger().info(f'lower ready: {line}')
        self.ready = True
        if not self.spin_started:
            self._start_spin()

    def _handle_reply(self, line: str) -> None:
        upper = line.upper()
        if upper.startswith('READY'):
            self._mark_ready(line)
        elif upper.startswith('STATUS'):
            # 下位机只在"收到第一条命令之前"每 2 s 补发 READY（见 HOST_UART.md）。
            # 它被别的进程（启动预检、上一次运行、串口助手）发过命令后就再也不主动
            # 发 READY —— 那时桥会永远 ready=False。`?` 的 STATUS 回复足以说明就绪。
            self._mark_ready(line)
        elif upper.startswith('OK'):
            # OK STOP is a terminal reply, not an action waiting for DONE.
            self.busy = not upper.startswith('OK STOP')
        elif upper.startswith('DONE'):
            self.busy = False
            self.current_action = None
            if self.spin_active and not self.spin_direct_active:
                # 这一段角度指令真的转完了 → 这时候才扣减剩余角度
                self.spin_remaining = max(0.0, self.spin_remaining - self.spin_pending_deg)
                self.spin_angle_done += self.spin_pending_deg
                self.spin_pending_deg = 0.0
                self.spin_err = 0
            self.get_logger().debug(f'<- {line}')
        elif upper.startswith('ERR'):
            self.get_logger().warning(f'lower reply: {line}')
            self.busy = False
            if self.spin_active and not self.spin_direct_active:
                self.spin_pending_deg = 0.0
                self._spin_step_failed(line)
        elif upper.startswith('WARN'):
            # WARN 只是提示（例如 `WARN YAW fallback encoder` = 改用编码器兜底），
            # 动作仍在执行、后面还会来 DONE。以前把它当 ERR 处理，导致启动自转
            # 第一段就被中止（实测 spin 只发了一段 L,90 就 done）。
            self.get_logger().warning(f'lower reply: {line}')
        else:
            self.get_logger().debug(f'<- {line}')

    def _start_spin(self) -> None:
        """启动 360° 自转；停机闩锁在场时暂缓（解锁后由 tick() 再启动）。

        以前 READY 一到就立刻发第一段 `L,180`，tick() 下一拍才发现闩锁并发 S ——
        车会先抽一下（实测日志里已经出现）。现在闩锁优先：不设 spin_started，
        解锁后再转，A3D 那边也不用白等 startup_spin_timeout。
        """
        if self._estop_active():
            # READY 会周期性重发，这里节流，别把日志刷满
            self.get_logger().warning(
                '停机闩锁存在 → 启动自转暂缓（解锁后自动开始）',
                throttle_duration_sec=5.0)
            return
        self.spin_started = True
        if self.startup_spin_deg > 0.0:
            self.spin_active = True
            self.spin_remaining = abs(self.startup_spin_deg)
            self.spin_pending_deg = 0.0
            self.spin_angle_done = 0.0
            self.spin_err = 0
            self.spin_direct_active = False
            # 刚解除停机闩锁时下位机可能还没从 S/STOP 里出来，立刻发角度指令
            # 实测会吃一个 ERR（2026-11-30：`S` 与 `L,90` 只相隔 47 ms）。
            self.spin_settle_until = self.now_s() + max(0.0, self.startup_spin_settle)
            self.get_logger().info(
                f'startup spin: {self.spin_remaining:.0f} deg in '
                f'{self.startup_spin_chunk_deg:.0f} deg chunks'
                + (f'（先等 {self.startup_spin_settle:.1f}s 让底盘稳定）'
                   if self.startup_spin_settle > 0 else ''))
        else:
            self._finish_spin()

    def _send_spin_chunk(self) -> None:
        """发下一段角度指令。**不预先扣减** `spin_remaining` —— 等 DONE 再扣。

        以前是"发送前就扣"，于是一旦这段被回 ERR/超时，角度就白扣了，
        累计误差直接吃掉初始地图的覆盖范围。
        """
        if self.spin_remaining <= 1e-3:
            self._finish_spin()
            return
        chunk = min(self.spin_remaining, self.startup_spin_chunk_deg)
        self.spin_pending_deg = chunk
        self._send(f'L,{max(1, int(round(chunk)))}')
        self.get_logger().info(
            f'spin: L,{chunk:.0f} (remaining {self.spin_remaining:.0f} deg'
            + (f', retry {self.spin_err}/{self.startup_spin_err_retry}'
               if self.spin_err else '') + ')')

    def _spin_step_failed(self, reason: str) -> None:
        """一段自转失败：先原地重试，仍失败则退回 V 直控把剩余角度转完。

        历史：以前 ERR 直接 `_finish_spin()`，A3D 收到 `startup_spin_done`
        就开始导航 —— 而实际上车一转都没转，初始 360° 全景一张没建
        （2026-11-30 日志：`spin: L,90` → `ERR` → `startup spin done`）。
        """
        self.spin_err += 1
        if self.spin_err <= max(0, self.startup_spin_err_retry):
            self.get_logger().warning(
                f'启动自转一段失败（{reason}）→ 重试 '
                f'{self.spin_err}/{self.startup_spin_err_retry}，剩余 '
                f'{self.spin_remaining:.0f}°')
            self.spin_settle_until = self.now_s() + max(0.0, self.startup_spin_settle)
            return
        if self.startup_spin_fallback == 'direct':
            self.get_logger().warning(
                f'启动自转 L/R 指令连续失败（{reason}）→ 改用 V 直控原地转完剩余 '
                f'{self.spin_remaining:.0f}° @ {self.startup_spin_direct_w:.2f} rad/s')
            self._spin_start_direct()
            return
        self.get_logger().error(
            f'启动自转放弃（{reason}）：只转了 {self.spin_angle_done:.0f}° / '
            f'{abs(self.startup_spin_deg):.0f}° → 初始地图不完整，'
            f'A3D 的可选方向会明显变少')
        self._finish_spin(aborted=True)

    def _spin_start_direct(self) -> None:
        """退路：用 `V,<l>,<r>` 开环转完剩余角度（自愈的 360° 就是这么转的，能跑通）。"""
        if self.spin_remaining <= 1e-3:
            self._finish_spin()
            return
        w = max(0.05, self.startup_spin_direct_w)
        dur = math.radians(self.spin_remaining) / w
        now = self.now_s()
        self.spin_direct_active = True
        self.spin_direct_start = now
        self.spin_direct_until = now + dur
        self.last_direct_line = None
        self.last_direct_send = 0.0
        self.stopped = False
        self.get_logger().info(
            f'spin(direct): {self.spin_remaining:.0f}° @ {w:.2f} rad/s ≈ {dur:.1f}s')

    def _spin_direct_tick(self, now: float) -> None:
        """V 直控自转：按时间开环，转完发 S 并宣布完成。"""
        if now >= self.spin_direct_until:
            self._send('S', expect_done=False)
            self.spin_angle_done += self.spin_remaining
            self.spin_remaining = 0.0
            self.spin_direct_active = False
            self._finish_spin()
            return
        w = max(0.05, self.startup_spin_direct_w)
        # ω = (v_r - v_l)/B = 4πr·a/B（l=-a, r=+a）⇒  a = ω·B/(4πr)
        a = w * self.track_gauge / (4.0 * math.pi * max(self.wheel_radius, 1e-6))
        a = min(a, self.max_rps_left, self.max_rps_right)
        line = f'V,{-a:.3f},{a:.3f}'
        if line != self.last_direct_line or now - self.last_direct_send > 0.2:
            self._send(line, expect_done=False)
            self.last_direct_line = line
            self.last_direct_send = now
            self.last_action = line

    def _finish_spin(self, aborted: bool = False) -> None:
        done = self.spin_angle_done
        want = abs(self.startup_spin_deg)
        self.spin_active = False
        self.spin_direct_active = False
        self.spin_remaining = 0.0
        self.spin_pending_deg = 0.0
        self.pending_turn = 0.0
        self.pending_dist = 0.0
        self.zero_since = None
        self.stopped = True
        self.spin_done_pub.publish(Bool(data=True))
        # 保留 "navigation may start" 这个子串：run_a3d.sh 用它判断桥已就绪。
        if aborted or done < want - 1.0:
            self.get_logger().warning(
                f'startup spin done (PARTIAL): {done:.0f}/{want:.0f} deg; '
                f'A3D navigation may start, but the 360 map seed is incomplete')
        else:
            self.get_logger().info(
                f'startup spin done: {done:.0f}/{want:.0f} deg; '
                f'A3D navigation may start')

    def _direct_tick(self, now: float) -> None:
        """Stream V,<left_rps>,<right_rps>; no DONE, 30 Hz heartbeat."""
        if now - self.setpoint_time > self.setpoint_timeout:
            if not self.stopped:
                self.get_logger().warning('direct setpoint timeout -> S')
                self._stop()
            return
        v = float(self.setpoint.linear.x)
        w = float(self.setpoint.angular.z)
        if abs(v) < 1e-3 and abs(w) < 1e-3:
            if self.zero_since is None:
                self.zero_since = now
            if now - self.zero_since > 0.2 and not self.stopped:
                self._stop()
            return
        self.zero_since = None
        self.stopped = False
        vl = v - 0.5 * w * self.track_gauge
        vr = v + 0.5 * w * self.track_gauge
        sl = clamp(vl / (2.0 * math.pi * self.wheel_radius),
                   -self.max_rps_left, self.max_rps_left)
        sr = clamp(vr / (2.0 * math.pi * self.wheel_radius),
                   -self.max_rps_right, self.max_rps_right)
        line = f'V,{sl:.3f},{sr:.3f}'
        if line != self.last_direct_line or now - self.last_direct_send > 0.2:
            self._send(line, expect_done=False)
            self.last_direct_line = line
            self.last_direct_send = now
            self.last_action = line

    def _estop_active(self) -> bool:
        """停机闩锁是否生效（文件系统查询，节流到 5 Hz）。"""
        now = time.monotonic()
        if now - self._estop_checked < 0.2:
            return self._estop_latched
        self._estop_checked = now
        latched = os.path.exists(self.estop_path)
        if latched != self._estop_latched:
            self._estop_latched = latched
            if latched:
                self.get_logger().warning(
                    f'检测到停机闩锁 {self.estop_path} → 停止底盘，'
                    f'删除该文件（或 PC 页面点「启动」）才能继续')
            else:
                self.get_logger().info('停机闩锁已清除 → 可以继续运动')
        return latched

    def tick(self) -> None:
        now = self.now_s()
        for line in self.transport.poll():
            self._handle_reply(line)
        if not self.ready:
            # 2.5 s 还没等到 READY：主动发 `?` 问状态（只查询，不动车轮）。
            # 否则"底盘被别的进程发过命令"时会永远卡在 ready=False。
            if not self._ready_probed and now - self.t_start >= 2.5:
                self._ready_probed = True
                self.get_logger().info('没等到 READY → 发 ? 探测下位机')
                self._send('?', expect_done=False)
                self._ready_probe_t = now
            elif (self._ready_probed and not self.ready
                  and now - self._ready_probe_t >= 3.0):
                self._ready_probe_t = now
                self._send('?', expect_done=False)
            return

        # 停机闩锁优先于一切：连启动旋转也要打断
        if self._estop_active():
            self.busy = False
            self.spin_active = False
            self.spin_direct_active = False
            self.spin_remaining = 0.0
            self.spin_pending_deg = 0.0
            if not self.stopped:
                self._stop()
            return

        # 解锁后补做被暂缓的启动自转
        if not self.spin_started:
            self._start_spin()
            if not self.spin_started:
                return

        # The startup spin is a single long action per chunk; do not let the
        # normal setpoint timeout or small-step scheduler interfere with it.
        if self.spin_active:
            if self.spin_direct_active:
                # 退路：V 直控开环转完剩余角度
                self._spin_direct_tick(now)
                return
            if self.busy:
                if now - self.action_start > self.startup_spin_timeout:
                    self.get_logger().warning(
                        f'startup spin chunk timeout ({self.spin_pending_deg:.0f}deg)')
                    self.busy = False
                    self.spin_pending_deg = 0.0
                    self._send('S', expect_done=False)
                    self._spin_step_failed('chunk timeout')
                return
            if now < self.spin_settle_until:
                return          # 等底盘从上一拍/停机里站稳再发角度指令
            if self.spin_remaining > 1e-3:
                self._send_spin_chunk()
            else:
                self._finish_spin()
            return

        if self.control_mode == 'direct':
            self._direct_tick(now)
            return

        # The planner died / arrived: stop the current action promptly.
        if now - self.setpoint_time > self.setpoint_timeout:
            if not self.stopped:
                self.get_logger().warning('setpoint timeout -> S')
                self._stop()
            return

        v = float(self.setpoint.linear.x)
        w = float(self.setpoint.angular.z)

        if abs(v) < 1e-3 and abs(w) < 1e-3:
            if self.zero_since is None:
                self.zero_since = now
            if now - self.zero_since > 0.2 and not self.stopped:
                self._stop()
            return
        self.zero_since = None
        self.stopped = False

        if self.busy and self.wait_for_done:
            if now - self.action_start > self.command_timeout:
                self.get_logger().warning(
                    f'action timeout ({self.current_action}) -> S')
                self.busy = False
                self._stop()
            return

        dt = 1.0 / max(self.rate_hz, 1.0)
        self.pending_turn += w * dt
        self.pending_dist += v * dt

        # Turn first: heading errors are the stability-critical part.
        if abs(self.pending_turn) >= math.radians(self.turn_min_deg):
            step = clamp(self.pending_turn,
                         -math.radians(self.turn_max_deg),
                         math.radians(self.turn_max_deg))
            letter = 'L' if step > 0.0 else 'R'
            # STM32 固件只接受整数角度（float 会回 ERR）
            line = f'{letter},{max(1, int(round(abs(math.degrees(step)))))}'
            self.pending_turn -= step
            self._send(line)
        elif (abs(self.pending_turn) < math.radians(self.turn_hold_deg)
              and abs(self.pending_dist) >= self.forward_min_mm / 1000.0):
            # Do not keep driving forward while a heading correction is
            # accumulating: the robot would drift away from the force
            # direction between two turn actions.

            step = clamp(self.pending_dist,
                         -self.forward_max_mm / 1000.0,
                         self.forward_max_mm / 1000.0)
            letter = 'F' if step > 0.0 else 'B'
            line = f'{letter},{abs(step * 1000.0):.0f}'
            self.pending_dist -= step
            self._send(line)

        if now - self.last_log > 2.0:
            self.last_log = now
            self.get_logger().info(
                f'bridge: {self.cmd_count} cmds '
                f'(F/B={self.n_forward} L/R={self.n_turn} S={self.n_stop}), '
                f'last={self.last_action}, '
                f'pending turn={math.degrees(self.pending_turn):+.1f}deg '
                f'dist={self.pending_dist * 1000:+.0f}mm')

    def destroy_node(self) -> bool:
        if self.transport is not None:
            try:
                self._stop()
            except Exception:  # noqa: BLE001
                pass
            self.transport.close()
        return super().destroy_node()


def main() -> None:
    rclpy.init()
    node = LowerBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 正常退出，别打 traceback（见 a3d_node.main 注释）
        if type(exc).__name__ not in ('ExternalShutdownException', 'RCLError'):
            raise
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 已经被信号处理关过了
            pass


if __name__ == '__main__':
    main()
