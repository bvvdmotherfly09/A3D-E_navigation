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
import queue
import threading
from collections import deque

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Bool, Float64MultiArray, String

from .odom_math import track_speeds_to_twist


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
        """Read bytes, emit only **complete** lines.

        ``readline()`` returns whatever arrived when the 50 ms port timeout
        expires, so under load a reply can come back as two fragments.  Emitting
        fragments loses the reply entirely (they are not ``TELEM``/``STATUS``/
        ``DONE``), which on the bench cost ~25% of the encoder samples at 10 Hz
        polling.  Buffer the partial tail instead.
        """
        buf = ''
        while not self.stop_event.is_set():
            try:
                chunk = self.ser.read(max(1, self.ser.in_waiting or 1))
            except Exception:  # noqa: BLE001 - serial unplug / driver error
                break
            if not chunk:
                continue
            buf += chunk.decode(errors='ignore')
            while '\n' in buf:
                line, _, buf = buf.partition('\n')
                line = line.strip()
                if line:
                    self.replies.put(line)
            if len(buf) > 4096:      # 行太长：丢，防止无界增长
                buf = ''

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
        self.startup_spin_chunk_deg = float(
            self.declare_parameter('startup_spin_chunk_deg', 180.0).value)
        self.startup_spin_timeout = float(
            self.declare_parameter('startup_spin_timeout', 20.0).value)

        # ---- encoder telemetry (T -> TELEM l= r= sl= sr= lp= rp=) ----------
        # The firmware answers ``T`` without interrupting the running motion
        # (app.c: HOST_CMD_TELEM returns before chassis->stop), so polling it
        # while streaming ``V,<l>,<r>`` is safe.  This turns the board's
        # command-only dead reckoning into measured wheel odometry.
        self.wheel_enabled = bool(
            self.declare_parameter('wheel_enabled', True).value)
        self.wheel_topic = str(
            self.declare_parameter('wheel_topic', '/a3d/odom_cmd').value)
        self.wheel_poll_hz = float(
            self.declare_parameter('wheel_poll_hz', 10.0).value)
        # 'rps' = use l/r (measured track rps, left already sign-corrected by
        #         the firmware: TELEM l=-motors[0]->rps)   ← 板上唯一可用
        # 'pulses' = *不推荐*：台架实测固件的 lp/rp 是 **PWM 占空比**
        #         （app.c 的注释也是「实测左右履带 rps、目标 rps、PWM」；
        #         0.333 rps 跑 2.6 s 只回 249/281，而 1980 counts/rev 应给上千，
        #         实测比例 0.14）。设成 pulses 会告警并回退 rps。
        self.wheel_source = str(
            self.declare_parameter('wheel_source', 'rps').value).lower()
        self.wheel_counts_per_rev = float(
            self.declare_parameter('wheel_counts_per_rev', 1980.0).value)
        self.left_pulse_sign = float(
            self.declare_parameter('left_pulse_sign', -1.0).value)
        self.wheel_max_dt = float(
            self.declare_parameter('wheel_max_dt', 0.5).value)
        self.wheel_max_step = float(
            self.declare_parameter('wheel_max_step', 0.5).value)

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
        self.last_query = 0.0
        self.cmd_count = 0
        self.spin_remaining = 0.0
        self.spin_started = False
        self.spin_active = False
        self.n_forward = 0
        self.n_turn = 0
        self.n_stop = 0
        # encoder telemetry state
        self.telem_t = 0.0
        self.telem_prev = None          # (t, l_rps, r_rps, lp, rp)
        self.n_telem = 0
        self.n_telem_skip = 0
        self.last_telem_log = 0.0
        self._rps_ratio_sum = 0.0
        self._rps_ratio_ref = 0.0
        self._rps_ratio_n = 0

        spin_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.spin_done_pub = self.create_publisher(
            Bool, '/a3d/startup_spin_done', spin_qos)
        self.odom_cmd_pub = self.create_publisher(
            Float64MultiArray, self.wheel_topic, 20)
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
        if self.wheel_enabled:
            self.get_logger().info(
                f'encoder telemetry: T poll {self.wheel_poll_hz:.0f} Hz -> '
                f'{self.wheel_topic} (source={self.wheel_source})')
            if self.wheel_source != 'rps':
                self.get_logger().warning(
                    f'wheel_source={self.wheel_source} 不可用：固件的 lp/rp 是 PWM '
                    f'占空比，不是编码器计数（台架实测比例 0.14）。已回退 rps。')
                self.wheel_source = 'rps'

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

    def _handle_reply(self, line: str) -> None:
        upper = line.upper()
        if upper.startswith('READY'):
            if not self.ready:
                self.get_logger().info(f'lower ready: {line}')
            self.ready = True
            if not self.spin_started:
                self.spin_started = True
                if self.startup_spin_deg > 0.0:
                    self.spin_active = True
                    self.spin_remaining = abs(self.startup_spin_deg)
                    self.get_logger().info(
                        f'startup spin: {self.spin_remaining:.0f} deg in '
                        f'{self.startup_spin_chunk_deg:.0f} deg chunks')
                    self._send_spin_chunk()
                else:
                    self._finish_spin()
        elif upper.startswith('OK'):
            # OK STOP is a terminal reply, not an action waiting for DONE.
            self.busy = not upper.startswith('OK STOP')
        elif upper.startswith('DONE'):
            self.busy = False
            self.current_action = None
            self.get_logger().debug(f'<- {line}')
        elif upper.startswith('ERR') or upper.startswith('WARN'):
            self.get_logger().warning(f'lower reply: {line}')
            self.busy = False
            if self.spin_active:
                self.spin_active = False
                self._finish_spin()
        elif upper.startswith('STATUS'):
            # A STATUS with ready=1 proves the board is up even if the bridge
            # opened the port after the READY burst (README: 'send ? instead').
            if 'ready=1' in line.lower() and not self.ready:
                self.get_logger().info(f'lower ready via STATUS: {line[:40]}')
                self.ready = True
                if not self.spin_started:
                    self.spin_started = True
                    self._finish_spin()
            self.get_logger().debug(f'<- {line}')
        elif upper.startswith('TELEM'):
            self._on_telem(line)
        else:
            self.get_logger().debug(f'<- {line}')

    # --------------------------------------------------- encoder telemetry
    @staticmethod
    def _parse_telem(line: str) -> dict:
        """``TELEM l=+0.512 r=-0.498 sl=... lp=123 rp=-45`` -> ``{key: float}``."""
        out = {}
        for tok in line.split():
            if '=' not in tok:
                continue
            key, _, val = tok.partition('=')
            try:
                out[key.strip().lower()] = float(val)
            except ValueError:
                continue
        return out

    def _on_telem(self, line: str) -> None:
        """Turn one ``TELEM`` reply into a measured ``[d_m, d_theta, v, w]``."""
        f = self._parse_telem(line)
        if 'l' not in f or 'r' not in f:
            return
        now = self.now_s()
        prev = self.telem_prev
        self.telem_prev = (now, f['l'], f['r'], f.get('lp'), f.get('rp'))
        self.n_telem += 1
        if prev is None:
            return
        dt = now - prev[0]
        if dt <= 1e-4 or dt > self.wheel_max_dt:
            # First sample after a gap (or a call that took too long): the
            # displacement over that gap is unknown, so drop it rather than
            # integrating a window we cannot attribute.
            self.n_telem_skip += 1
            return

        # 台架实测：lp/rp 是 PWM，只有 l/r（实测履带 rps）能积分成距离。
        v, w = track_speeds_to_twist(
            f['l'], f['r'], self.wheel_radius, self.track_gauge)
        d, dyaw = v * dt, w * dt
        # 实测/目标 rps 的比值，用来回填 odom_v_scale（台架空载时该 ≈1）
        if 'sl' in f and 'sr' in f and abs(f['sl']) + abs(f['sr']) > 0.05:
            self._rps_ratio_sum += 0.5 * (f['l'] + f['r'])
            self._rps_ratio_ref += 0.5 * (f['sl'] + f['sr'])
            self._rps_ratio_n += 1

        if not (math.isfinite(d) and math.isfinite(dyaw)):
            self.n_telem_skip += 1
            return
        if abs(d) > self.wheel_max_step:
            self.n_telem_skip += 1
            return

        msg = Float64MultiArray()
        msg.data = [float(d), float(dyaw), float(d / dt), float(dyaw / dt)]
        self.odom_cmd_pub.publish(msg)
        if now - self.last_telem_log > 10.0:
            self.last_telem_log = now
            ratio = (self._rps_ratio_sum / self._rps_ratio_ref
                     if abs(self._rps_ratio_ref) > 1e-6 else float('nan'))
            self.get_logger().info(
                f'wheel odom: {self.n_telem} telems, '
                f'{self.n_telem_skip} skipped; last d={d:+.4f} m '
                f'dyaw={math.degrees(dyaw):+.2f} deg '
                f'(l={f["l"]:+.3f} r={f["r"]:+.3f} rps, '
                f'实测/目标={ratio:.3f})')
            self._rps_ratio_sum = self._rps_ratio_ref = 0.0
            self._rps_ratio_n = 0

    def _send_spin_chunk(self) -> None:
        if self.spin_remaining <= 1e-3:
            self._finish_spin()
            return
        chunk = min(self.spin_remaining, self.startup_spin_chunk_deg)
        self.spin_remaining -= chunk
        self._send(f'L,{chunk:.1f}')
        self.get_logger().info(
            f'spin: L,{chunk:.1f} (remaining {self.spin_remaining:.1f} deg)')

    def _finish_spin(self) -> None:
        self.spin_active = False
        self.spin_remaining = 0.0
        self.pending_turn = 0.0
        self.pending_dist = 0.0
        self.zero_since = None
        self.stopped = True
        self.spin_done_pub.publish(Bool(data=True))
        self.get_logger().info('startup spin done; A3D navigation may start')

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
        # 固件的 s_host_pending 只有一个槽，落在同一个 10 ms 窗口里的两条命令
        # 只有后到的会执行。刚发过 T 就等下一拍再发 V —— V（安全相关）优先，
        # 丢一个 TELEM 样本只是慢一点里程计，丢 V 会让车按旧速度再跑 50 ms。
        if now - self.telem_t < 0.02:
            return
        if line != self.last_direct_line or now - self.last_direct_send > 0.2:
            self._send(line, expect_done=False)
            self.last_direct_line = line
            self.last_direct_send = now
            self.last_action = line

    def tick(self) -> None:
        now = self.now_s()
        for line in self.transport.poll():
            self._handle_reply(line)
        if not self.ready:
            # The board may have finished its READY burst before we opened the
            # port; poll STATUS until it answers ready=1.
            if now - self.last_query > 3.0:
                self.last_query = now
                try:
                    self.transport.send('?')
                except Exception:  # noqa: BLE001 - serial unplug
                    pass
            return

        # Encoder telemetry: ``T`` is read-only in the firmware (app.c returns
        # before chassis->stop), so it never interrupts the running motion.
        # Poll it before the motion scheduler so odometry keeps ticking during
        # the startup spin and during long actions too.
        # 0.9×周期而不是 1.0×：tick 是 20 Hz 定时器，抖动一多就会"差一点点
        # 不够 100 ms"被跳过，实测有效轮询率掉到 ~8 Hz（要的是 10 Hz）。
        if (self.wheel_enabled
                and now - self.telem_t >= 0.9 / max(1.0, self.wheel_poll_hz)):
            self.telem_t = now
            try:
                self.transport.send('T')
            except Exception:  # noqa: BLE001 - serial unplug
                pass

        # The startup spin is a single long action per chunk; do not let the
        # normal setpoint timeout or small-step scheduler interfere with it.
        if self.spin_active:
            if self.busy:
                if now - self.action_start > self.startup_spin_timeout:
                    self.get_logger().warning('startup spin chunk timeout -> abort')
                    self.busy = False
                    self._send('S', expect_done=False)
                    self._finish_spin()
                return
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
            line = f'{letter},{abs(math.degrees(step)):.2f}'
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
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
