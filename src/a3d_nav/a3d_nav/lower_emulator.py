#!/usr/bin/env python3
"""Gazebo-side emulation of the STM32 lower controller's action protocol.

This node is the simulation counterpart of the real RRC firmware described in
``HOST_UART.md``.  It accepts the same ASCII actions on ROS topics::

    F,<mm>  B,<mm>  L,<deg>  R,<deg>  S  ?

and drives the Gazebo tracked vehicle through ``/cmd_vel``.  It deliberately
mimics the non-ideal parts of the real controller that matter for the upper
computer design:

  * yaw feedback is sampled at ~30 Hz (QMI8658 loop), not at IMU rate;
  * the in-place turn uses a P controller with a 0.12 rad/s friction floor,
    a 0.8 rad/s limit and a 1 deg tolerance;
  * a new action immediately interrupts the previous one (no stale DONE);
  * ``F/B`` are closed-loop distance actions with a timeout;
  * ``READY`` is repeated every 2 s until the first action.

It is not a physics model of the motors: the STM32 speed loop is abstracted by
the Gazebo track controller, exactly as the real 100 Hz speed loop tracks the
requested track speed.
"""

import math
from collections import deque

import rclpy
from geometry_msgs.msg import Twist, Vector3
from rclpy.node import Node
from sensor_msgs.msg import Imu
from std_msgs.msg import String


def wrap_angle(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def quat_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


class LowerEmulator(Node):
    def __init__(self) -> None:
        super().__init__('lower_emulator')

        self.cmd_topic = str(self.declare_parameter('cmd_topic', '/lower/cmd').value)
        self.reply_topic = str(self.declare_parameter('reply_topic', '/lower/reply').value)
        self.cmd_vel_topic = str(self.declare_parameter('cmd_vel_topic', '/cmd_vel').value)
        self.imu_topic = str(self.declare_parameter('imu_topic', '/livox/imu').value)

        self.rate_hz = float(self.declare_parameter('rate_hz', 50.0).value)
        self.forward_speed = float(self.declare_parameter('forward_speed', 0.30).value)
        self.turn_kp = float(self.declare_parameter('turn_kp', 2.0).value)
        self.turn_max_rate = float(self.declare_parameter('turn_max_rate', 0.8).value)
        self.turn_min_rate = float(self.declare_parameter('turn_min_rate', 0.12).value)
        self.turn_tol_deg = float(self.declare_parameter('turn_tol_deg', 1.0).value)
        self.turn_timeout = float(self.declare_parameter('turn_timeout', 15.0).value)
        self.yaw_rate_hz = float(self.declare_parameter('yaw_rate_hz', 30.0).value)
        self.ready_delay = float(self.declare_parameter('ready_delay', 1.0).value)
        # Latest lower firmware: V,<l>,<r> direct track rps; measured no-load
        # safe limits are left 2.0 / right 1.9 rps (50 mm wheel).
        self.max_rps_left = float(self.declare_parameter('max_rps_left', 2.0).value)
        self.max_rps_right = float(self.declare_parameter('max_rps_right', 1.9).value)
        self.wheel_radius = float(self.declare_parameter('wheel_radius', 0.025).value)
        self.track_gauge = float(self.declare_parameter('track_gauge', 0.15).value)
        self.direct_timeout = float(self.declare_parameter('direct_timeout', 60.0).value)

        # ---- real-vehicle imperfections (deployment testing) -------------
        # These default to 'ideal' and are only used by runs/deploy/ fault
        # injection: they model track slip, turn-efficiency error, UART/board
        # latency and the command dead-band of the real chassis.
        self.speed_scale = float(self.declare_parameter('speed_scale', 1.0).value)
        self.yaw_scale = float(self.declare_parameter('yaw_scale', 1.0).value)
        self.cmd_delay = float(self.declare_parameter('cmd_delay', 0.0).value)
        self.v_deadband = float(self.declare_parameter('v_deadband', 0.0).value)
        self.w_deadband = float(self.declare_parameter('w_deadband', 0.0).value)

        self.ready = False
        self.ready_at = None
        self.last_ready = 0.0
        self.first_cmd = False

        self.state = 'idle'
        self.target_distance = None
        self.direction = 1
        self.travel = 0.0
        self.target_yaw = None
        self.turn_deg = 0.0
        self.turn_start = 0.0
        self.last_tick = None
        self.direct_left = 0.0
        self.direct_right = 0.0
        self.last_direct = 0.0
        self.zero_latched = True     # nothing commanded yet

        self.yaw = 0.0
        self.yaw_raw = 0.0
        self.yaw_valid = False
        self.last_yaw_sample = 0.0
        self._delay_q = deque()      # (due_sim, v, w) when cmd_delay > 0

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.reply_pub = self.create_publisher(String, self.reply_topic, 10)
        self.create_subscription(String, self.cmd_topic, self.on_cmd, 20)
        self.create_subscription(Imu, self.imu_topic, self.on_imu, 50)
        self.create_timer(1.0 / max(self.rate_hz, 1.0), self.tick)

        self.get_logger().info(
            f'lower emulator: v={self.forward_speed:.2f}m/s '
            f'turn={self.turn_min_rate:.2f}-{self.turn_max_rate:.2f}rad/s '
            f'tol={self.turn_tol_deg:.1f}deg yaw@{self.yaw_rate_hz:.0f}Hz '
            f'cmd={self.cmd_topic} fault={self.speed_scale:.2f}/'
            f'{self.yaw_scale:.2f}/{self.cmd_delay:.2f}s/'
            f'{self.v_deadband:.2f}/{self.w_deadband:.2f}')

    # ------------------------------------------------------------------ helpers
    def now_s(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def reply(self, text: str) -> None:
        self.reply_pub.publish(String(data=text))
        self.get_logger().debug(f'<- {text}')

    def stop_motion(self) -> None:
        """Stop and latch a single zero Twist.

        The zero is published once, not on every 50 Hz tick: a persistent zero
        stream would fight any other /cmd_vel publisher (the A3D node in
        velocity mode) and would also blip the tracks to zero between two V
        commands.  The latch is re-armed whenever motion starts.
        """
        self.state = 'idle'
        self.target_distance = None
        self.target_yaw = None
        self.direct_left = 0.0
        self.direct_right = 0.0
        if not self.zero_latched:
            self.cmd_vel_pub.publish(Twist())
            self.zero_latched = True

    def on_imu(self, msg: Imu) -> None:
        q = msg.orientation
        if (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) > 0.25:
            self.yaw_raw = quat_yaw(q.x, q.y, q.z, q.w)
            self.yaw_valid = True

    def _status(self) -> str:
        age = max(0.0, self.now_s() - self.last_yaw_sample)
        return (f'STATUS state={self.state} yaw={math.degrees(self.yaw):.1f} '
                f'ready={int(self.ready)} yawv={int(self.yaw_valid)} '
                f'age={age:.2f} dirv=1')

    # ------------------------------------------------------------------ command
    def on_cmd(self, msg: String) -> None:
        raw = msg.data.strip()
        if not raw:
            return
        parts = raw.replace(',', ' ').split()
        cmd = parts[0].upper()

        if cmd == '?':
            self.reply(self._status())
            return
        if cmd == 'T':
            l = self.direct_left
            r = self.direct_right
            self.reply(f'TELEM l={l:+.3f} r={r:+.3f} sl={l:+.3f} sr={r:+.3f} '
                       f'lp={int(max(-1000, min(1000, l / self.max_rps_left * 1000)))} '
                       f'rp={int(max(-1000, min(1000, r / self.max_rps_right * 1000)))}')
            return
        if cmd == 'V':
            try:
                l = clamp(float(parts[1]), -self.max_rps_left, self.max_rps_left)
                r = clamp(float(parts[2]), -self.max_rps_right, self.max_rps_right)
            except (ValueError, IndexError):
                self.reply('ERR')
                return
            # Apply the new track speeds directly: zeroing here would make
            # every V command blip the tracks to 0 (measured: -25% yaw at
            # 20 Hz).  Only the action state is cleared.
            self.target_distance = None
            self.target_yaw = None
            self.direct_left, self.direct_right = l, r
            self.state = 'direct'
            self.last_direct = self.now_s()
            self.first_cmd = True
            self.zero_latched = False
            self.reply(f'OK V {l:.3f} {r:.3f}')
            return

        # A new action always interrupts the previous one immediately.
        self.stop_motion()
        self.first_cmd = True

        if cmd == 'S':
            self.reply('OK STOP')
            return

        try:
            if cmd in ('F', 'B'):
                mm = float(parts[1]) if len(parts) > 1 else None
                if mm is not None:
                    mm = clamp(mm, 0.0, 10000.0)
                self.direction = 1 if cmd == 'F' else -1
                self.travel = 0.0
                self.target_distance = None if mm is None else mm / 1000.0
                self.state = 'forward'
                self.reply(f'OK {cmd}' + (f' {mm:.0f}' if mm is not None else ''))
            elif cmd in ('L', 'R'):
                deg = float(parts[1]) if len(parts) > 1 else 90.0
                deg = clamp(abs(deg), 0.0, 360.0)
                sign = 1.0 if cmd == 'L' else -1.0
                self.turn_deg = deg
                self.target_yaw = wrap_angle(self.yaw + sign * math.radians(deg))
                self.turn_start = self.now_s()
                self.state = 'turn'
                self.reply(f'OK {cmd} {deg:.1f}')
            else:
                self.reply('ERR')
        except (ValueError, IndexError):
            self.stop_motion()
            self.reply('ERR')

    # ------------------------------------------------------------------ loop
    def tick(self) -> None:
        now = self.now_s()

        if not self.ready:
            if self.ready_at is None:
                self.ready_at = now + self.ready_delay
            if now >= self.ready_at:
                self.ready = True
                self.last_ready = now
                self.reply('READY' if self.yaw_valid else 'READY NOYAW')
            return

        if not self.first_cmd and now - self.last_ready >= 2.0:
            self.last_ready = now
            self.reply('READY' if self.yaw_valid else 'READY NOYAW')

        # QMI8658-class yaw loop: update at ~30 Hz, not at the IMU's 200 Hz.
        # The emulated QMI8658 only has the IMU; no /odom fallback is used.
        if self.yaw_valid:
            if now - self.last_yaw_sample >= 1.0 / max(self.yaw_rate_hz, 1.0):
                self.yaw = self.yaw_raw
                self.last_yaw_sample = now

        dt = 1.0 / max(self.rate_hz, 1.0)
        if self.state == 'forward':
            self.zero_latched = False
            v = self.direction * self.forward_speed
            self.cmd_vel_pub.publish(Twist(linear=Vector3(x=v)))
            self.travel += self.forward_speed * dt
            if (self.target_distance is not None
                    and self.travel >= self.target_distance - 0.002):
                done = 'F' if self.direction > 0 else 'B'
                self.stop_motion()
                self.reply(f'DONE {done}')
        elif self.state == 'direct':
            if now - self.last_direct > self.direct_timeout:
                self.stop_motion()
                self.reply('DONE V TIMEOUT')
            else:
                vl = self.direct_left * 2.0 * math.pi * self.wheel_radius
                vr = self.direct_right * 2.0 * math.pi * self.wheel_radius
                v_cmd = 0.5 * (vl + vr)
                w_cmd = (vr - vl) / self.track_gauge
                # real chassis: slip scales forward, turn efficiency scales yaw,
                # the firmware ignores sub-dead-band commands, and the UART +
                # speed-loop add a transport delay.
                v_cmd *= self.speed_scale
                w_cmd *= self.yaw_scale
                if abs(v_cmd) < self.v_deadband:
                    v_cmd = 0.0
                if abs(w_cmd) < self.w_deadband:
                    w_cmd = 0.0
                if self.cmd_delay > 0.0:
                    # replay the command from `cmd_delay` seconds ago
                    self._delay_q.append((now, v_cmd, w_cmd))
                    cut = now - self.cmd_delay
                    while self._delay_q and self._delay_q[0][0] < cut:
                        _, v_cmd, w_cmd = self._delay_q.popleft()
                self.zero_latched = False
                self.cmd_vel_pub.publish(Twist(
                    linear=Vector3(x=v_cmd),
                    angular=Vector3(z=w_cmd)))
        elif self.state == 'turn':
            err = wrap_angle(self.target_yaw - self.yaw)
            w = clamp(self.turn_kp * err, -self.turn_max_rate, self.turn_max_rate)
            if abs(w) < self.turn_min_rate and abs(err) > math.radians(self.turn_tol_deg):
                w = math.copysign(self.turn_min_rate, err)
            self.zero_latched = False
            self.cmd_vel_pub.publish(Twist(angular=Vector3(z=w)))
            if abs(err) <= math.radians(self.turn_tol_deg):
                letter = 'L' if self.turn_deg > 0 else 'R'
                deg = self.turn_deg
                self.stop_motion()
                self.reply(f'DONE {letter} {deg:.1f}')
            elif now - self.turn_start > self.turn_timeout:
                letter = 'L' if self.turn_deg > 0 else 'R'
                deg = self.turn_deg
                self.stop_motion()
                self.reply(f'DONE {letter} {deg:.1f} TIMEOUT')
        # idle: stop_motion() already latched a single zero; do not republish,
        # otherwise a 50 Hz zero stream would keep overriding other publishers


def main() -> None:
    rclpy.init()
    node = LowerEmulator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
