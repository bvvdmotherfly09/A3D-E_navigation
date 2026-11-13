#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 Nav2 的 /cmd_vel 翻译成下位机的 ASCII 动作指令（F/B/L/R/S）。

下位机协议（HOST_UART.md）只支持相对动作：F,<mm> / B,<mm> / L,<deg> / R,<deg> / S，
不支持连续的 v/ω 流。所以这里做"分块执行"：每 step 时间把速度积分成一小段动作发出去，
新指令会立即打断上一条，效果接近连续控制。

    ros2 run a3d_bringup cmd_vel_uart.py                       # 真正驱动
    ros2 run a3d_bringup cmd_vel_uart.py --dry-run             # 只打印不发送（安全调试）
    ros2 run a3d_bringup cmd_vel_uart.py --port /dev/ttyACM0 --max-linear 0.3

安全：超过 deadman 时间没收到 /cmd_vel 会自动发 S 停车。
"""

import argparse
import os
import select
import sys
import termios
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

SPEED = {9600: termios.B9600, 19200: termios.B19200, 38400: termios.B38400,
         57600: termios.B57600, 115200: termios.B115200}


class ChassisPort:
    """8N1 raw 串口，按行写。"""

    def __init__(self, path: str, baud: int):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attr = termios.tcgetattr(self.fd)
        iflag, oflag, cflag, lflag, _i, _o, cc = attr
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                   | termios.INLCR | termios.IGNCR | termios.ICRNL
                   | termios.IXON | termios.IXOFF)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                   | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        sp = SPEED[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, sp, sp, cc])
        self.buf = b""

    def write(self, cmd: str) -> None:
        os.write(self.fd, (cmd + "\n").encode())

    def drain(self, timeout: float = 0.0) -> list:
        out, end = [], time.monotonic() + timeout
        while True:
            left = max(0.0, end - time.monotonic())
            if not select.select([self.fd], [], [], left)[0]:
                break
            try:
                chunk = os.read(self.fd, 4096)
            except (BlockingIOError, OSError):
                break
            if not chunk:
                break
            self.buf += chunk
            while b"\n" in self.buf:
                raw, _, self.buf = self.buf.partition(b"\n")
                text = raw.decode("ascii", "ignore").strip()
                if text:
                    out.append(text)
        return out

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


class CmdVelBridge(Node):
    def __init__(self, port: str, baud: int, dry_run: bool, step: float,
                 max_linear: float, max_angular: float, deadman: float,
                 estop_file: str = "", estop_hold: float = 10.0):
        super().__init__('cmd_vel_uart')
        self.dry_run = dry_run
        self.step = step
        self.max_linear = max_linear
        self.max_angular = max_angular
        self.deadman = deadman
        self.estop_file = estop_file or "/home/cat/work_space_A3DE/.estop"
        self.estop_hold = estop_hold
        self.port = None if dry_run else ChassisPort(port, baud)
        self.last_rx = 0.0
        self.last_emit = 0.0
        self.stopped = True
        self.lock = threading.Lock()
        self.v = 0.0
        self.w = 0.0
        self.flip = 0
        self.create_subscription(Twist, '/cmd_vel', self.on_twist, 10)
        self.create_timer(step, self.tick)
        self.get_logger().info(
            f"cmd_vel → {'DRY-RUN（不发送）' if dry_run else port}  "
            f"step={step}s deadman={deadman}s max=(v={max_linear}, w={max_angular})")

    # ---------------------------------------------------------------- 回调
    def on_twist(self, msg: Twist) -> None:
        with self.lock:
            v = max(-self.max_linear, min(self.max_linear, msg.linear.x))
            w = max(-self.max_angular, min(self.max_angular, msg.angular.z))
            self.v, self.w = v, w
            self.last_rx = time.monotonic()

    def send(self, cmd: str) -> None:
        if self.dry_run:
            self.get_logger().info(f"[dry-run] TX {cmd}")
            return
        try:
            self.port.write(cmd)
            for line in self.port.drain(0.05):
                if line.startswith(("ERR", "WARN")):
                    self.get_logger().warn(f"底盘: {line}")
                elif line.startswith(("OK", "DONE", "READY")):
                    self.get_logger().info(f"TX {cmd}  ← 底盘 {line}")
                else:
                    self.get_logger().debug(f"底盘: {line}")
        except OSError as exc:
            self.get_logger().error(f"串口写失败: {exc}")

    # ---------------------------------------------------------------- 主循环
    def estop_active(self) -> bool:
        """紧急停机闩锁：web_ui.py 点停机后会 touch 这个文件。"""
        try:
            return (time.time() - os.path.getmtime(self.estop_file)) < self.estop_hold
        except OSError:
            return False

    def tick(self) -> None:
        now = time.monotonic()
        if self.estop_active():
            if not self.stopped:
                self.get_logger().warn("紧急停机闩锁生效，停车并忽略 cmd_vel")
                self.send("S")
                self.stopped = True
            return
        with self.lock:
            v, w, last = self.v, self.w, self.last_rx

        # 断流保护：超时没有新速度 → 停车
        if now - last > self.deadman:
            if not self.stopped:
                self.get_logger().info("deadman 超时，停车")
                self.send("S")
                self.stopped = True
            self.v = self.w = 0.0
            return

        # 速度太小当停车
        if abs(v) < 0.02 and abs(w) < 0.15:
            if not self.stopped:
                self.send("S")
                self.stopped = True
            return

        self.stopped = False
        # 直行分量与转向分量谁更"划算"：按完成这段动作所需时间
        t_lin = abs(v) / max(self.max_linear, 1e-6)
        t_ang = abs(w) / max(self.max_angular, 1e-6)

        if t_ang > t_lin:
            deg = w * self.step * 180.0 / 3.141592653589793
            if abs(deg) < 3.0:
                deg = 3.0 if deg >= 0 else -3.0
            self.send(f"{'L' if deg > 0 else 'R'},{abs(deg):.0f}")
        else:
            mm = abs(v) * self.step * 1000.0
            if mm < 20.0:
                mm = 20.0
            self.send(f"{'F' if v > 0 else 'B'},{mm:.0f}")

    def destroy_node(self) -> bool:
        try:
            self.send("S")
        except Exception:  # noqa: BLE001
            pass
        if self.port:
            self.port.close()
        return super().destroy_node()


def main() -> int:
    ap = argparse.ArgumentParser(description="Nav2 /cmd_vel → 下位机串口")
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--dry-run', action='store_true', help='只打印不发串口')
    ap.add_argument('--step', type=float, default=0.5, help='每段动作时长（秒）')
    ap.add_argument('--max-linear', type=float, default=0.30, help='限速 m/s')
    ap.add_argument('--max-angular', type=float, default=0.9, help='限速 rad/s')
    ap.add_argument('--deadman', type=float, default=0.8, help='收不到 cmd_vel 多久停车')
    ap.add_argument('--estop-file', default='/home/cat/work_space_A3DE/.estop')
    ap.add_argument('--estop-hold', type=float, default=10.0,
                    help='紧急停机后多久内忽略 cmd_vel（秒）')
    a = ap.parse_args()

    rclpy.init()
    node = CmdVelBridge(a.port, a.baud, a.dry_run, a.step,
                        a.max_linear, a.max_angular, a.deadman,
                        a.estop_file, a.estop_hold)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
