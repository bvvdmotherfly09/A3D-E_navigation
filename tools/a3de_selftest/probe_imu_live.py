#!/usr/bin/env python3
"""实时 IMU 示波器：把 `/livox/imu` 与下位机的 `STATUS yaw` 同屏对比。

用途：**手转车体时**立刻看出陀螺到底有没有在测角速度、符号对不对、量级对不对。
（Mid-360 的 IMU 只出 gyro+acc，没有姿态四元数，所以现场只能靠"转一下看数"。）

    python3 probe_imu_live.py                 # 只看雷达 IMU
    python3 probe_imu_live.py --port /dev/ttyACM0   # 同时读下位机 QMI8658 的 yaw
    python3 probe_imu_live.py --secs 30 --csv /tmp/imu.csv

输出每 0.5 s 一行::

    t= 12.5 |a|=0.995 tilt=4.98° |  gyro(x,y,z)=(-0.01,+0.02,+12.7)°/s  ∫z=+21.3°  | 下位机 yaw=-15.2°

判据（手转 360° 时）：
* `gyro z` 应该稳定指向 ±12.6 °/s 量级（=0.22 rad/s），不是 0、也不该是 60 倍
* `∫z` 的累计应≈手转的角度，且与下位机 `yaw` 的**变化量同号**
* `tilt`（安装倾角）在转动中基本不变（≈5°）
"""
from __future__ import annotations

import argparse
import math
import queue
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu


class ImuTap(Node):
    def __init__(self) -> None:
        super().__init__('imu_live_tap')
        q = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.latest = None
        self.n = 0
        self.create_subscription(Imu, '/livox/imu', self.cb, q)

    def cb(self, msg: Imu) -> None:
        self.latest = msg
        self.n += 1


class SerialTap:
    """只发 `?` 读 STATUS，不发任何会动车的指令。"""

    def __init__(self, port: str) -> None:
        import serial

        self.ser = serial.Serial(port, 115200, timeout=0.05)
        self.ser.reset_input_buffer()
        self.yaw = None
        self.raw = ''
        self.lines: queue.Queue = queue.Queue()
        self.stop = threading.Event()
        threading.Thread(target=self._reader, daemon=True).start()

    def _reader(self) -> None:
        buf = ''
        while not self.stop.is_set():
            try:
                buf += self.ser.read(max(1, self.ser.in_waiting or 1)).decode(
                    errors='ignore')
            except Exception:  # noqa: BLE001
                return
            while '\n' in buf:
                line, _, buf = buf.partition('\n')
                line = line.strip()
                if line.startswith('STATUS'):
                    self.raw = line
                    for tok in line.split():
                        if tok.startswith('yaw='):
                            try:
                                self.yaw = float(tok[4:])
                            except ValueError:
                                pass

    def poll(self) -> None:
        try:
            self.ser.write(b'?\n')
            self.ser.flush()
        except Exception:  # noqa: BLE001
            pass

    def close(self) -> None:
        self.stop.set()
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='')
    ap.add_argument('--secs', type=float, default=20.0)
    ap.add_argument('--csv', default='')
    ap.add_argument('--every', type=float, default=0.5)
    args = ap.parse_args()

    rclpy.init()
    tap = ImuTap()
    ser = SerialTap(args.port) if args.port else None
    spin_stop = threading.Event()

    def spin() -> None:
        while not spin_stop.is_set():
            try:
                rclpy.spin_once(tap, timeout_sec=0.02)
            except (KeyboardInterrupt, Exception):  # noqa: BLE001
                return

    threading.Thread(target=spin, daemon=True).start()
    time.sleep(1.5)

    f = None
    if args.csv:
        f = open(args.csv, 'w', buffering=1)
        f.write('t,ax,ay,az,gx,gy,gz,yaw_stm32\n')

    integ_z = 0.0
    integ_y = 0.0
    prev_t = None
    hist = []
    t0 = time.monotonic()
    next_print = t0
    yaw_stm_start = None
    print(f'实时 IMU（{args.secs:.0f} s）。**现在手转车体 90–360°，看 gyro 与 ∫z 有没有跟着走。**')
    if ser is None:
        print('（没给 --port，只显示雷达 IMU；加上 --port /dev/ttyACM0 可同时看下位机 yaw）')
    print('  t[s]  |a|[g]  倾角     gyro(x,y,z) [deg/s]        ∫z[deg]  ∫y[deg]'
          + ('   下位机yaw[deg]' if ser else ''))
    try:
      while time.monotonic() - t0 < args.secs:
        if ser is not None and time.monotonic() - t0 > 0.2:
            ser.poll()
        m = tap.latest
        now = time.monotonic()
        if m is not None:
            a = m.linear_acceleration
            g = m.angular_velocity
            st = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if prev_t is not None:
                dt = st - prev_t
                if 0.0 < dt < 0.5:
                    integ_z += g.z * dt
                    integ_y += g.y * dt
            prev_t = st
            hist.append((now - t0, a.x, a.y, a.z, g.x, g.y, g.z,
                         ser.yaw if ser else float('nan')))
            if f:
                f.write('%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%s\n'
                        % (now - t0, a.x, a.y, a.z, g.x, g.y, g.z,
                           '' if ser is None or ser.yaw is None else f'{ser.yaw:.1f}'))
            if ser is not None and ser.yaw is not None and yaw_stm_start is None:
                yaw_stm_start = ser.yaw
            if now >= next_print:
                next_print = now + args.every
                mag = math.sqrt(a.x * a.x + a.y * a.y + a.z * a.z)
                tilt = math.degrees(math.atan2(math.hypot(a.x, a.y), abs(a.z)))
                line = (f'  {now - t0:5.1f}  {mag:6.3f}  {tilt:5.2f}°  '
                        f'({math.degrees(g.x):+7.1f},{math.degrees(g.y):+7.1f},'
                        f'{math.degrees(g.z):+7.1f})  '
                        f'{math.degrees(integ_z):+8.1f} {math.degrees(integ_y):+8.1f}')
                if ser is not None:
                    if ser.yaw is None:
                        line += '   (下位机无回应)'
                    else:
                        d = '' if yaw_stm_start is None else \
                            f' (Δ{ser.yaw - yaw_stm_start:+.1f})'
                        line += f'   {ser.yaw:+7.1f}{d}'
                print(line, flush=True)
        time.sleep(0.02)

    except KeyboardInterrupt:
        print('\n(Ctrl-C：提前收尾，下面照常出汇总)')
    spin_stop.set()
    if ser is not None:
        ser.close()
    if f:
        f.close()
    # 汇总
    if hist:
        gz = [h[6] for h in hist]
        gy = [h[5] for h in hist]
        import statistics as S
        print('\n=== 汇总（%d 帧 / %.1f s）===' % (len(hist), hist[-1][0]))
        print('  gyro z: 均值 %+.3f °/s  std %.3f  max|.| %.2f'
              % (math.degrees(S.mean(gz)), math.degrees(S.pstdev(gz)),
                 math.degrees(max(abs(v) for v in gz))))
        print('  gyro y: 均值 %+.3f °/s  std %.3f  max|.| %.2f'
              % (math.degrees(S.mean(gy)), math.degrees(S.pstdev(gy)),
                 math.degrees(max(abs(v) for v in gy))))
        print('  ∫gyro z = %+.1f°   ∫gyro y = %+.1f°'
              % (math.degrees(integ_z), math.degrees(integ_y)))
        if ser is not None and yaw_stm_start is not None and ser.yaw is not None:
            print('  下位机 yaw：%.1f° → %.1f°（Δ%+.1f°）'
                  % (yaw_stm_start, ser.yaw, ser.yaw - yaw_stm_start))
            print('  → 手转时若 ∫gyro z 的**变化**与 Δyaw 同号同量级，陀螺就可用；'
                  '反号则 gyro_scale 要取负。')
        if args.csv:
            print(f'  CSV: {args.csv}')
    tap.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
