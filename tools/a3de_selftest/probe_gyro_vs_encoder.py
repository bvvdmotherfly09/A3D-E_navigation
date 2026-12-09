#!/usr/bin/env python3
"""陀螺符号 vs 编码器符号（架空台上做原地转向对比）。

在同一个进程里同时：
  * 直接开串口发 ``V,<r>,<-r>`` 原地右转；
  * 用 ROS 收 ``/livox/imu`` 的 ``angular_velocity.z``；
然后比较"编码器算出的 dyaw"与"陀螺积分出的 dyaw"是否同号、量级是否一致。

这是 P0 航向融合（``yaw_fusion``）能不能用的前提：符号反了整车航向会越修越歪。

    python3 probe_gyro_vs_encoder.py --port /dev/ttyACM0 --rps 0.5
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

WHEEL_R = 0.025
GAUGE = 0.150


class Gyro(Node):
    def __init__(self) -> None:
        super().__init__('gyro_probe')
        q = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.samples: list = []          # (stamp, wz)
        self.quats: list = []
        self.create_subscription(Imu, '/livox/imu', self.on_imu, q)

    def on_imu(self, msg: Imu) -> None:
        self.samples.append((time.monotonic(), float(msg.angular_velocity.z)))
        q = msg.orientation
        self.quats.append((q.x, q.y, q.z, q.w))


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--rps', type=float, default=0.5)
    ap.add_argument('--secs', type=float, default=2.0)
    args = ap.parse_args()

    import serial

    rclpy.init()
    gyro = Gyro()
    spin_stop = threading.Event()

    def spin() -> None:
        while not spin_stop.is_set():
            rclpy.spin_once(gyro, timeout_sec=0.02)

    th = threading.Thread(target=spin, daemon=True)
    th.start()
    time.sleep(2.0)

    ser = serial.Serial(args.port, 115200, timeout=0.05)
    ser.reset_input_buffer()
    lines: queue.Queue = queue.Queue()

    def reader() -> None:
        while not spin_stop.is_set():
            try:
                raw = ser.readline()
            except Exception:  # noqa: BLE001
                return
            if raw:
                lines.put(raw.decode(errors='ignore').strip())

    threading.Thread(target=reader, daemon=True).start()
    time.sleep(0.3)

    def telem() -> list:
        time.sleep(0.05)
        ser.write(b'T\n'); ser.flush()
        time.sleep(0.05)
        out = []
        while True:
            try:
                ln = lines.get_nowait()
            except queue.Empty:
                return out
            if ln.upper().startswith('TELEM'):
                f = {}
                for tok in ln.split():
                    if '=' in tok:
                        k, _, v = tok.partition('=')
                        try:
                            f[k.lower()] = float(v)
                        except ValueError:
                            pass
                if 'l' in f:
                    out.append((time.monotonic(), f))
        return out

    print('== 静止 2 s：陀螺零偏 ==')
    gyro.samples.clear()
    idle = telem() * 0
    t0 = time.monotonic()
    while time.monotonic() - t0 < 2.0:
        idle.extend(telem())
    bias = (sum(w for _, w in gyro.samples) / max(1, len(gyro.samples)))
    print(f'   陀螺 z 均值 = {bias:+.5f} rad/s ({math.degrees(bias):+.2f} deg/s)')

    print(f'== 原地右转 V,{args.rps:.2f},{-args.rps:.2f} {args.secs:.0f} s ==')
    ser.write(f'V,{args.rps:.2f},{-args.rps:.2f}\n'.encode()); ser.flush()
    time.sleep(0.05)
    gyro.samples.clear()
    tel: list = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < args.secs:
        tel.extend(telem())
    ser.write(b'S\n'); ser.flush()
    time.sleep(0.5)
    ser.write(b'S\n'); ser.flush()

    enc_yaw = 0.0
    prev = None
    for t, f in tel:
        if prev is not None:
            dt = t - prev[0]
            if 0 < dt < 0.5:
                enc_yaw += (f['r'] - f['l']) * 2 * math.pi * WHEEL_R / GAUGE * dt
        prev = (t, f)
    if len(gyro.samples) > 1:
        ts = [t for t, _ in gyro.samples]
        span = ts[-1] - ts[0]
        g_int = sum(w for _, w in gyro.samples[1:]) * (span / (len(ts) - 1))
    else:
        span = g_int = 0.0
    g_int -= bias * span

    print(f'   编码器 dyaw = {math.degrees(enc_yaw):+.2f} deg  ({len(tel)} 个 TELEM)')
    print(f'   陀螺   dyaw = {math.degrees(g_int):+.2f} deg  ({len(gyro.samples)} 条 IMU, '
          f'{span:.2f} s，已减零偏)')
    if abs(enc_yaw) > 1e-3 and abs(g_int) > 1e-3:
        same = (enc_yaw > 0) == (g_int > 0)
        print(f'   {"✔" if same else "✘"} 符号{"一致" if same else "相反（陀螺 z 需取反！）"}'
              f'；比值 陀螺/编码器 = {g_int / enc_yaw:.3f}')
    qs = gyro.quats[-1] if gyro.quats else None
    if qs:
        norm = math.sqrt(sum(v * v for v in qs))
        print(f'   末帧四元数 = ({qs[0]:+.3f}, {qs[1]:+.3f}, {qs[2]:+.3f}, {qs[3]:+.3f}) '
              f'|q|={norm:.3f}')
        if norm > 0.5:
            yaw = math.atan2(2 * (qs[3] * qs[2] + qs[0] * qs[1]),
                             1 - 2 * (qs[1] ** 2 + qs[2] ** 2))
            print(f'   驱动自带 yaw = {math.degrees(yaw):+.2f} deg')

    spin_stop.set()
    ser.close()
    th.join(timeout=1.0)
    gyro.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
