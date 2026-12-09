#!/usr/bin/env python3
"""验证**节点内部**的航向：`/a3d/status` 的 yaw 是否跟着车体转。

背景：Mid-360 不发姿态四元数，V3 的 `yaw_source=fused` 原本会拿到恒等四元数
→ `yaw = imu_yaw(0) + yaw_corr` → 航向冻住。已改成"恒等四元数 = 没有姿态，
回退到 /a3d/body_odom 的 yaw"。本脚本就是这条修复的现场判据。

    # 先起栈（另开终端）
    ./run_a3de.sh --no-pc
    # 再跑本脚本，然后手转车体 90–360°
    python3 tools/a3de_selftest/probe_stack_yaw.py

判据：`节点yaw` 的**变化量**应≈`∫gyro` 的**变化量**（差值 <5° = 通过）。
"""
from __future__ import annotations

import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu
from std_msgs.msg import String


class Tap(Node):
    def __init__(self) -> None:
        super().__init__('stack_yaw_probe')
        q = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.node_yaw = None
        self.node_state = ''
        self.gyro_z = None
        self.integ = 0.0
        self.prev = None
        self.create_subscription(String, '/a3d/status', self.on_status, 10)
        self.create_subscription(Imu, '/livox/imu', self.on_imu, q)

    def on_status(self, msg: String) -> None:
        try:
            j = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        if j.get('yaw') is not None:
            self.node_yaw = math.degrees(float(j['yaw']))
        self.node_state = j.get('state', '')

    def on_imu(self, msg: Imu) -> None:
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.gyro_z = msg.angular_velocity.z
        if self.prev is not None:
            dt = st - self.prev
            if 0.0 < dt < 0.5:
                self.integ += self.gyro_z * dt
        self.prev = st


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=40.0)
    ap.add_argument('--every', type=float, default=1.0)
    args = ap.parse_args()
    rclpy.init()
    tap = Tap()
    t0 = time.monotonic()
    print('车体静止时应先读一次基线；然后**手转 90–360°**。')
    print('  t[s]   ∫gyro_z[deg]   节点yaw[deg]   state')
    base_i = base_n = None
    nxt = t0
    try:
        while time.monotonic() - t0 < args.secs:
            rclpy.spin_once(tap, timeout_sec=0.02)
            if time.monotonic() >= nxt and tap.node_yaw is not None:
                nxt = time.monotonic() + args.every
                if base_i is None:
                    base_i, base_n = tap.integ, tap.node_yaw
                print('  %5.1f  %+12.1f  %+12.1f   %s'
                      % (time.monotonic() - t0, math.degrees(tap.integ),
                         tap.node_yaw, tap.node_state), flush=True)
    except KeyboardInterrupt:
        print('\n(Ctrl-C)')
    if base_i is not None and tap.node_yaw is not None:
        di = math.degrees(tap.integ - base_i)
        dn = tap.node_yaw - base_n
        print('\n=== 结果 ===')
        print('  ∫gyro_z 变化 = %+.1f°   节点 yaw 变化 = %+.1f°   差 = %+.1f°'
              % (di, dn, dn - di))
        if abs(di) < 20.0:
            print('  → 转得不够（|∫gyro| < 20°），再转大一点重测')
        elif abs(dn - di) <= 5.0:
            print('  ✔ 通过：节点航向跟着陀螺走（修复生效）')
        elif abs(dn) < 5.0:
            print('  ✘ 不通过：节点 yaw 没动 —— 修复没生效（检查是否装到了旧包）')
        else:
            print('  ! 有偏差：看符号是否相反 / 是否 ZARU 把零偏估歪了')
    tap.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
