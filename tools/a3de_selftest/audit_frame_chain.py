#!/usr/bin/env python3
"""坐标系联调审计：GNSS(ENU) ↔ 里程计/IMU ↔ 目标，一次把符号和约定全对一遍。

背景（三套坐标系，任何一个符号反了都能悄悄跑歪）：

```
 车体 base_link          里程计 odom                  GNSS ENU
 +x 前 +y 左 +yaw 逆时针   a3d_odom：yaw 从 0 起算，  x=东 y=北
                          x 轴 = **开机时的车头**     （GNSS 定原点 + EKF 定帧旋转）
```

两条链：

* 位置：车体位移 ``d`` → ``integrate_wheel`` → odom(x,y) → EKF 用 ``psi`` 旋转
  ``R(psi)`` → ENU。所以 **psi 就是 odom→ENU 的帧旋转**。
* 航向：陀螺积分 → odom 的 ``yaw``（相对、从 0 起）→ ``yaw_enu = yaw + psi``。
  这就是 A3D 算方位用的那个角度。

**启动朝向协议**：每次启动机头朝正北 ⇒ odom 的 +x 指向北 ⇒ ``psi = +90°``。
Mid-360 没有磁力计/姿态，这是唯一能把"惯性系"一次性摆正的约定。

本脚本不需要 ROS，纯数值自检（用 `enu_kf` / `odom_math` 里真正在跑的那几个函数）：

    python3 tools/a3de_selftest/audit_frame_chain.py
"""
from __future__ import annotations

import math
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_SRC = os.path.join(_HERE, '..', '..', 'src', 'a3d_nav')
if _SRC not in sys.path:
    sys.path.insert(0, _SRC)
for _k in [k for k in list(sys.modules)
           if k == 'a3d_nav' or k.startswith('a3d_nav.')]:
    del sys.modules[_k]

from a3d_nav.enu_kf import (EnuEkf, EnuEkfParams,  # noqa: E402
                            estimate_frame_psi, rotate_goal_xy, wrap_angle)
from a3d_nav.odom_math import integrate_wheel  # noqa: E402

PROTOCOL_PSI = math.pi / 2.0     # 协议：车头朝正北
FAIL = []


def check(name, ok, detail=''):
    print(f'  {"PASS" if ok else "FAIL"} {name}' + (f'  ({detail})' if detail else ''))
    if not ok:
        FAIL.append(name)


def enu_of(odo_xy, psi):
    """odom(x,y) → ENU（和 SourceV15 的 transform_map_pose 同一个旋转）。"""
    c, s = math.cos(psi), math.sin(psi)
    return (c * odo_xy[0] - s * odo_xy[1], s * odo_xy[0] + c * odo_xy[1])


def drive_north(dist, step=0.1):
    """按协议摆车后直行 dist 米走 **车体 +x**（= 正北）：返回 odom(x,y,yaw)。"""
    x = y = yaw = 0.0
    n = int(round(dist / step))
    for _ in range(n):
        x, y = integrate_wheel(x, y, yaw, step)     # 陀螺没转 → yaw 恒 0
    return x, y, yaw


def main() -> int:
    print('== 1. 车体前进 → odom → ENU（协议 psi=+90°）')
    xo, yo, yaw_odo = drive_north(10.0)
    check('odom 里前进 = +x', abs(xo - 10.0) < 1e-9 and abs(yo) < 1e-9,
          f'odom=({xo:.2f},{yo:.2f})')
    ex, ny = enu_of((xo, yo), PROTOCOL_PSI)
    check('协议下前进 = 正北', abs(ex) < 1e-9 and abs(ny - 10.0) < 1e-9,
          f'ENU=({ex:.2f},{ny:.2f})')
    yaw_enu = wrap_angle(yaw_odo + PROTOCOL_PSI)
    check('协议下航向 = +90°(北)', abs(yaw_enu - PROTOCOL_PSI) < 1e-12,
          f'{math.degrees(yaw_enu):+.1f}°')
    # 不按协议（psi=0）= 把"北"当成"东"，误差正好 90°
    ex0, ny0 = enu_of((xo, yo), 0.0)
    check('不按协议时偏 90°（说明协议不是可选项）',
          abs(ex0 - 10.0) < 1e-9 and abs(ny0) < 1e-9, f'ENU=({ex0:.2f},{ny0:.2f})')

    print('== 2. 直行一段后，GNSS 反解帧旋转（gnss_psi_auto 的核心）')
    # 车体走了 5 m（odom +x），GNSS 看到的是向北 5 m
    est = estimate_frame_psi((5.0, 0.0), (0.0, 5.0))
    check('反解出 psi=+90°', est is not None and
          abs(wrap_angle(est - PROTOCOL_PSI)) < 1e-9,
          f'{math.degrees(est):+.1f}°' if est is not None else 'None')
    # 操作员摆位偏了 4°（车头朝"北偏东 4°"）：车体 +x 在 ENU 里就是 86° 方位，
    # 所以反解出来的 psi 是 86° = 协议值 − 4°（psi 是 odom→ENU 的**帧旋转**，
    # 车头往东偏 ψ 就变小）。
    off = math.radians(4.0)
    d_g = (math.sin(off) * 5.0, math.cos(off) * 5.0)
    est2 = estimate_frame_psi((5.0, 0.0), d_g)
    check('摆位偏 4°(朝东) → 反解 86°（= 协议 − 4°）',
          abs(wrap_angle(est2 - (PROTOCOL_PSI - off))) < 1e-9,
          f'{math.degrees(est2):+.1f}°')

    print('== 3. EKF 在协议下推 ENU（预测 + 增量观测）')
    ekf = EnuEkf(EnuEkfParams(enable_scale=False, gate_chi2=13.8))
    ekf.initialize(0.0, 0.0, PROTOCOL_PSI)
    ekf.reset_anchor_cov(0.6 ** 2)
    for _ in range(100):                      # 车体 +x 走 10 m
        ekf.predict(0.1, 0.0, 0.0, 0.1)
    check('EKF 预测 = 正北 10 m',
          abs(ekf.x[0]) < 0.02 and abs(ekf.x[1] - 10.0) < 0.02,
          f'({ekf.x[0]:+.2f},{ekf.x[1]:+.2f})')
    d2, ok = ekf.update_gnss_delta(0.0, 10.0, 0.30, 0.0, 0.0, 0.0, 10.0)
    check('增量观测自洽（残差≈0 被接受）', ok and d2 < 1e-6, f'd2={d2:.2e}')

    print('== 4. 目标方位（A3D 真正用来转向的量）在帧旋转修正前后不变')
    robot = (0.0, 10.0)                       # 车在 ENU (0,10)，车体 yaw_map=0
    goal = (0.0, 30.0)                        # 目标在正北 20 m
    yaw_map = 0.0

    def bearing(psi, g, pivot):
        yaw_enu = wrap_angle(yaw_map + psi)
        return wrap_angle(math.atan2(g[1] - pivot[1], g[0] - pivot[0]) - yaw_enu)

    b0 = bearing(PROTOCOL_PSI, goal, robot)
    check('协议下目标正前方（方位 0）', abs(b0) < 1e-9, f'{math.degrees(b0):+.2f}°')
    dpsi = math.radians(5.0)                  # 直行标定把 psi 修 +5°
    g_new = rotate_goal_xy(goal[0], goal[1], robot[0], robot[1], dpsi)
    b1 = bearing(PROTOCOL_PSI + dpsi, g_new, robot)
    check('重新配准后方位不变', abs(wrap_angle(b1 - b0)) < 1e-9,
          f'{math.degrees(b1):+.2f}°')
    b_no = bearing(PROTOCOL_PSI + dpsi, goal, robot)     # 不重新配准
    err = math.hypot(g_new[0] - goal[0], g_new[1] - goal[1])
    check(f'不配准则方位偏 {math.degrees(abs(b_no) - abs(b0)):+.1f}°'
          f'（20 m 上 ≈ {20 * math.sin(abs(b_no)):.2f} m）',
          abs(b_no) > math.radians(4.0),
          f'方位 {math.degrees(b_no):+.2f}°，ENU 里挪 {err:.2f} m')

    print('== 5. 转 90° 后（车体 yaw_map=+90°=朝西）方位是否自洽')
    yaw_map = math.pi / 2.0
    goal_west = (-30.0, 10.0)                 # 正西 30 m
    b2 = bearing(PROTOCOL_PSI, goal_west, robot)
    check('车头朝西、目标在正西 → 方位 0', abs(b2) < 1e-9, f'{math.degrees(b2):+.2f}°')

    print()
    if FAIL:
        print(f'{len(FAIL)} 项不通过：' + '，'.join(FAIL))
        return 1
    print('坐标链自洽：车体(+x 前) → odom(yaw 从 0) → ENU(+90° 协议) → 目标方位')
    return 0


if __name__ == '__main__':
    sys.exit(main())
