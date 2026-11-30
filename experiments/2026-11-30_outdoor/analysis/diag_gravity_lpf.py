#!/usr/bin/env python3
"""量化 M2（重力低通）的效果：acc 倾角抖动 -> 地图高程误差。

背景：真实 ssmap 的逐格高程噪声随距离**线性**增长（见 diag_map_span_by_range.py），
换算成角度 ≈ 2.4–3.3°，与 `/livox/imu` 加速度计的倾角抖动一致
（pitch 1 s 窗 std 2.64°、roll 3.43°）。所以地图"糊开"的主因是
**每帧用瞬时加速度计做水平化**，而不是融合策略。

用法: python3 diag_gravity_lpf.py <bag_0.db3>
"""
import math
import sqlite3
import sys

import numpy as np
import rclpy.serialization as ser
from sensor_msgs.msg import Imu


def load(path):
    con = sqlite3.connect(f'file:{path}?mode=ro', uri=True)
    names = {t: n for t, n in con.execute('select id,name from topics')}
    tid = [k for k, n in names.items() if n == '/livox/imu'][0]
    rows = con.execute(f'select timestamp,data from messages where topic_id={tid} '
                       f'order by timestamp').fetchall()
    con.close()
    t, a = [], []
    for ts, d in rows:
        m = ser.deserialize_message(bytes(d), Imu)
        t.append(ts / 1e9)
        a.append([m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z])
    return np.array(t), np.array(a)


def tilt(a):
    """与 a3d_node._gravity_up 的加速度计分支一致：acc/|acc|，z 朝上。"""
    a = a.copy()
    a[a[:, 2] < 0] *= -1
    n = np.linalg.norm(a, axis=1)
    ok = n > 1e-3
    a = a[ok] / n[ok][:, None]
    return np.degrees(np.arctan2(-a[:, 1], a[:, 2])), np.degrees(np.arctan2(-a[:, 0], a[:, 2]))


def lowpass(a, tau, fs):
    if tau <= 0:
        return a
    alpha = (1.0 / fs) / (tau + 1.0 / fs)
    out = np.empty_like(a)
    f = a[0].copy()
    for i in range(len(a)):
        f = (1 - alpha) * f + alpha * a[i]
        out[i] = f
    return out


def win_std(x, fs, w_sec=1.0):
    w = int(w_sec * fs)
    return np.array([np.std(x[i:i + w]) for i in range(0, max(1, len(x) - w), max(1, w // 2))])


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    t, a = load(sys.argv[1])
    fs = 1.0 / np.median(np.diff(t))
    print(f'IMU: {len(t)} 样本 / {t[-1]-t[0]:.1f}s ≈ {fs:.0f} Hz\n')
    print(f'{"重力低通 τ":>14} {"pitch σ":>9} {"roll σ":>8} {"合成 σ":>8} '
          f'{"@2m":>7} {"@3m":>7} {"@5m":>7} {"@3m 相对现状":>12}')
    ref = None
    for tau in (0.0, 0.3, 0.5, 1.0, 2.0, 3.0, 5.0):
        p, r = tilt(lowpass(a, tau, fs))
        sp, sr = np.median(win_std(p, fs)), np.median(win_std(r, fs))
        sig = math.degrees(math.hypot(math.radians(sp), math.radians(sr)))
        if ref is None:
            ref = math.radians(sig) * 3.0
        lab = '不使用（现状）' if tau == 0 else f'{tau:.1f} s'
        print(f'{lab:>14} {sp:8.2f}° {sr:7.2f}° {sig:7.2f}° '
              f'{math.radians(sig)*2:7.3f} {math.radians(sig)*3:7.3f} '
              f'{math.radians(sig)*5:7.3f} {ref/max(math.radians(sig)*3, 1e-9):11.1f}×')
    print('\n@r = 该 σ 在 r 米处造成的单帧高程误差 r·σ [m]；'
          '\nmax_cell_height_range = 0.45 m，超过就把整个 cell 判成"立面"。')
    return 0


if __name__ == '__main__':
    sys.exit(main())
