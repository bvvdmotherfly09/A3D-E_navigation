#!/usr/bin/env python3
"""下位机串口探针：握手 / 编码器符号 / 轮速尺度 / 陀螺方向。

先在"只读"模式确认链路，再（架空台上）做小幅运动确认符号与标度。

  python3 probe_lower_serial.py --port /dev/ttyACM0            # 只读：? 和 T，不动
  python3 probe_lower_serial.py --port /dev/ttyACM0 --motion    # 再加 V 小幅正/反/差速

固件格式（origin/Slave_Computer:Hiwonder/System/app.c）::

    STATUS state=%u yaw=%.1f ready=%u yawv=%u age=%ld dirv=%u
    TELEM  l=%+.3f r=%+.3f sl=%+.3f sr=%+.3f lp=%d rp=%d

``l/r``  = 实测履带 rps（左电机取过负号）
``sl/sr``= PID 设定值 rps
``lp/rp``= 编码器原始计数（左**未**取负号）

结论口径：
* 前进时 ``l``、``r`` 应为**正**；``lp`` 应**减小**、``rp`` 应**增大**（左电机镜像安装）
* 编码器 rps 积分与脉冲积分应互相印证（比值 ≈1）
* 差速右转（V,+,−）时 ``IMU angular_velocity.z`` 应为**负**（顺时针）
"""
from __future__ import annotations

import argparse
import math
import queue
import threading
import time

WHEEL_R = 0.025          # [m] 轮半径
GAUGE = 0.150            # [m] 履带中心距
COUNTS_REV = 1980.0      # JGB37 计数/圈（docs/LOWER_INTEGRATION.md）


class Link:
    def __init__(self, port: str, baud: int = 115200) -> None:
        import serial

        self.ser = serial.Serial(port, baud, timeout=0.05)
        self.ser.reset_input_buffer()
        self.lines: queue.Queue = queue.Queue()
        self.stop = threading.Event()
        self.t = threading.Thread(target=self._reader, daemon=True)
        self.t.start()

    def _reader(self) -> None:
        while not self.stop.is_set():
            try:
                raw = self.ser.readline()
            except Exception:  # noqa: BLE001
                break
            if raw:
                self.lines.put(raw.decode(errors='ignore').strip())

    def send(self, line: str) -> None:
        self.ser.write((line + '\n').encode('ascii'))
        self.ser.flush()

    def drain(self) -> list:
        out = []
        while True:
            try:
                out.append(self.lines.get_nowait())
            except queue.Empty:
                return out

    def close(self) -> None:
        self.stop.set()
        self.t.join(timeout=0.5)
        try:
            self.ser.close()
        except Exception:  # noqa: BLE001
            pass


def parse_telem(line: str) -> dict:
    out = {}
    for tok in line.split():
        if '=' not in tok:
            continue
        k, _, v = tok.partition('=')
        try:
            out[k.lower()] = float(v)
        except ValueError:
            continue
    return out


def collect(link: Link, secs: float, v_line: str | None,
            poll_hz: float = 10.0, stream_hz: float = 0.0) -> list:
    """跑 ``secs`` 秒；``v_line`` 非空时先下发一次，再按 ``stream_hz`` 重复。

    ``stream_hz=0``（默认）= 只发一次 V 然后只轮询 T。**这是正确的用法**：
    固件把 ``V`` 锁存 60 s（``HOST_MOTION_DIRECT`` + ``HOST_LINEAR_TIMEOUT_MS``），
    而 ``s_host_pending`` 只有一个槽 —— V 和 T 落在同一个 10 ms 窗口里时
    只有后到的那条会被执行，高频 V 会把 T 挤掉。
    """
    samples = []
    t0 = time.monotonic()
    next_poll = t0
    next_stream = t0
    if v_line:
        link.send(v_line)
        # 关键：给固件一个 10 ms 周期去 apply 这条 V，再开始发 T。
        # 否则 V 和紧随其后的 T 落在同一个窗口里，单槽会把 V 覆盖掉。
        time.sleep(0.05)
        next_poll = time.monotonic() + 0.05
        next_stream = t0 if stream_hz > 0 else float('inf')
    while time.monotonic() - t0 < secs:
        now = time.monotonic()
        if v_line and stream_hz > 0 and now >= next_stream:
            link.send(v_line)
            next_stream = now + 1.0 / max(1.0, stream_hz)
        if now >= next_poll:
            link.send('T')
            next_poll = now + 1.0 / max(1.0, poll_hz)
        for line in link.drain():
            up = line.upper()
            if up.startswith('TELEM'):
                f = parse_telem(line)
                if 'l' in f and 'r' in f:
                    samples.append((time.monotonic() - t0, f))
    return samples


def summarize(name: str, samples: list) -> dict:
    if len(samples) < 2:
        print(f'  {name}: 样本不足（{len(samples)}）')
        return {}
    d_rps = 0.0
    d_pulse = 0.0
    d_yaw = 0.0
    prev = None
    for t, f in samples:
        if prev is not None:
            dt = t - prev[0]
            if 0 < dt < 0.5:
                v = 0.5 * (f['l'] + f['r']) * 2 * math.pi * WHEEL_R
                w = (f['r'] - f['l']) * 2 * math.pi * WHEEL_R / GAUGE
                d_rps += v * dt
                d_yaw += w * dt
                if 'lp' in f and 'rp' in f and 'lp' in prev[1]:
                    dl = -(f['lp'] - prev[1]['lp'])     # 左电机镜像
                    dr = f['rp'] - prev[1]['rp']
                    k = 2 * math.pi * WHEEL_R / COUNTS_REV
                    d_pulse += 0.5 * (dl + dr) * k
        prev = (t, f)
    l = sum(f['l'] for _, f in samples) / len(samples)
    r = sum(f['r'] for _, f in samples) / len(samples)
    sl = sum(f.get('sl', 0.0) for _, f in samples) / len(samples)
    sr = sum(f.get('sr', 0.0) for _, f in samples) / len(samples)
    lp0, rp0 = samples[0][1].get('lp'), samples[0][1].get('rp')
    lp1, rp1 = samples[-1][1].get('lp'), samples[-1][1].get('rp')
    dur = samples[-1][0] - samples[0][0]
    print(f'  {name}: n={len(samples)} dur={dur:.2f}s')
    print(f'    measured l={l:+.3f} r={r:+.3f} | setpoint sl={sl:+.3f} sr={sr:+.3f}')
    print(f'    dist(rps)={d_rps:+.4f} m  dist(pulse)={d_pulse:+.4f} m  '
          f'dyaw(rps)={math.degrees(d_yaw):+.2f} deg')
    if lp0 is not None and lp1 is not None:
        print(f'    pulse: dlp={lp1 - lp0:+.0f} drp={rp1 - rp0:+.0f}')
    return {'dist_rps': d_rps, 'dist_pulse': d_pulse,
            'dyaw_deg': math.degrees(d_yaw), 'l': l, 'r': r,
            'sl': sl, 'sr': sr,
            'dlp': (lp1 - lp0) if lp0 is not None else None,
            'drp': (rp1 - rp0) if rp0 is not None else None}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--motion', action='store_true')
    ap.add_argument('--rps', type=float, default=0.5)
    args = ap.parse_args()

    link = Link(args.port)
    try:
        print(f'== 握手 {args.port} ==')
        for _ in range(2):
            link.send('?')
            time.sleep(0.5)
        time.sleep(0.5)
        seen = [ln for ln in link.drain() if ln]
        for ln in seen[:4]:
            print('   <-', ln)
        if not any(ln.upper().startswith(('STATUS', 'READY')) for ln in seen):
            print('   ✘ 没有 STATUS/READY：固件没在跑，或串口不对')
            return 2

        print('== 只读 TELEM（不动）==')
        idle = collect(link, 3.0, None)
        i = summarize('idle', idle)
        if i and (abs(i['l']) > 0.05 or abs(i['r']) > 0.05):
            print('   ! 静止时履带仍有 rps：车可能没停稳或 PID 在爬')
        if i and math.hypot(i['dist_rps'], 0.0) < 1e-9:
            pass
        print(f'   rps→距离/秒 ≈ {i.get("dist_rps", 0.0) / 2.0:+.4f} m/s（静止应为 0）')

        if not args.motion:
            print('（只读模式结束；加 --motion 才动车）')
            return 0

        r = args.rps
        try:
            print(f'== 前进 V,{r:.2f},{r:.2f} 3 s ==')
            fwd = summarize('forward', collect(link, 3.0, f'V,{r:.2f},{r:.2f}'))
            link.send('S'); time.sleep(1.5); link.drain()

            print(f'== 后退 V,{-r:.2f},{-r:.2f} 2 s ==')
            back = summarize('backward', collect(link, 2.0, f'V,{-r:.2f},{-r:.2f}'))
            link.send('S'); time.sleep(1.5); link.drain()

            print(f'== 差速右转 V,{r:.2f},{-r:.2f} 2 s ==')
            turn = summarize('turn_right',
                             collect(link, 2.0, f'V,{r:.2f},{-r:.2f}'))
        finally:
            link.send('S')
            time.sleep(0.3)
            link.send('S')

        print('== 判据 ==')
        ok = True
        if fwd:
            cond = fwd['l'] > 0.1 and fwd['r'] > 0.1
            print(f'   {"✔" if cond else "✘"} 前进时 l,r 为正 '
                  f'({fwd["l"]:+.3f},{fwd["r"]:+.3f})')
            ok &= cond
            cond = fwd['dist_rps'] > 0.2
            print(f'   {"✔" if cond else "✘"} 前进距离(rps 积分) 为正且量级合理 '
                  f'({fwd["dist_rps"]:+.3f} m)')
            ok &= cond
            if fwd['dist_pulse']:
                ratio = fwd['dist_pulse'] / fwd['dist_rps'] if fwd['dist_rps'] else 0
                cond = 0.7 < ratio < 1.4
                print(f'   {"✔" if cond else "✘"} 脉冲积分 / rps 积分 = {ratio:.3f}'
                      f'（应 ≈1，偏差大说明 COUNTS_REV 不对）')
                ok &= cond
            if fwd['dlp'] is not None:
                cond = fwd['dlp'] < 0 and fwd['drp'] > 0
                print(f'   {"✔" if cond else "✘"} 前进时脉冲 dlp={fwd["dlp"]:+.0f} '
                      f'drp={fwd["drp"]:+.0f}（应 dlp<0、drp>0 → left_pulse_sign=-1）')
                ok &= cond
        if back:
            cond = back['dist_rps'] < -0.1
            print(f'   {"✔" if cond else "✘"} 后退距离为负 ({back["dist_rps"]:+.3f} m)')
            ok &= cond
        if turn:
            cond = abs(turn['dyaw_deg']) > 5.0
            print(f'   {"✔" if cond else "✘"} 差速右转产生 dyaw={turn["dyaw_deg"]:+.2f} deg'
                  f'（符号应为负=顺时针，看陀螺是否同号）')
            ok &= cond
            cond = abs(turn['dist_rps']) < 0.3 * max(1e-9, abs(fwd['dist_rps']))
            print(f'   {"✔" if cond else "✘"} 原地转向的平移分量很小 '
                  f'({turn["dist_rps"]:+.3f} m)')
            ok &= cond
        print('RESULT:', 'PASS' if ok else 'CHECK')
        return 0 if ok else 1
    finally:
        try:
            link.send('S')
        except Exception:  # noqa: BLE001
            pass
        link.close()


if __name__ == '__main__':
    raise SystemExit(main())
