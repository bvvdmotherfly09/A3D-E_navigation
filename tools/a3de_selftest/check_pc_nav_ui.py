#!/usr/bin/env python3
"""无人值守验证 PC 端「GNSS 导航图」的两件事：**朝向箭头**和**点选目标**。

看不到图的场合（比如说 agent 在跑）怎么验：

1. 页面自带 `?selftest=1`：跑 30+ 条几何/朝向断言，结果写进 `<title>` 和
   `<pre id="st">`，headless 抓 DOM 就能判 PASS/FAIL；
2. `?demo=1&yaw=<度>`：注入一段假轨迹 + 假朝向，画出真实的一张图，
   截图后**按像素**检查箭头：包围盒的长宽（箭头是 17×17 的三角形，所以
   "尖"那一侧只有 1–2 个像素、底边那侧有 16 个）→ 反推箭头指向，
   和给定 yaw 逐象限比对；顺带核对标记位置与几何公式的预测值（≤3 px）。

用法::

    python3 tools/a3de_selftest/check_pc_nav_ui.py          # 全跑，约 20 s
    python3 tools/a3de_selftest/check_pc_nav_ui.py --keep   # 留下截图看

依赖：chromium-browser（headless）、numpy、Pillow。缺任何一个就 SKIP。
"""
from __future__ import annotations

import argparse
import os
import math
import shutil
import subprocess
import sys
import tempfile
import time
import urllib.request

import numpy as np
from PIL import Image

_HERE = os.path.dirname(os.path.abspath(__file__))
_PC = os.path.abspath(os.path.join(_HERE, '..', '..', 'pc', 'a3d_pc_win.py'))
CHROME = shutil.which('chromium-browser') or shutil.which('chromium') \
    or shutil.which('google-chrome')


def _free_port() -> int:
    import socket
    s = socket.socket()
    s.bind(('127.0.0.1', 0))
    p = s.getsockname()[1]
    s.close()
    return p


def _chrome(args, timeout=90):
    """每次都用**全新的 profile**：同一个 --user-data-dir 复用第二次时，
    headless 的 --screenshot 会拍到一张没有画布内容的图（蓝标记 0 像素），
    而 --dump-dom 却正常 —— 踩过一次，干脆每次新建再删。"""
    prof = tempfile.mkdtemp(prefix='cr_')
    try:
        return subprocess.run([CHROME, '--headless=new', '--no-sandbox',
                               '--disable-gpu', '--disable-dev-shm-usage',
                               '--window-size=1280,1400',
                               '--user-data-dir=' + prof] + args,
                              capture_output=True, text=True, timeout=timeout)
    finally:
        shutil.rmtree(prof, ignore_errors=True)


def _dom(port, query, workdir):
    r = _chrome(['--virtual-time-budget=6000', '--dump-dom',
                 f'http://127.0.0.1:{port}/{query}'])
    return r.stdout


def _shot(port, query, path, workdir):
    _chrome(['--virtual-time-budget=4000', '--screenshot=' + path,
             f'http://127.0.0.1:{port}/{query}'])
    return os.path.exists(path)


# ---------------------------------------------------------------- 判定工具
def _canvas_bands(img) -> list:
    """把所有 canvas 的像素区域找出来，按面积从大到小排。

    导航图和 2.5D 俯视图是**并排**的（同一行），所以只按"行带"分不开；
    这里先合并行带，再把列切成连续段（两幅图之间是网页底色，能切开）。
    """
    a = np.asarray(img.convert('RGB')).astype(int)
    bg = (np.abs(a - np.array([8, 11, 15])).max(axis=2) <= 4)
    rows = bg.sum(axis=1)
    bands, i = [], 0
    while i < len(rows):
        if rows[i] > 200:
            j = i
            while j < len(rows) and rows[j] > 200:
                j += 1
            bands.append((i, j - 1))
            i = j
        else:
            i += 1
    merged = []
    for b in bands:                        # 网格线会把行带切碎，先接回去
        if merged and b[0] - merged[-1][1] <= 8:
            merged[-1] = (merged[-1][0], b[1])
        else:
            merged.append(b)
    out = []
    for r0, r1 in merged:
        colmask = bg[r0:r1 + 1].sum(axis=0) > (r1 - r0) * 0.5
        idx = np.where(colmask)[0]
        if not len(idx):
            continue
        runs, start = [], idx[0]
        for k in range(1, len(idx)):
            if idx[k] - idx[k - 1] > 3:    # 断开了 = 另一幅图
                runs.append((start, idx[k - 1]))
                start = idx[k]
        runs.append((start, idx[-1]))
        for c0, c1 in runs:
            area = (r1 - r0 + 1) * (int(c1) - int(c0) + 1)
            if area > 20000:               # 太小的忽略
                out.append((r0, r1, int(c0), int(c1), area))
    out.sort(key=lambda b: -b[4])
    if not out:
        raise SystemExit('截图里找不到 canvas')
    return out


def _rects(dom: str) -> dict:
    """读页面自报的画布矩形（?dbg=1 写的 <pre id="rects">）。"""
    import json
    import re
    m = re.search(r'<pre id="rects">(.*?)</pre>', dom, re.S)
    if not m:
        return {}
    try:
        return json.loads(m.group(1))
    except ValueError:
        return {}


def _box_of(rect: list) -> tuple:
    """页面 CSS 矩形 + 位图/CSS 比例 → 截图里的像素框 (r0,r1,c0,c1)。"""
    left, top, w, h, cw, ch = rect        # cw/ch = 位图尺寸（dpr=1 时与 CSS 相同）
    return (int(round(top)), int(round(top + h)) - 1,
            int(round(left)), int(round(left + w)) - 1)


def _canvas_band(img) -> tuple:
    """兜底：页面没自报矩形时，按底色找最大的一块 canvas。"""
    b = _canvas_bands(img)
    if not b:
        raise SystemExit('截图里找不到 canvas')
    r0, r1, c0, c1, _ = b[0]
    return r0, r1, c0, c1


def _colorful(img, box, tol=40) -> dict:
    """一块 canvas 里"有颜色的像素"有多少、左右两半的平均色（查色标用）。"""
    r0, r1, c0, c1 = box[:4]
    a = np.asarray(img.convert('RGB')).astype(int)[r0:r1 + 1, c0:c1 + 1]
    mx = a.max(axis=2)
    mn = a.min(axis=2)
    col = (mx - mn) > 40                     # 饱和 = 有颜色（灰/黑不算）
    ys, xs = np.where(col)
    half = a.shape[1] // 2
    left = a[:, :half][(mx - mn)[:, :half] > 40]
    right = a[:, half:][(mx - mn)[:, half:] > 40]
    return {
        'n': int(col.sum()),
        'w': int(a.shape[1]), 'h': int(a.shape[0]),
        'left_r': float(left[:, 0].mean()) if len(left) else 0.0,
        'right_r': float(right[:, 0].mean()) if len(right) else 0.0,
        'bbox': (int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max()))
        if len(xs) else None,
    }


def _blue_arrow(img, box) -> dict:
    r0, r1, c0, c1 = box
    a = np.asarray(img.convert('RGB')).astype(int)
    sub = a[r0:r1 + 1, c0:c1 + 1]
    m = (np.abs(sub - np.array([0x58, 0xa6, 0xfb])).max(axis=2) <= 40)
    ys, xs = np.where(m)
    if not len(xs):
        return {'n': 0}
    return {
        'n': int(m.sum()), 'w': int(xs.max() - xs.min() + 1),
        'h': int(ys.max() - ys.min() + 1),
        'cx': float(xs.mean()), 'cy': float(ys.mean()),
        # 四条边上各有几个像素：箭头"尖"那侧只有 1–2 个，底边那侧十几个
        'up': int(m[ys.min()].sum()), 'down': int(m[ys.max()].sum()),
        'left': int(m[:, xs.min()].sum()), 'right': int(m[:, xs.max()].sum()),
        'W': sub.shape[1], 'H': sub.shape[0],
    }


def _heading_from_pixels(a: dict) -> str | None:
    """由"哪条边最窄"反推箭头指向（南北 / 东西分开判，避免长边干扰）。"""
    if not a.get('n'):
        return None
    if a['h'] >= a['w']:                       # 竖直的箭头
        return 'up' if a['up'] < a['down'] else 'down'
    return 'right' if a['right'] < a['left'] else 'left'


EXPECT = {90: 'up', 0: 'right', -90: 'down', 180: 'left'}


def _feed_localmap(data_port: int) -> int:
    """往 PC 的数据口灌一帧"世界系点云"（模拟板端 /a3d/local_map）。

    协议：HEADER '<BI' = (kind, length)，kind=2 是点云，payload = float32 xyz。
    造一个 20 m 见方的院子：四周 1.5 m 高的墙 + 中间一个 0.6 m 的台阶。
    """
    import socket
    import struct
    rng = np.random.RandomState(0)
    g = np.arange(-10.0, 10.01, 0.15)
    gx, gy = np.meshgrid(g, g)
    ground = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1)
    wall = []
    for x, y in zip(g.repeat(len(g)), np.tile(g, len(g))):
        if max(abs(x), abs(y)) > 9.6:                    # 墙
            wall.append([x, y, 1.5])
    step = np.stack([rng.uniform(1, 6, 800), rng.uniform(-4, 1, 800),
                     np.full(800, 0.6)], axis=1)
    pts = np.concatenate([ground, np.array(wall), step]).astype('<f4')
    s = socket.create_connection(('127.0.0.1', data_port), timeout=5)
    try:
        s.sendall(struct.Struct('<BI').pack(2, pts.nbytes) + pts.tobytes())
        time.sleep(0.3)
    finally:
        s.close()
    return int(pts.shape[0])


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--keep', action='store_true', help='保留截图')
    ap.add_argument('--port', type=int, default=0)
    ap.add_argument('--no-feed', action='store_true',
                    help='不灌假点云（默认灌一帧，用来验证 2.5D 俯视图真的画出来了）')
    args = ap.parse_args()
    if not CHROME:
        print('SKIP: 没有 chromium，跳过 PC 界面验证')
        return 0

    port = args.port or _free_port()
    dport = port + 1
    work = tempfile.mkdtemp(prefix='pc_nav_ui_')
    srv = subprocess.Popen([sys.executable, _PC, '--port', str(port),
                            '--data-port', str(dport)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    bad = 0
    try:
        for _ in range(50):
            try:
                urllib.request.urlopen(f'http://127.0.0.1:{port}/', timeout=1)
                break
            except Exception:                  # noqa: BLE001
                time.sleep(0.2)
        # ---- 1. 页面自测（几何 / 朝向约定 / 点选换算 / 清图行为）
        dom = _dom(port, '?selftest=1', work)
        ok = '<title>SELFTEST-OK</title>' in dom
        rows = [ln for ln in dom.splitlines() if ln.startswith(('PASS ', 'FAIL '))]
        print(f'[1] 页面自测 {len(rows)} 条 → {"PASS" if ok else "FAIL"}')
        for ln in rows:
            if ln.startswith('FAIL'):
                print('    ' + ln)
        bad += 0 if ok else 1
        # ---- 2. 2.5D 俯视图：灌一帧世界系点云，看页面有没有真的画出来
        if not args.no_feed:
            try:
                n_pts = _feed_localmap(dport)
                dom2 = _dom(port, '', work)
                ok2 = '121×121' in dom2 and '格 ·' in dom2
                print(f'[2] 2.5D 俯视图：灌 {n_pts} 点 → '
                      f'{"PASS" if ok2 else "FAIL"}'
                      f'{"（页面没画出来，m 见 #lminfo）" if not ok2 else ""}')
                if ok2:
                    import re
                    m = re.search(r'id="lminfo">([^<]*)', dom2)
                    print('    ' + (m.group(1) if m else ''))
                bad += 0 if ok2 else 1
            except OSError as exc:
                print(f'[2] 2.5D 俯视图：SKIP（灌点云失败 {exc}）')

        # 画布的精确位置由页面自报（?dbg=1），比在截图里按底色猜靠谱
        domd = _dom(port, '?demo=1&dbg=1&yaw=90', work)
        R = _rects(domd)
        BOX = {}
        if R.get('gn') and R.get('lm'):
            BOX['gn'] = _box_of(R['gn'])
            BOX['lm'] = _box_of(R['lm'])
            print(f'[2b] 画布矩形：导航图 {BOX["gn"][3]-BOX["gn"][2]+1}×'
                  f'{BOX["gn"][1]-BOX["gn"][0]+1} px，俯视图 '
                  f'{BOX["lm"][3]-BOX["lm"][2]+1}×{BOX["lm"][1]-BOX["lm"][0]+1} px')

        # ---- 3. 俯视图那块 canvas 里真的有东西（不是一片黑）
        try:
            png = os.path.join(work, 'lm.png')
            if _shot(port, '?demo=1&yaw=90', png, work):
                img = Image.open(png)
                box = BOX.get('lm')
                if box is None:
                    b = _canvas_bands(img)
                    box = b[1][:4] if len(b) > 1 else None
                lm = _colorful(img, box) if box else {'n': 0}
                ok3 = lm['n'] > 2000
                print(f'[3] 俯视画面：{lm["n"]} 个彩色像素 / '
                      f'{lm.get("w", 0)}×{lm.get("h", 0)} → '
                      f'{"PASS" if ok3 else "FAIL"}')
                bad += 0 if ok3 else 1
        except Exception as exc:                       # noqa: BLE001
            print(f'[3] 俯视画面：SKIP（{exc}）')

        # ---- 4. 箭头朝向：四个象限，按像素反推
        print('[4] 朝向箭头（截图逐象限比对）')
        for yaw, want in EXPECT.items():
            png = os.path.join(work, f'nav_{yaw}.png')
            if not _shot(port, f'?demo=1&yaw={yaw}', png, work):
                print(f'    yaw={yaw:+4d}° SKIP（截图失败）')
                continue
            img = Image.open(png)
            a = _blue_arrow(img, BOX.get('gn') or _canvas_band(img))
            got = _heading_from_pixels(a)
            good = got == want
            bad += 0 if good else 1
            print(f'    yaw={yaw:+4d}° 期望指 {want:5s} → 实测 {str(got):5s} '
                  f'{"✔" if good else "✘"}  蓝 {a.get("n", 0):3d}px '
                  f'bbox {a.get("w", 0)}x{a.get("h", 0)} '
                  f'边像素 up/down/left/right={a.get("up")}/{a.get("down")}/'
                  f'{a.get("left")}/{a.get("right")}')
        # ---- 3. 标记位置与几何公式一致（2 号截图里机器人应在 L 形轨迹拐角东侧）
        p90 = os.path.join(work, 'nav_90.png')
        a = None
        if os.path.exists(p90):
            img = Image.open(p90)
            a = _blue_arrow(img, BOX.get('gn') or _canvas_band(img))
            if not a.get('W'):
                print('[5] SKIP（截图里没有蓝色标记）')
                a = None
        if a is not None:
            sc = min(a['W'], a['H']) / 24.0        # span=24 m（含目标点）
            mx = a['W'] / 2 + (10 - 5.0) * sc
            my = a['H'] / 2 - (15 - 9.0) * sc
            err = math.hypot(a['cx'] - mx, a['cy'] - my)
            print(f'[5] 标记位置：实测 ({a["cx"]:.0f},{a["cy"]:.0f}) '
                  f'预测 ({mx:.0f},{my:.0f}) 偏差 {err:.1f} px')
            bad += 0 if err < 4.0 else 1
    finally:
        srv.terminate()
        try:
            srv.wait(timeout=5)
        except subprocess.TimeoutExpired:
            srv.kill()
        if args.keep:
            print(f'截图在 {work}')
        else:
            shutil.rmtree(work, ignore_errors=True)
    print('结果：' + ('全部通过' if not bad else f'{bad} 项失败'))
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main())
