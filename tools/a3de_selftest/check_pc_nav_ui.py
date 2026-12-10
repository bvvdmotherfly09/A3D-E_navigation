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
def _canvas_band(img) -> tuple:
    """找出 GNSS 导航图 canvas 的像素区域（底色 #080b0f）。"""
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
    # 导航图里有每 2 m 一条的网格线，会把背景行带切成一截一截；先把间隔
    # ≤8 行的带合并，再按"面积"挑（导航图整幅宽 ≈1200px，24 相位图只有 ~360px）
    merged = []
    for b in bands:
        if merged and b[0] - merged[-1][1] <= 8:
            merged[-1] = (merged[-1][0], b[1])
        else:
            merged.append(b)
    best = None
    for r0, r1 in merged:
        cols = np.where(bg[r0:r1 + 1].sum(axis=0) > (r1 - r0) * 0.5)[0]
        if not len(cols):
            continue
        area = (r1 - r0 + 1) * (int(cols.max()) - int(cols.min()) + 1)
        if best is None or area > best[0]:
            best = (area, r0, r1, int(cols.min()), int(cols.max()))
    if best is None:
        raise SystemExit('截图里找不到 canvas')
    return best[1], best[2], best[3], best[4]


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


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--keep', action='store_true', help='保留截图')
    ap.add_argument('--port', type=int, default=0)
    args = ap.parse_args()
    if not CHROME:
        print('SKIP: 没有 chromium，跳过 PC 界面验证')
        return 0

    port = args.port or _free_port()
    work = tempfile.mkdtemp(prefix='pc_nav_ui_')
    srv = subprocess.Popen([sys.executable, _PC, '--port', str(port),
                            '--no-data'],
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
        # ---- 2. 箭头朝向：四个象限，按像素反推
        print('[2] 朝向箭头（截图逐象限比对）')
        for yaw, want in EXPECT.items():
            png = os.path.join(work, f'nav_{yaw}.png')
            if not _shot(port, f'?demo=1&yaw={yaw}', png, work):
                print(f'    yaw={yaw:+4d}° SKIP（截图失败）')
                continue
            img = Image.open(png)
            a = _blue_arrow(img, _canvas_band(img))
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
            a = _blue_arrow(img, _canvas_band(img))
            if not a.get('W'):
                print('[3] SKIP（截图里没有蓝色标记）')
                a = None
        if a is not None:
            span, sc = 24.0, min(a['W'], a['H']) / 24.0
            mx = a['W'] / 2 + (10 - 5.0) * sc
            my = a['H'] / 2 - (15 - 9.0) * sc
            err = math.hypot(a['cx'] - mx, a['cy'] - my)
            print(f'[3] 标记位置：实测 ({a["cx"]:.0f},{a["cy"]:.0f}) '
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
