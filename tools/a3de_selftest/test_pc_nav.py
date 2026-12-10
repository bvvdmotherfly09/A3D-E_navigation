#!/usr/bin/env python3
"""PC 端「GNSS 导航图」的两条关键链路测试（不需要 ROS、不需要浏览器）。

1. **米制原点**：板端 ENU 原点在节点启动后的第一个 fix 处定死，PC 的 `/goto`
   把经纬度换成米时用的必须是同一个原点。它原先取自 `PANEL["trail"][0]`，而
   「清空导航图」会清 trail —— 清一次之后所有目标的米制坐标就整体平移了。
   现在单独存 `PANEL["origin"]`，清图时不动它，**只有清图 = 复位重启**（板端
   会重定 ENU 原点）才把它置空，由下一个 fix 重新取。

2. **点哪打哪**：画图用的 `toXY`（JS）和 `goto_gps`（Python）必须是同一套换算，
   否则点击位置和实际下发的位置会差一个东西向/北向的拉伸（cos(lat) 那一步）。
   这里用 JS 侧的公式复算，和 Python 侧逐项比对。

    python3 -m pytest tools/a3de_selftest/test_pc_nav.py -q
    （或 python3 tools/a3de_selftest/test_pc_nav.py 直接跑）
"""
from __future__ import annotations

import importlib.util
import io
import json
import math
import os
import sys
import urllib.request

_HERE = os.path.dirname(os.path.abspath(__file__))
_PC = os.path.join(_HERE, '..', '..', 'pc', 'a3d_pc_win.py')


def _load_pc():
    spec = importlib.util.spec_from_file_location('a3d_pc_win_mod', _PC)
    mod = importlib.util.module_from_spec(spec)
    sys.modules['a3d_pc_win_mod'] = mod
    spec.loader.exec_module(mod)          # 模块级只有常量/函数，main() 有 __main__ 保护
    mod.BOARD_FIXED = '127.0.0.1'
    return mod


class _FakeResp(io.BytesIO):
    def __enter__(self):
        return self

    def __exit__(self, *a):
        return False


def test_origin_is_the_first_fix_and_survives_trail_clear():
    m = _load_pc()
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = None

    m.update_panel({'gnss_fix': [34.0000000, 108.0000000]})
    with m.LOCK:
        assert m.PANEL['origin'] == [34.0, 108.0]
        assert len(m.PANEL['trail']) == 1

    # 车动了：原点不能跟着动
    m.update_panel({'gnss_fix': [34.0001000, 108.0002000]})
    with m.LOCK:
        assert m.PANEL['origin'] == [34.0, 108.0]
        assert len(m.PANEL['trail']) == 2

    # 「清空导航图」：轨迹清掉，但原点保留（否则 /goto 的米制坐标整体平移）
    with m.LOCK:
        m.PANEL['trail'].clear()
    m.update_panel({'gnss_fix': [34.0003000, 108.0004000]})
    with m.LOCK:
        assert m.PANEL['trail'] == [[34.0003000, 108.0004000]]
        assert m.PANEL['origin'] == [34.0, 108.0], '清导航图不该改米制原点'

    # 「清空地图」= 复位重启：ENU 原点重定 → origin 置空，由下一个 fix 重取
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = None
    m.update_panel({'gnss_fix': [34.0005000, 108.0006000]})
    with m.LOCK:
        assert m.PANEL['origin'] == [34.0005000, 108.0006000]


def test_goto_uses_the_stable_origin_and_matches_the_drawing_frame(monkeypatch=None):
    m = _load_pc()
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = [34.0, 108.0]
    lat, lon = 34.0009000, 108.0003000            # 目标：北 100 m、东 ~27.8 m
    seen = {}

    def fake_urlopen(req, timeout=None):
        seen['url'] = req.full_url if hasattr(req, 'full_url') else str(req)
        return _FakeResp(json.dumps({'ok': True, 'confirmed': True}).encode())

    real = urllib.request.urlopen
    urllib.request.urlopen = fake_urlopen
    try:
        r = m.goto_gps(lat, lon)
    finally:
        urllib.request.urlopen = real

    assert r.get('ok'), r
    url = seen['url']
    assert '/goto?x=' in url, url
    q = dict(kv.split('=') for kv in url.split('?', 1)[1].split('&'))
    de, dn = float(q['x']), float(q['y'])

    # ---- 与 JS drawNav 的 toXY 逐项比对（R=6378137，kc=cos(lat0)）----------
    R = 6378137.0
    k = math.pi / 180.0 * R
    kc = math.cos(math.radians(34.0))
    de_js = (lon - 108.0) * k * kc
    dn_js = (lat - 34.0) * k
    assert abs(de - de_js) < 2e-3, (de, de_js)
    assert abs(dn - dn_js) < 2e-3, (dn, dn_js)
    # 量级自检：这一颗点应当约在原点北 100 m、东 27.5 m
    assert 99.0 < dn < 101.0, dn
    assert 27.0 < de < 28.0, de
    # 回传给页面的 target_m / origin 也要对得上（前端用它显示"已下发"）
    assert r['origin'] == [34.0, 108.0], r['origin']
    assert abs(r['target_m'][0] - de) < 0.01


def test_goto_refuses_before_any_fix():
    m = _load_pc()
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = None
        m.PANEL['gps'] = None
    r = m.goto_gps(34.0, 108.0)
    assert not r.get('ok')
    assert 'GNSS' in r.get('error', '')


def test_clear_map_resets_nav_display_state():
    """清图成功时要清 trail + 作废 origin（复位会重定 ENU 原点）。"""
    m = _load_pc()
    with m.LOCK:
        m.PANEL['origin'] = [34.0, 108.0]
        m.PANEL['trail'] = [[34.0, 108.0], [34.0001, 108.0]]
    real = urllib.request.urlopen
    urllib.request.urlopen = lambda req, timeout=None: _FakeResp(
        json.dumps({'ok': True, 'msg': 'reset', 'nav_cleared': False}).encode())
    try:
        r = m.forward_clear_map()
    finally:
        urllib.request.urlopen = real
    assert r.get('ok')
    assert r.get('nav_cleared') is True
    with m.LOCK:
        assert m.PANEL['trail'] == []
        assert m.PANEL['origin'] is None


def _load_cloud_args(m, res=0.2, radius=12.0):
    import types
    m.ARGS = types.SimpleNamespace(voxel=0.05, max_points=400000,
                                   map2d_res=res, map2d_radius=radius,
                                   map2d_hz=1.0)


def test_localmap2d_rasterises_max_height_per_cell():
    """点云 → 俯视高度图：每格取最大 z，空格是哨兵值，色标范围合理。"""
    import numpy as np
    m = _load_pc()
    _load_cloud_args(m, res=0.2, radius=12.0)
    with m.LOCK:
        m.CLOUD.update({"chunks": [], "keys": set(), "keyarr": None,
                        "version": 0, "count": 0, "t": 0.0, "err": ""})
        m.LM2D.update({"data": None, "version": -1, "t": 0.0})

    # 地面：±10 m 见方、z=0，0.1 m 间距；再加一根 1 m 高的柱子（x=3,y=4）
    g = np.arange(-10, 10.01, 0.1)
    gx, gy = np.meshgrid(g, g)
    ground = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1)
    pillar = np.array([[3.0, 4.0, 1.0], [3.02, 4.01, 0.98]])   # 同一格里的两个点
    pts = np.concatenate([ground, pillar]).astype(np.float32)
    m.add_points(pts)
    lm = m.localmap2d(force=True)

    n = lm["w"]
    assert lm["h"] == n and n > 20, (lm["w"], lm["h"])
    assert abs(lm["res"] - 0.2) < 1e-9
    grid = lm["data"]
    assert grid.shape == (n, n)

    def cell(x, y):
        # 和 localmap2d 里的索引算法一致（截断，不是四舍五入）
        i = int((x - lm["cx"]) / lm["res"] + n * 0.5)
        j = int((y - lm["cy"]) / lm["res"] + n * 0.5)
        return min(max(j, 0), n - 1), min(max(i, 0), n - 1)

    # 柱子所在格：取到了**最大** z（1.00 m），不是同一格里那个 0.98 m 的点
    r, c = cell(3.0, 4.0)
    assert abs(int(grid[r, c]) - 1000) <= 1, grid[r, c]
    # 地面格：0 mm
    r0, c0 = cell(0.0, 0.0)
    assert abs(int(grid[r0, c0])) <= 1, grid[r0, c0]
    # 四角在 12 m 半径外 → 空格
    assert int(grid[0, 0]) == m.LM_EMPTY
    assert int(grid[n - 1, n - 1]) == m.LM_EMPTY
    # 地面是平的 → 色标被兜到至少 ±0.3 m 的量程；1 m 的柱子打到红端（饱和）
    assert lm["zmax"] - lm["zmin"] >= 0.59, (lm["zmin"], lm["zmax"])
    assert 1.0 > lm["zmax"], (lm["zmin"], lm["zmax"])
    assert lm["pts"] > 30000


def test_localmap2d_is_rate_limited():
    """点云没变 / 没到刷新间隔就不重算（用户要求刷新率别高，默认 1 Hz）。"""
    import numpy as np
    m = _load_pc()
    _load_cloud_args(m, res=0.5, radius=6.0)
    with m.LOCK:
        m.CLOUD.update({"chunks": [], "keys": set(), "keyarr": None,
                        "version": 0, "count": 0, "t": 0.0, "err": ""})
        m.LM2D.update({"data": None, "version": -1, "t": 0.0})
    pts = np.random.RandomState(0).uniform(-5, 5, (5000, 3)).astype(np.float32)
    m.add_points(pts)
    a = m.localmap2d(force=True)
    v1 = a["version"]
    t1 = a["t"]
    b = m.localmap2d()                     # 立刻再要一次：没到 1 s → 直接返回旧的
    assert b["t"] == t1 and b["version"] == v1
    m.add_points(pts + 0.3)                # 来了新点，但还在 1 s 内 → 仍不重算
    c = m.localmap2d()
    assert c["version"] == v1
    m.ARGS.map2d_hz = 1000.0               # 放开限频 → 重算
    d = m.localmap2d()
    assert d["version"] > v1


def _main() -> int:
    fns = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    bad = 0
    for fn in fns:
        try:
            fn()
            print(f'  PASS {fn.__name__}')
        except AssertionError as exc:
            bad += 1
            print(f'  FAIL {fn.__name__}: {exc}')
    print(f'{len(fns) - bad}/{len(fns)} passed')
    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(_main())
