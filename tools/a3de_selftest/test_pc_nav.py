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
import time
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


def _reset_panel(m):
    """把 GNSS 门控相关状态清成全新（等价于刚启动/刚复位）。"""
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = None
        m.PANEL['gps'] = None
        m.PANEL['gps_t'] = 0.0
        m.PANEL['gps_seen'] = None
        m.PANEL['gps_rej'] = 0


def test_origin_is_the_first_fix_and_survives_trail_clear():
    m = _load_pc()
    _reset_panel(m)

    # 步长 ~1.4 m/条（1 Hz fix 的正常速度），在门控之内
    f1 = [34.0000000, 108.0000000]
    f2 = [34.0000100, 108.0000100]
    m.update_panel({'gnss_fix': f1})
    with m.LOCK:
        assert m.PANEL['origin'] == [34.0, 108.0]
        assert len(m.PANEL['trail']) == 1

    # 车动了：原点不能跟着动
    m.update_panel({'gnss_fix': f2})
    with m.LOCK:
        assert m.PANEL['origin'] == [34.0, 108.0]
        assert len(m.PANEL['trail']) == 2

    # 「清空导航图」：轨迹清掉，但原点保留（否则 /goto 的米制坐标整体平移）
    f3 = [34.0000200, 108.0000200]
    with m.LOCK:
        m.PANEL['trail'].clear()
    m.update_panel({'gnss_fix': f3})
    with m.LOCK:
        assert m.PANEL['trail'] == [f3]
        assert m.PANEL['origin'] == [34.0, 108.0], '清导航图不该改米制原点'

    # 「清空地图」= 复位重启：ENU 原点重定 → origin 置空，由下一个 fix 重取
    f4 = [34.0000300, 108.0000300]
    with m.LOCK:
        m.PANEL['trail'].clear()
        m.PANEL['origin'] = None
    m.update_panel({'gnss_fix': f4})
    with m.LOCK:
        assert m.PANEL['origin'] == f4


def test_big_gnss_jump_is_rejected_on_the_pc_trail():
    """GNSS 跳变（~111 m）不能进轨迹：轨迹/原点/显示的 fix 都停在最后一条好的。"""
    m = _load_pc()
    _reset_panel(m)
    f1 = [34.0, 108.0]
    m.update_panel({'gnss_fix': f1})
    with m.LOCK:
        n0 = len(m.PANEL['trail'])

    jump = [34.0010000, 108.0]                  # 北跳 ~111 m → 明显是误差
    m.update_panel({'gnss_fix': jump})
    with m.LOCK:
        assert len(m.PANEL['trail']) == n0, '跳变不能进轨迹'
        assert m.PANEL['gps'] == f1, 'gps 要停在最后一条已接受的 fix'
        assert m.PANEL['origin'] == f1
        assert m.PANEL['gps_rej'] == 1

    # 同一条跳变被面板帧反复推上来 → 只算一次
    m.update_panel({'gnss_fix': jump})
    m.update_panel({'gnss_fix': jump})
    with m.LOCK:
        assert m.PANEL['gps_rej'] == 1

    # 回到合理值（相对最后一条已接受的 fix 在门限内）→ 立刻恢复
    f2 = [34.0000100, 108.0000100]
    m.update_panel({'gnss_fix': f2})
    with m.LOCK:
        assert m.PANEL['trail'][-1] == f2
        assert m.PANEL['gps'] == f2
        assert m.PANEL['gps_rej'] == 1


def test_gnss_gate_widens_after_a_fix_gap():
    """丢星 60 s 后，门限按 max(2 m, 1 m/s × 60 s) 放宽，位移必须还能接受。"""
    m = _load_pc()
    _reset_panel(m)
    m.update_panel({'gnss_fix': [34.0, 108.0]})
    with m.LOCK:
        m.PANEL['gps_t'] = time.time() - 60.0
    far = [34.0002000, 108.0]                    # 北 22 m
    m.update_panel({'gnss_fix': far})
    with m.LOCK:
        assert m.PANEL['trail'][-1] == far
        assert m.PANEL['gps_rej'] == 0


def test_gnss_jump_reject_pure_function():
    m = _load_pc()
    assert m.gnss_jump_reject([34.0, 108.0], None, 0.0, 0.0) == ''
    assert m.gnss_jump_reject([34.0, 108.0], [34.0, 108.0], 0.0, 1.0) == ''
    assert m.gnss_jump_reject([34.001, 108.0], [34.0, 108.0], 0.0, 1.0) == 'jump'
    assert m.gnss_jump_reject([float('nan'), 108.0], [34.0, 108.0], 0.0, 1.0) == 'bad'
    assert m.gnss_jump_reject([95.0, 108.0], [34.0, 108.0], 0.0, 1.0) == 'bad'
    assert m.gnss_jump_reject(None, [34.0, 108.0], 0.0, 1.0) == 'bad'
    assert m.gnss_jump_reject([34.0], [34.0, 108.0], 0.0, 1.0) == 'bad'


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


def _load_cloud_args(m, res=0.2, radius=12.0, **kw):
    """按 main() 的默认值造一个 ARGS（新增的 2.5D 参数也要给全）。"""
    import types
    a = dict(voxel=0.05, max_points=400000, map2d_res=res,
             map2d_radius=radius, map2d_hz=1.0, map2d_cell_stat='p35',
             map2d_smooth=5, map2d_alpha=0.35, map2d_new_frames=1)
    a.update(kw)
    m.ARGS = types.SimpleNamespace(**a)


def _reset_cloud(m):
    with m.LOCK:
        m.CLOUD.update({"chunks": [], "keys": set(), "keyarr": None,
                        "version": 0, "count": 0, "t": 0.0, "err": ""})
        m.CLOUD["recent"].clear()
        m.LM2D.update({"data": None, "zmap": None, "version": -1, "t": 0.0,
                       "ox": 0.0, "oy": 0.0})


def test_localmap2d_rasterises_max_height_per_cell():
    """`--map2d-cell-stat max`（老行为）：每格取最大 z，空格是哨兵值。"""
    import numpy as np
    m = _load_pc()
    _load_cloud_args(m, res=0.2, radius=12.0, map2d_cell_stat='max',
                     map2d_smooth=0, map2d_alpha=1.0)
    _reset_cloud(m)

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
    _reset_cloud(m)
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


def _grass_scene(m, frames=6, seed=0, grass_frac=0.25):
    """合成一片草地：地面 z=0（±8 mm 噪声）+ 25% 的草叶点（0.02~0.18 m）。

    每帧单独 add_points → 一个 chunk = 一帧，时序融合才有意义。
    """
    import numpy as np
    rng = np.random.RandomState(seed)
    g = np.arange(-6, 6.001, 0.05)
    gx, gy = np.meshgrid(g, g)
    for _ in range(frames):
        z = rng.normal(0, 0.008, gx.size)
        n_grass = int(grass_frac * gx.size)
        idx = rng.choice(gx.size, n_grass, replace=False)
        z[idx] = rng.uniform(0.02, 0.18, n_grass)
        pts = np.stack([gx.ravel(), gy.ravel(), z], axis=1).astype(np.float32)
        m.add_points(pts)
        m.localmap2d(force=True)      # 真实节奏：点云 2 Hz、俯视图 1 Hz，每帧都融合
    return gx, gy


def _ground_err(m, **kw):
    """跑一遍融合，返回 (|z_map| 均值 cm, p95 cm)；真值地面 z=0。"""
    import numpy as np
    lm = m.localmap2d(force=True)
    zm = lm["zmap"]
    fin = np.isfinite(zm)
    err = np.abs(zm[fin]) / 10.0            # mm → cm
    return float(err.mean()), float(np.percentile(err, 95)), int(fin.sum()), lm


def _grass_sparse(m, frames=6, seed=0, grass_frac=0.5, step=0.20):
    """杂草地形（稀疏版）：点距 0.2 m ≈ 每格每帧只有 1 个点 —— 这就是真实草
    叶的反射情形（叶片细、返回稀），也是 5×5 邻域和时序加权最有价值的地方。"""
    import numpy as np
    rng = np.random.RandomState(seed)
    g = np.arange(-6, 6.001, step)
    gx, gy = np.meshgrid(g, g)
    for _ in range(frames):
        z = rng.normal(0, 0.008, gx.size)                  # 地面
        n_grass = int(grass_frac * gx.size)
        idx = rng.choice(gx.size, n_grass, replace=False)
        z[idx] = rng.uniform(0.02, 0.18, n_grass)          # 草叶
        jx = rng.normal(0, 0.03, gx.size)                  # 每次观测位置略变
        jy = rng.normal(0, 0.03, gx.size)
        pts = np.stack([gx.ravel() + jx, gy.ravel() + jy, z],
                       axis=1).astype(np.float32)
        m.add_points(pts)
        m.localmap2d(force=True)      # 真实节奏：点云 2 Hz、俯视图 1 Hz，每帧都融合


def test_grass_ground_gets_flat_with_5x5_plus_temporal():
    """杂草地形的地面识别：max-z 把草高当地形，5×5 + 时序加权把它压回地面。

    期望（离线实测，每格每帧 1 个点、50% 是草叶）::

        策略                 地面误差 均值 / p95
        max z（老）          6.6 / 16.8 cm     ← 草高就是地形，整张图麻点
        p35 单帧             4.2 / 16.0 cm
        p35 + 5×5            4.0 /  8.0 cm     ← 邻域把草尖抹掉一半
        p35 + 5×5 + 时序     3.9 /  6.5 cm     ← 时间再抹一遍（默认）
    """
    m = _load_pc()
    got = {}
    for tag, kw in (('max', dict(map2d_cell_stat='max', map2d_smooth=0,
                                 map2d_alpha=1.0)),
                    ('p35', dict(map2d_cell_stat='p35', map2d_smooth=0,
                                 map2d_alpha=1.0)),
                    ('nb5', dict(map2d_cell_stat='p35', map2d_smooth=5,
                                 map2d_alpha=1.0)),
                    ('fused', dict())):        # 默认 = p35 + 5×5 + α0.35
        _load_cloud_args(m, res=0.2, radius=10.0, **kw)
        _reset_cloud(m)
        _grass_sparse(m)
        got[tag] = _ground_err(m)
    assert got['max'][0] > 5.0 and got['max'][1] > 12.0, got['max']
    # 5×5 邻域：最坏情况（p95）要砍掉至少 1/3
    assert got['nb5'][1] < got['p35'][1] * 0.67, (got['p35'][1], got['nb5'][1])
    # 时序加权：在 5×5 的基础上只能更好，且均值明显贴地
    assert got['fused'][1] <= got['nb5'][1] + 0.2, (got['nb5'][1], got['fused'][1])
    assert got['fused'][0] < 5.0, got['fused'][0]
    assert got['fused'][0] < got['max'][0] * 0.75, (got['fused'][0], got['max'][0])
    assert got['fused'][2] > 1000, '融合后不该把格子弄没'


def test_5x5_smoothing_reduces_cell_to_cell_jitter():
    """5×5 加权平均的目标就是"别一个格一个数"：相邻格差分要明显变小。"""
    import numpy as np
    m = _load_pc()

    def jitter(smooth):
        _load_cloud_args(m, res=0.2, radius=10.0, map2d_smooth=smooth,
                         map2d_alpha=1.0)
        _reset_cloud(m)
        _grass_scene(m, frames=1)
        lm = m.localmap2d(force=True)
        zm = lm["zmap"]
        ok = np.isfinite(zm[1:-1, 1:-1]) & np.isfinite(zm[:-2, 1:-1])
        d = np.abs(zm[1:-1, 1:-1][ok] - zm[:-2, 1:-1][ok]) / 10.0
        return float(np.mean(d))

    j0, j5 = jitter(0), jitter(5)
    assert j5 < j0 * 0.6, (j0, j5)
    assert j5 < 1.0, j5          # 相邻格平均差 < 1 cm


def test_temporal_blend_follows_a_real_height_change():
    """时序加权平均不能把地图焊死：地面真升高 0.3 m，几帧之内要跟上去。"""
    import numpy as np
    m = _load_pc()
    _load_cloud_args(m, res=0.2, radius=10.0)
    _reset_cloud(m)
    g = np.arange(-5, 5.001, 0.1)
    gx, gy = np.meshgrid(g, g)
    flat = np.stack([gx.ravel(), gy.ravel(), np.zeros(gx.size)], axis=1)
    m.add_points(flat.astype(np.float32))
    m.localmap2d(force=True)
    raised = flat.copy()
    raised[:, 2] = 0.3                     # 真升高 30 cm（台阶/垫了东西）
    for _ in range(10):
        m.add_points(raised.astype(np.float32))
        lm = m.localmap2d(force=True)
    zm = lm["zmap"]
    fin = np.isfinite(zm)
    assert abs(int(np.median(zm[fin])) - 300) < 20, np.median(zm[fin])


def test_align_prev_shifts_by_whole_cells():
    """窗口一挪，旧图必须按**世界格**搬过去（差几格就搬几格）。"""
    import numpy as np
    m = _load_pc()
    prev = np.arange(25, dtype=np.float32).reshape(5, 5)
    out = m._align_prev(prev, 0.2, 0.0, 0.0, 0.4, 0.2, 5)   # 原点东移 2 格、北移 1 格
    assert out[1, 2] == prev[0, 0], (out[1, 2], prev[0, 0])
    assert out[4, 4] == prev[3, 2], (out[4, 4], prev[3, 2])
    assert np.isnan(out[0, 0])                              # 新露出来的格子是空的
    # 原点吸在网格上 ⇒ 位移一定是整数格；半格错位会被 round 掉
    same = m._align_prev(prev, 0.2, 0.0, 0.0, 0.0, 0.0, 5)
    assert np.array_equal(np.nan_to_num(same), prev)


def test_static_scene_does_not_drift():
    """车停着不动、同一片地形反复观测：融合后的高度不能一路往上/往下爬。"""
    import numpy as np
    m = _load_pc()
    _load_cloud_args(m, res=0.2, radius=6.0)
    _reset_cloud(m)
    g = np.arange(-5, 5.001, 0.1)
    gx, gy = np.meshgrid(g, g)
    pts = np.stack([gx.ravel(), gy.ravel(),
                    np.full(gx.size, 0.25)], axis=1).astype(np.float32)
    seen = []
    for _ in range(6):
        m.add_points(pts)
        lm = m.localmap2d(force=True)
        zm = lm["zmap"]
        fin = np.isfinite(zm)
        seen.append(float(np.median(zm[fin])))
    assert max(abs(v - 250.0) for v in seen) < 10, seen   # 一直钉在 25 cm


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
