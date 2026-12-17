#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A3D PC 端监视器（Windows x64 / Linux / macOS 通用，**不需要 ROS**）。

一个文件搞定：
  · 接收开发板发来的**已配准三维点云**（SLAM 在板子上跑，PC 只显示）
  · 累积点云（体素去重），网页里用 WebGL 三维显示
  · 同时显示开发板推来的 GNSS / 底盘状态，带「紧急停机」按钮
  · 点云可保存成 PCD（CloudCompare / MeshLab 可直接打开）

运行（Windows）：
    pip install numpy
    python a3d_pc_win.py
    # 浏览器打开 http://127.0.0.1:8099/

开发板侧对应命令（默认发 FAST-LIO 配准后的 /cloud_registered）：
    ros2 run a3d_bringup livox_bridge_tx.py --host <本机IP> --port 9099 --rate-div 1
    python3 web_ui.py --push-to http://<本机IP>:8099/push        # 状态卡 + 停机用

参数：
    --port 8099       网页端口
    --data-port 9099  接开发板数据的端口
    --voxel 0.12      点云去重体素（米），越大越省内存
    --max-points 400000
    --no-data         不监听开发板数据（只看状态页）
"""

from __future__ import annotations

import argparse
import json
import math
import os
import socket
import struct
import sys
import threading
import time
from collections import deque
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

LOCK = threading.Lock()
STATE: dict = {"state": None, "board": "", "rx": 0, "last_rx": 0.0, "estop": None}
# recent = 最近几帧**没去重**的原始点（2.5D 俯视图用它当"新观测"）。
# 为什么必须单独存：chunks 里是按体素**永久去重**后的点（那是为了省内存/带宽），
# 同一格被反复观测到的点第二次就被丢掉了 —— 拿它做时序加权平均等于没有"新观测"，
# 而且 0.12 m 的体素会把 0.2 m 格里的草压成两三个 z 层，分位统计就没意义了。
CLOUD: dict = {"chunks": [], "keys": set(), "keyarr": None, "version": 0,
               "count": 0, "t": 0.0, "err": "",
               "recent": deque(maxlen=8)}
MAP: dict = {"w": 0, "h": 0, "res": 0.05, "ox": 0.0, "oy": 0.0,
             "data": None, "version": 0}
NAV: dict = {"x": 0.0, "y": 0.0, "yaw": 0.0, "path": [], "t": 0.0}
# 2.5D localmap 俯视高度图（PC 侧从收到的点云栅格化，见 localmap2d()）：
#   data = int16，单位 mm（/1000 = 米，够 ±32 m），EMPTY = 这一格没点。
#   ox/oy = 第 0 行第 0 列那一格**左下角**的世界坐标（**吸到网格上**，见下）；
#   行 0 = 最南边。zmap = 平滑/时序融合后的 float32 毫米图（NaN = 空），
#   下一轮要和它做加权平均，所以必须留在内存里。
LM2D: dict = {"w": 0, "h": 0, "res": 0.20, "ox": 0.0, "oy": 0.0,
              "zmin": 0.0, "zmax": 1.0, "cx": 0.0, "cy": 0.0,
              "data": None, "zmap": None, "version": 0, "pts": 0,
              "cells": 0, "t": 0.0, "err": "",
              "alpha": 0.35, "smooth": 5, "stat": "p35"}
LM_EMPTY = -32768
# ---- GNSS 跳变门控（PC 侧，和板端 GnssFixFilter 同一套口径）---------------
# 板上 `SourceV15` 的 fix 级门控只管它**自己**吃进去的那条；PC 导航图的轨迹是
# 从 `livox_bridge_tx` 直接转发的 /gnss/fix 画的，所以多径/星历跳变（10 m 级）
# 会原样画到图上（实测：机器人已到达后 GNSS 一跳，PC 轨迹跟着跳）。
# 这里在 PC 侧再挡一道：跳变太大的 fix 不进 trail / 不动 origin / 不改显示，
# 等它回到合理值再接受；到达判定是板端按 odom/EKF 位姿算的，不受影响。
GNSS_STEP_MAX = 2.0        # [m] 单条 fix 距上一条已接受 fix 的最大跳变
GNSS_STEP_RATE = 1.0       # [m/s] fix 间隔拉长（丢星）时按 max(max, rate*dt) 放宽


def gnss_jump_reject(gps, prev, prev_t: float, now: float) -> str:
    """PC 侧 GNSS 跳变门控。返回 ``''`` = 接受，否则返回拒收原因。

    口径与板端 ``enu_kf.GnssFixFilter`` 一致：
      * 非数值 / 越界的经纬度直接判 ``'bad'``；
      * ``step > max(GNSS_STEP_MAX, GNSS_STEP_RATE * dt)`` 判 ``'jump'``
        （dt 是距上一条**已接受** fix 的时间；丢星重启时门限跟着放宽）；
      * ``prev is None``（还没有已接受的 fix）→ 接受。
    """
    if gps is None or len(gps) < 2:
        return 'bad'
    try:
        lat, lon = float(gps[0]), float(gps[1])
    except (TypeError, ValueError):
        return 'bad'
    if not (math.isfinite(lat) and math.isfinite(lon)):
        return 'bad'
    if abs(lat) > 90.0 or abs(lon) > 180.0:
        return 'bad'
    if prev is None:
        return ''
    k = math.pi / 180.0 * 6378137.0
    dn = (lat - float(prev[0])) * k
    de = (lon - float(prev[1])) * k * math.cos(math.radians(float(prev[0])))
    step = math.hypot(de, dn)
    dt = max(0.0, float(now) - float(prev_t))
    limit = max(GNSS_STEP_MAX, GNSS_STEP_RATE * dt)
    return 'jump' if step > limit else ''


PANEL: dict = {"sectors": [], "theta": 0.0, "vratio": 0.0, "dist": 0.0,
               "state": "", "gnss": {"fix": 0, "sats": 0, "hdop": None,
                                     "alive": False},
               # origin = 米制原点（本题第一帧 GNSS）。**必须和 trail 分开存**：
               #   · 板端的 ENU 原点在节点启动后的第一个 fix 处定死（gnss_ref_mode=first）；
               #   · PC 的 /goto 把经纬度换成米时用的就是这个原点；
               #   · 而「清空导航图」要清 trail —— 如果拿来当原点用，清一次之后所有
               #     目标的米制坐标就整体平移了（实测过的坑）。
               # gps = 最后一条**被接受**的 fix；gps_seen = 最后一条**看到**的 fix
               # （含被拒的，用来避免同一条被重复计数）；gps_rej = 累计拒收条数。
               "gps": None, "gps_t": 0.0, "gps_seen": None, "gps_rej": 0,
               "gps_rej_log": 0.0,
               "trail": [], "origin": None, "t": 0.0}


def update_panel(d: dict) -> None:
    """A3D 面板帧：24 扇区 + theta + 状态机 + GNSS。"""
    import json as _json
    with LOCK:
        sec = d.get("sectors") or []
        if len(sec) >= 24:
            PANEL["sectors"] = sec[:24]
            if len(sec) >= 27:
                PANEL["theta"], PANEL["vratio"], PANEL["dist"] = sec[24], sec[25], sec[26]
        st = d.get("a3d_status") or ""
        PANEL["state"] = st
        gs = d.get("gnss_status")
        if gs:
            try:
                g = _json.loads(gs)
                PANEL["gnss"] = {"fix": g.get("fix", 0), "sats": g.get("sats", 0),
                                 "hdop": g.get("hdop"), "alive": g.get("alive", False)}
            except Exception:  # noqa: BLE001
                pass
        gps = d.get("gnss_fix")
        if gps and len(gps) >= 2:
            gps = [float(gps[0]), float(gps[1])]
        else:
            gps = None
        # 同一条 fix 会被面板帧反复推上来：只在"看到新的一条"时才判/记
        if gps is not None and PANEL["gps_seen"] != gps:
            PANEL["gps_seen"] = gps
            now = time.time()
            why = gnss_jump_reject(gps, PANEL["gps"], PANEL["gps_t"], now)
            if why:
                # 跳变太大：轨迹/原点/显示都按上一条已接受的 fix 来，不动
                PANEL["gps_rej"] += 1
                if now - PANEL["gps_rej_log"] > 2.0:
                    PANEL["gps_rej_log"] = now
                    print(f"[GNSS] 跳变拒收（{why}）：新 fix {gps} 距上一条已接受 "
                          f"{PANEL['gps']} 太远 → 轨迹不动"
                          f"（累计拒 {PANEL['gps_rej']} 次）", flush=True)
            else:
                PANEL["gps"] = gps
                PANEL["gps_t"] = now
                if PANEL["origin"] is None:
                    # 只取第一次被接受的 fix：这是板端 ENU 原点（也是 /goto 的米制原点）
                    PANEL["origin"] = list(gps)
                trail = PANEL["trail"]
                if not trail or (abs(trail[-1][0] - gps[0]) > 1e-7
                                 or abs(trail[-1][1] - gps[1]) > 1e-7):
                    trail.append(gps)
                    del trail[:-600]
        PANEL["t"] = time.time()
_FRAME_ERR: dict = {}
LINK: dict = {"connected": False, "peer": "", "lidar_frames": 0,
              "imu_frames": 0, "bytes": 0, "lidar_hz": 0.0, "imu_hz": 0.0}

ARGS = None
BOARD_PORT = 8080
BOARD_FIXED = ""


# --------------------------------------------------------------------------- #
# 解析：livox_ros_driver2/msg/CustomMsg 的序列化字节（CDR，小端）
# 布局： 4B 封装头 | Header(sec,u32 nsec,frame_id) | u64 timebase | u32 point_num
#        | u8 lidar_id | u8[3] rsvd | u32 len | len × CustomPoint(20B)
# CustomPoint: u32 offset_time, f32 x, f32 y, f32 z, u8 reflectivity, u8 tag,
#              u8 line, 1B 填充 → 20 字节
# --------------------------------------------------------------------------- #
def _align4(off: int) -> int:
    return (off + 3) & ~3


def parse_custom_msg(buf: bytes) -> tuple[np.ndarray, int]:
    """返回 (Nx3 的 xyz float32, point_num)。解析失败抛异常。"""
    off = 4                              # 跳过 CDR 封装头
    off += 8                             # Header.stamp: sec + nanosec
    (str_len,) = struct.unpack_from('<I', buf, off)
    off += 4 + int(str_len)              # frame_id 字符串（含结尾 0）
    off = _align4(off)
    off += 8                             # u64 timebase
    (point_num,) = struct.unpack_from('<I', buf, off)
    off += 4 + 1 + 3                     # point_num + lidar_id + rsvd[3]
    off = _align4(off)
    (arr_len,) = struct.unpack_from('<I', buf, off)
    off += 4
    if arr_len == 0:
        return np.zeros((0, 3), dtype=np.float32), int(point_num)
    # 注意：CDR 序列化会省略最后一个元素末尾的填充字节，这里补齐后再解析
    need, avail = arr_len * 20, len(buf) - off
    if avail < need:
        buf = buf + b"\x00" * (need - avail)
    raw = np.frombuffer(buf, dtype=np.uint8, count=need, offset=off)
    pts = raw.reshape(arr_len, 20)[:, 4:16].copy().view('<f4').reshape(arr_len, 3)
    return np.asarray(pts, dtype=np.float32), int(point_num)


# --------------------------------------------------------------------------- #
# 点云累积
# --------------------------------------------------------------------------- #
def add_points(pts: np.ndarray) -> None:
    """增量加入：只对新点做体素判重。

    判重用「有序 int64 键数组 + searchsorted」（全 numpy/C 速度）。
    早先用的是 `[i for i, v in enumerate(enc.tolist()) if v not in seen]`：
    每帧要遍历几十万个 Python 整数，10 Hz 点云直接跟不过来 —— 跟不上就会
    TCP 反压，板子的 sendall 卡住，表现就是「PC 卡死/掉线」，所以必须向量化。
    """
    if pts.size == 0:
        return
    with LOCK:
        # 原始帧（未去重）单独留一份给 2.5D 俯视图做时序融合
        CLOUD["recent"].append(np.asarray(pts, dtype=np.float32))
    keys = np.floor(pts / ARGS.voxel).astype(np.int64)
    off = 1 << 20                       # 支持 ±120 km，够用
    enc = (((keys[:, 0] + off) << 42) | ((keys[:, 1] + off) << 21)
           | (keys[:, 2] + off))
    with LOCK:
        seen = CLOUD["keyarr"]
        if seen is None or seen.size == 0:
            fresh = np.ones(enc.shape, dtype=bool)
        else:
            pos = np.searchsorted(seen, enc)
            np.clip(pos, 0, seen.size - 1, out=pos)
            fresh = seen[pos] != enc          # 已存在的体素 → 丢掉
        if not fresh.any():
            return
        add = pts[fresh]
        CLOUD["keyarr"] = np.union1d(seen, enc[fresh]) if seen is not None else \
            np.unique(enc)
        CLOUD["chunks"].append(add)
        CLOUD["count"] += int(add.shape[0])
        # 超过上限就丢最旧的块
        while CLOUD["count"] > ARGS.max_points and len(CLOUD["chunks"]) > 1:
            drop = CLOUD["chunks"].pop(0)
            CLOUD["count"] -= int(drop.shape[0])
        CLOUD["version"] += 1
        CLOUD["t"] = time.time()


def cloud_xyz() -> np.ndarray | None:
    with LOCK:
        chunks = list(CLOUD["chunks"])
    if not chunks:
        return None
    return np.concatenate(chunks, axis=0) if len(chunks) > 1 else chunks[0]


def _cell_quantile(flat: np.ndarray, z: np.ndarray, ncells: int,
                   q: float) -> np.ndarray:
    """每个格子取 z 的 ``q`` 分位（默认 0.35）。空格 = NaN。

    为什么不用"最大 z"：草地上每格最高的那几个点就是草尖，取 max 等于把草高
    当成了地形，整张图全是麻点。低分位偏向**地面**（草叶在它上方），
    再配合 5×5 邻域加权和时序融合，就能把草"抹"成一层平的地面。
    """
    if flat.size == 0:
        return np.full(ncells, np.nan, dtype=np.float32)
    order = np.lexsort((z, flat))
    fs, zs = flat[order], z[order]
    uniq, start, counts = np.unique(fs, return_index=True, return_counts=True)
    pick = start + np.minimum(counts - 1,
                              (counts - 1) * float(q)).astype(np.int64)
    out = np.full(ncells, np.nan, dtype=np.float32)
    out[uniq] = zs[pick]
    return out


def _conv1d(x: np.ndarray, w: np.ndarray, axis: int) -> np.ndarray:
    """沿一个轴做加权和（零填充，配合归一化卷积用）。"""
    r = len(w) // 2
    pad = [(r, r) if a == axis else (0, 0) for a in (0, 1)]
    xp = np.pad(x, pad)
    out = np.zeros_like(x)
    for i, wi in enumerate(w):
        sl = [slice(None), slice(None)]
        sl[axis] = slice(i, i + x.shape[axis])
        out += np.float32(wi) * xp[tuple(sl)]
    return out


def _smooth_nb(a: np.ndarray, k: int) -> np.ndarray:
    """k×k 三角权（k=5 → 1,2,3,2,1）归一化卷积；NaN 当"没观测"不参与。

    这是"相邻 5×5 加权平均"：草地上一格里的草尖被周围 24 格的实测值稀释掉，
    地面就浮出来了。归一化卷积的好处是**空格也能被邻域补上**（草缝、稀疏区）。
    """
    if k < 3:
        return a
    w = np.array([min(i + 1, k - i) for i in range(k)], dtype=np.float32)
    valid = np.isfinite(a)
    num = np.where(valid, a, 0.0).astype(np.float32)
    den = valid.astype(np.float32)
    for axis in (0, 1):
        num = _conv1d(num, w, axis)
        den = _conv1d(den, w, axis)
    return np.where(den > 0.5, num / np.maximum(den, 1e-6),
                    np.nan).astype(np.float32)


def _align_prev(prev: np.ndarray | None, res: float, ox_p: float, oy_p: float,
                ox_n: float, oy_n: float, n: int) -> np.ndarray:
    """把上一张图按世界格对齐搬到新窗口里（ox/oy 都吸在网格上 → 整数格平移）。"""
    out = np.full((n, n), np.nan, dtype=np.float32)
    if prev is None or prev.shape != (n, n) or res <= 0:
        return out
    dx = int(round((ox_n - ox_p) / res))
    dy = int(round((oy_n - oy_p) / res))
    i0, i1 = max(0, -dy), min(n, n - dy)
    j0, j1 = max(0, -dx), min(n, n - dx)
    if i1 <= i0 or j1 <= j0:
        return out
    out[i0 + dy:i1 + dy, j0 + dx:j1 + dx] = prev[i0:i1, j0:j1]
    return out


def localmap2d(force: bool = False) -> dict:
    """把点云栅格化成 **2.5D 俯视高度图**：每个 XY 格只留**一个** z。

    三步（对应"新增量点云与旧点云相邻 5×5 加权平均"）：

    1. **本帧每格取低分位**（默认 p35，`--map2d-cell-stat`）——比取 max 抗草尖；
    2. **5×5 三角权加权平均**（`--map2d-smooth`，只对**最近几帧**的新观测做，
       空格由邻域补上）——草叶这种高频噪声在这一步被抹平；
    3. **与旧图做指数加权平均**（`--map2d-alpha`，默认 0.35 ≈ 3 帧 ≈ 1.5 s）
       ——同一格被反复观测后收敛到地面，偶尔漏进来的草尖/人腿会被时间平均掉。

    旧图按**世界格**对齐（窗口原点吸到 res 的整数倍），所以车一走、窗口一挪，
    上一轮的高度还能对得上号，不会因为半格错位把地面抹成台阶。

    视窗中心取最新一帧点云的中值（≈ 车在哪）；限频默认 1 Hz。
    """
    now = time.time()
    with LOCK:
        chunks = list(CLOUD["chunks"])
        ver = CLOUD["version"]
        old_t = LM2D["t"]
    if not chunks:
        return LM2D
    if not force and LM2D["data"] is not None:
        if ver == LM2D["version"]:
            return LM2D
        if now - old_t < 1.0 / max(0.05, ARGS.map2d_hz):
            return LM2D

    res = float(ARGS.map2d_res)
    rad = float(ARGS.map2d_radius)
    n = int(round(2.0 * rad / res)) + 1
    if n < 8:
        return LM2D
    with LOCK:
        _rf = list(CLOUD["recent"])
    recent = _rf[-1] if _rf else chunks[-1]
    cx = float(np.median(recent[:, 0]))
    cy = float(np.median(recent[:, 1]))
    # 窗口原点**吸到网格上**：相邻两轮才能整数格对齐（时序融合的前提）
    ox = round((cx - n * res * 0.5) / res) * res
    oy = round((cy - n * res * 0.5) / res) * res

    # ---- 新观测：最近几帧**原始点**（历史已经在 zmap 里了）----------------
    k_new = max(1, int(ARGS.map2d_new_frames))
    with LOCK:
        recent_frames = list(CLOUD["recent"])[-k_new:]
    if not recent_frames:                      # ICP 模式等特殊情况：退回去重后的块
        recent_frames = chunks[-k_new:]
    fresh = recent_frames
    newp = fresh[-1] if len(fresh) == 1 else np.concatenate(fresh, axis=0)
    sel = ((newp[:, 0] - ox >= 0) & (newp[:, 0] - ox < n * res)
           & (newp[:, 1] - oy >= 0) & (newp[:, 1] - oy < n * res))
    sub = newp[sel]
    if sub.shape[0] < 30:
        with LOCK:
            LM2D.update({"pts": int(sub.shape[0]), "version": ver, "t": now,
                         "err": "点太少，先别画"})
        return LM2D
    ij = (np.clip(((sub[:, 1] - oy) / res).astype(np.int32), 0, n - 1) * n
          + np.clip(((sub[:, 0] - ox) / res).astype(np.int32), 0, n - 1))
    stat = ARGS.map2d_cell_stat
    q = {'p35': 0.35, 'p25': 0.25, 'median': 0.5, 'min': 0.0,
         'max': 1.0, 'mean': None}.get(stat, 0.35)
    zmm = sub[:, 2].astype(np.float32) * 1000.0
    if q is None:                                   # mean：用 bincount 算计数和求和
        cnt = np.bincount(ij, minlength=n * n).astype(np.float32)
        tot = np.bincount(ij, weights=zmm, minlength=n * n).astype(np.float32)
        raw = np.where(cnt > 0, tot / np.maximum(cnt, 1.0),
                       np.nan).astype(np.float32)
    else:
        raw = _cell_quantile(ij, zmm, n * n, q)
    raw = raw.reshape(n, n)

    # ---- 5×5 邻域加权 + 时序加权 ----------------------------------------
    sm = _smooth_nb(raw, int(ARGS.map2d_smooth))
    old = _align_prev(LM2D["zmap"], res, LM2D["ox"], LM2D["oy"], ox, oy, n)
    a = float(min(1.0, max(0.0, ARGS.map2d_alpha)))
    m_old = np.isfinite(old)
    m_new = np.isfinite(sm)
    zmap = np.where(m_old & m_new, (1.0 - a) * old + a * sm,
                    np.where(m_new, sm, old)).astype(np.float32)

    fin = np.isfinite(zmap)
    cells = int(fin.sum())
    if cells < 20:
        with LOCK:
            LM2D.update({"pts": int(sub.shape[0]), "version": ver, "t": now,
                         "err": "栅格几乎是空的", "zmap": zmap,
                         "ox": ox, "oy": oy})
        return LM2D
    z = zmap[fin] / 1000.0
    zlo = float(np.percentile(z, 2))
    zhi = float(np.percentile(z, 98))
    if zhi - zlo < 0.6:
        # 地面本来就平（草地/水泥地）：色标至少给 ±0.3 m 的量程，否则 ±2 cm 的
        # 噪声会被拉满整条色带，看着像"到处是坎"；立起来的东西照样打到红端。
        mid = 0.5 * (zlo + zhi)
        zlo, zhi = mid - 0.3, mid + 0.3
    zhi = min(zhi, zlo + 6.0)                      # 一支树枝不该压掉整个色标
    zc = np.clip(np.nan_to_num(zmap, nan=0.0), -32000.0, 32000.0)
    data = np.where(fin, np.rint(zc), LM_EMPTY).astype(np.int16)
    with LOCK:
        LM2D.update({"w": n, "h": n, "res": res, "ox": ox, "oy": oy,
                     "zmin": zlo, "zmax": zhi, "cx": ox + n * res * 0.5,
                     "cy": oy + n * res * 0.5, "data": data, "zmap": zmap,
                     "version": ver, "pts": int(sub.shape[0]),
                     "cells": cells, "t": now, "err": "",
                     "alpha": a, "smooth": int(ARGS.map2d_smooth),
                     "stat": stat})
    return LM2D


def cloud_info() -> dict:
    with LOCK:
        c = {"version": CLOUD["version"], "count": CLOUD["count"],
             "t": CLOUD["t"], "err": CLOUD["err"]}
        l = dict(LINK)
    return {"version": c["version"], "count": c["count"],
            "t": round(c["t"], 1) if c["t"] else 0, "err": c["err"],
            "link": l}


# --------------------------------------------------------------------------- #
# 接收开发板数据（板子主动连过来）
# --------------------------------------------------------------------------- #
HEADER = struct.Struct('<BI')
KIND_LIDAR, KIND_IMU, KIND_POINTS, KIND_MAP, KIND_NAV = 0, 1, 2, 3, 4
KIND_PANEL = 5
KIND_PANEL = 5


# --------------------------------------------------------------------------- #
# 配准建图：IMU 先验 + 点到点 ICP（扫描→地图），纯 numpy
#   没有 ROS/FAST-LIO 时，PC 端自己也能把多帧点云拼成正确的三维地图
# --------------------------------------------------------------------------- #
_KEY_OFF = 1 << 20          # 体素坐标偏移（支持 ±120 km）
_NEIGH = np.array([[(dx << 42) + (dy << 21) + dz
                    for dz in (-1, 0, 1)] for dy in (-1, 0, 1) for dx in (-1, 0, 1)],
                  dtype=np.int64).ravel()


def voxel_keys(pts: np.ndarray, voxel: float) -> np.ndarray:
    k = np.floor(pts / voxel).astype(np.int64) + _KEY_OFF
    return (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]


def downsample(pts: np.ndarray, voxel: float) -> np.ndarray:
    if pts.size == 0:
        return pts
    k = voxel_keys(pts, voxel)
    _, idx = np.unique(k, return_index=True)
    return pts[idx]


class IcpMapper:
    """扫描-地图配准：每帧把扫描帧对齐到已建地图，再把点并入地图。"""

    def __init__(self, map_voxel=0.25, scan_voxel=0.30, max_iter=20,
                 max_corr=1.0, min_fitness=0.25):
        self.map_voxel = map_voxel
        self.scan_voxel = scan_voxel
        self.max_iter = max_iter
        self.max_corr = max_corr          # 最大对应距离（米）
        self.min_fitness = min_fitness    # 内点比例低于它就认为配准失败
        self.mk = np.zeros(0, dtype=np.int64)   # 地图体素 key（有序）
        self.mpts = np.zeros((0, 3), dtype=np.float32)
        self.T = np.eye(4, dtype=np.float64)    # world <- sensor
        self.ok_frames = 0
        self.fail_frames = 0
        self.last_fitness = 0.0
        self.last_dr = 0.0
        self.last_dt = 0.0

    # ---------------------------------------------------------------- 最近邻
    def _nearest(self, q: np.ndarray):
        if self.mk.size == 0:
            return None, None
        qk = voxel_keys(q, self.map_voxel)
        best_d = np.full(len(q), np.inf, dtype=np.float32)
        best_i = np.full(len(q), -1, dtype=np.int64)
        for off in _NEIGH:
            k = qk + int(off)
            pos = np.searchsorted(self.mk, k)
            pos[pos >= self.mk.size] = self.mk.size - 1
            hit = self.mk[pos] == k
            if not hit.any():
                continue
            idx = np.where(hit)[0]
            cand = self.mpts[pos[idx]]
            d = np.linalg.norm(cand - q[idx], axis=1)
            better = d < best_d[idx]
            sel = idx[better]
            best_d[sel] = d[better]
            best_i[sel] = pos[idx[better]]
        return best_i, best_d

    # ---------------------------------------------------------------- ICP
    def register(self, pts: np.ndarray, yaw_prior: float = 0.0):
        """返回 (是否成功, 位移, 转角, 内点率)。yaw_prior 来自 IMU 的初始猜测。"""
        src = downsample(pts, self.scan_voxel).astype(np.float32)
        if src.shape[0] < 30:
            return False, 0.0, 0.0, 0.0
        if self.mk.size == 0:                       # 第一帧：直接当地图
            self.T = np.eye(4)
            self._insert(src, np.eye(4))
            self.ok_frames += 1
            self.last_fitness = 1.0
            return True, 0.0, 0.0, 1.0

        T = self.T.copy()
        T[:3, 3] += 0.0
        # IMU 给的偏航先验：绕当前位姿原点转一下，作为 ICP 初值
        if abs(yaw_prior) > 1e-4:
            c, s = np.cos(yaw_prior), np.sin(yaw_prior)
            Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)
            T[:3, :3] = Rz @ T[:3, :3]

        fit = 0.0
        for _ in range(self.max_iter):
            world = (src @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
            idx, d = self._nearest(world)
            if idx is None:
                break
            mask = (idx >= 0) & (d < self.max_corr)
            n_in = int(mask.sum())
            fit = n_in / len(src)
            if n_in < 20:
                break
            a = world[mask]                      # 当前估计下的源点
            b = self.mpts[idx[mask]]             # 对应地图点
            ca, cb = a.mean(0), b.mean(0)
            H = (a - ca).T @ (b - cb)
            U, _, Vt = np.linalg.svd(H)
            R = Vt.T @ U.T
            if np.linalg.det(R) < 0:
                Vt[-1] *= -1
                R = Vt.T @ U.T
            t = cb - R @ ca
            # 把增量作用到 T 上（左乘世界系增量）
            dT = np.eye(4)
            dT[:3, :3], dT[:3, 3] = R, t
            T = dT @ T
            if np.linalg.norm(t) < 1e-3:
                break

        if fit < self.min_fitness:
            self.fail_frames += 1
            self.last_fitness = fit
            return False, 0.0, 0.0, fit

        dT = T @ np.linalg.inv(self.T)
        dr = float(np.linalg.norm(dT[:3, 3]))
        Rr = dT[:3, :3]
        dth = float(np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1))))
        self.T = T
        self._insert(src, T)
        self.ok_frames += 1
        self.last_fitness, self.last_dr, self.last_dt = fit, dr, dth
        return True, dr, dth, fit

    def _insert(self, src: np.ndarray, T: np.ndarray) -> None:
        world = (src @ T[:3, :3].T + T[:3, 3]).astype(np.float32)
        k = voxel_keys(world, self.map_voxel)
        known = np.isin(k, self.mk)
        if known.all():
            return
        newp = world[~known]
        newk = k[~known]
        # 新点里也要去重
        uk, ui = np.unique(newk, return_index=True)
        allk = np.concatenate((self.mk, uk))
        allp = np.concatenate((self.mpts, newp[ui]), axis=0)
        order = np.argsort(allk, kind='stable')     # key 与点必须同步排序！
        self.mk = allk[order]
        self.mpts = allp[order]
        # 限制地图规模
        if self.mk.size > ARGS.max_points:
            keep = int(ARGS.max_points)
            self.mk = self.mk[-keep:]
            self.mpts = self.mpts[-keep:]


MAPPER: IcpMapper | None = None
IMU_YAW = {"acc": 0.0, "t": 0.0}
POSE = {"x": 0.0, "y": 0.0, "z": 0.0, "yaw": 0.0}


def on_imu(payload: bytes) -> None:
    """从 Imu 消息里取角速度 z 积分出偏航增量，给 ICP 当初值。"""
    try:
        off = 4 + 8                      # 封装头 + stamp
        (slen,) = struct.unpack_from('<I', payload, off)
        off += 4 + int(slen)
        off = _align4(off)
        (qx, qy, qz, qw) = struct.unpack_from('<4d', payload, off)
        off += 32
        (wx, wy, wz) = struct.unpack_from('<3d', payload, off)
        now = time.time()
        dt = (now - IMU_YAW["t"]) if IMU_YAW["t"] else 0.0
        IMU_YAW["t"] = now
        if 0.0 < dt < 0.2:
            IMU_YAW["acc"] += wz * dt
    except Exception:  # noqa: BLE001
        pass


def feed_frame(pts: np.ndarray) -> None:
    """把一帧雷达数据交给建图器（ICP）或直接堆叠。"""
    global MAPPER
    if ARGS.slam == "none" or MAPPER is None:
        add_points(pts)
        return
    yaw_prior = IMU_YAW["acc"]
    IMU_YAW["acc"] = 0.0
    ok, dr, dth, fit = MAPPER.register(pts, yaw_prior)
    if ok:
        T = MAPPER.T
        POSE["x"], POSE["y"], POSE["z"] = (float(T[0, 3]), float(T[1, 3]), float(T[2, 3]))
        POSE["yaw"] = float(np.degrees(np.arctan2(T[1, 0], T[0, 0])))
        with LOCK:
            CLOUD["chunks"] = [MAPPER.mpts]
            CLOUD["count"] = int(MAPPER.mpts.shape[0])
            CLOUD["version"] += 1
            CLOUD["t"] = time.time()


def slam_info() -> dict:
    m = MAPPER
    if m is None:
        return {"mode": ARGS.slam}
    return {"mode": ARGS.slam, "ok": m.ok_frames, "fail": m.fail_frames,
            "fitness": round(m.last_fitness, 2), "map": int(m.mpts.shape[0]),
            "dr": round(m.last_dr, 3), "dth": round(m.last_dt, 1),
            "pose": {k: round(v, 2) for k, v in POSE.items()}}


def data_server() -> None:
    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", ARGS.data_port))
    srv.listen(1)
    print(f"[data] 监听 {ARGS.data_port}，等开发板连接…", flush=True)
    while True:
        conn, addr = srv.accept()
        conn.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        with LOCK:
            LINK["connected"] = True
            LINK["peer"] = f"{addr[0]}:{addr[1]}"
        print(f"[data] 开发板已连接 {addr[0]}:{addr[1]}", flush=True)
        t_last = time.time()
        t_conn = time.time()
        hinted = False
        n0 = {"lidar": 0, "imu": 0}
        why = ""
        try:
            buf = b""
            while True:
                chunk = conn.recv(1 << 20)
                if not chunk:
                    why = "对端关闭了连接（板子上的桥接退出了？Ctrl-C / 掉电 / 重启）"
                    break
                buf += chunk
                with LOCK:
                    LINK["bytes"] += len(chunk)
                while len(buf) >= HEADER.size:
                    kind, length = HEADER.unpack_from(buf, 0)
                    total = HEADER.size + length
                    if len(buf) < total:
                        break
                    payload = buf[HEADER.size:total]
                    buf = buf[total:]
                    try:
                        # ---- 逐帧解析：任何异常都不允许中断连接 ----
                        if kind == KIND_POINTS:
                            n0["lidar"] += 1
                            arr = np.frombuffer(payload, dtype='<f4')
                            if arr.size >= 3:
                                add_points(arr[: arr.size - arr.size % 3]
                                           .reshape(-1, 3).astype(np.float32))
                        elif kind == KIND_PANEL:
                            update_panel(json.loads(payload.decode('utf-8')))
                        elif kind == KIND_MAP:
                            w, h, res, ox, oy, ver = struct.unpack_from('<HHfffI', payload, 0)
                            grid = np.frombuffer(payload, dtype=np.int8, count=w * h,
                                                 offset=struct.calcsize('<HHfffI'))
                            with LOCK:
                                MAP.update({"w": w, "h": h, "res": res, "ox": ox,
                                            "oy": oy, "data": grid.copy(),
                                            "version": MAP["version"] + 1})
                        elif kind == KIND_NAV:
                            x, y, yaw = struct.unpack_from('<fff', payload, 0)
                            (nn,) = struct.unpack_from('<I', payload, 12)
                            path = []
                            if nn:
                                arr = np.frombuffer(payload, dtype='<f4', count=nn * 2,
                                                    offset=16).reshape(nn, 2)
                                path = arr.tolist()
                            with LOCK:
                                NAV.update({"x": x, "y": y, "yaw": yaw,
                                            "path": path, "t": time.time()})
                        elif kind == KIND_LIDAR:
                            n0["lidar"] += 1
                            pts, _pn = parse_custom_msg(payload)
                            feed_frame(pts)
                        elif kind == KIND_IMU:
                            n0["imu"] += 1
                            on_imu(payload)
                    except Exception as exc:  # 单帧坏了只记一次，不关连接
                        if not _FRAME_ERR.get(kind):
                            _FRAME_ERR[kind] = True
                            print(f"[data] 帧解析异常 kind={kind} len={len(payload)}: "
                                  f"{type(exc).__name__}: {exc}", flush=True)
                    now = time.time()
                    if now - t_last >= 2.0:
                        with LOCK:
                            LINK["lidar_frames"] += n0["lidar"]
                            LINK["imu_frames"] += n0["imu"]
                            LINK["lidar_hz"] = round(n0["lidar"] / (now - t_last), 1)
                            LINK["imu_hz"] = round(n0["imu"] / (now - t_last), 1)
                            got = LINK["bytes"]
                        n0 = {"lidar": 0, "imu": 0}
                        t_last = now
                        # 连上了却几乎没有数据 —— 这是板子端数据源的问题，不是网络
                        if not hinted and now - t_conn > 8.0 and got < 20000:
                            hinted = True
                            print("[data] ⚠ 已连接但几乎收不到数据（只有面板/心跳）。"
                                  "板子上多半是雷达话题没起来，看板端日志："
                                  "tail -f ~/work_space_A3DE/.a3d_run/bridge.log",
                                  flush=True)
        except Exception as exc:  # noqa: BLE001
            why = f"连接异常 {type(exc).__name__}: {exc}"
        finally:
            try:
                conn.close()
            except OSError:
                pass
            with LOCK:
                LINK["connected"] = False
                LINK["lidar_hz"] = LINK["imu_hz"] = 0.0
            print(f"[data] 开发板断开（{why or '未知原因'}）", flush=True)


# --------------------------------------------------------------------------- #
# 状态 / 停机
# --------------------------------------------------------------------------- #
def snapshot() -> dict:
    with LOCK:
        age = (time.time() - STATE["last_rx"]) if STATE["last_rx"] else None
        return {"state": STATE["state"], "board": STATE["board"],
                "rx": STATE["rx"], "age_s": round(age, 1) if age is not None else None,
                "online": age is not None and age < 5.0, "estop": STATE["estop"]}


def forward_stop() -> dict:
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没收到板子状态，可用 --board <板子IP> 指定"}
    url = f"http://{board}:{web_port}/estop"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=3) as resp:
            r = json.loads(resp.read().decode() or "{}")
        r["board"] = board
        print(f"[ESTOP] -> {url} : {r}", flush=True)
        return r
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        print(f"[ESTOP] 失败 {url}: {exc}", flush=True)
        return {"ok": False, "error": str(exc), "board": board}


def goto_gps(lat: float, lon: float) -> dict:
    """经纬度目标 → 相对首个 GNSS 原点的米制坐标 → 让板子发 /goal_pose。"""
    import math
    with LOCK:
        # 优先用"第一个 fix"这个稳定原点；trail 会被「清空导航图」清掉，不能当原点
        origin = PANEL["origin"] or (PANEL["trail"][0] if PANEL["trail"]
                                    else PANEL["gps"])
    if not origin:
        return {"ok": False, "error": "还没有 GNSS 定位，无法换算"}
    R = 6378137.0
    lat0, lon0 = origin
    dn = (lat - lat0) * math.pi / 180.0 * R
    de = ((lon - lon0) * math.pi / 180.0 * R * math.cos(lat0 * math.pi / 180.0))
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "不知道板子地址"}
    url = f"http://{board}:{web_port}/goto?x={de:.3f}&y={dn:.3f}"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        # 板子要先停探索、再连发目标、再等 A3D 回显，最坏约 6 秒，别用 6 秒超时
        with urllib.request.urlopen(req, timeout=15) as resp:
            r = json.loads(resp.read().decode() or "{}")
        r.update({"target_m": [round(de, 2), round(dn, 2)],
                  "origin": [round(lat0, 7), round(lon0, 7)]})
        print(f"[GOTO] ({lat},{lon}) → 米 ({de:.2f},{dn:.2f}) : {r}", flush=True)
        return r
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        return {"ok": False, "error": str(exc)}


def forward_mission(action: str) -> dict:
    """把 开始探索/返回原点/停止 转发给板子 POST /mission。"""
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没收到板子状态，无法下发指令"}
    url = f"http://{board}:{web_port}/mission?action={action}"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=6) as resp:
            r = json.loads(resp.read().decode() or "{}")
        r["board"] = board
        print(f"[MISSION] {action} -> {url} : {r}", flush=True)
        return r
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        print(f"[MISSION] {action} 失败: {exc}", flush=True)
        return {"ok": False, "error": str(exc)}


def forward_record(action: str) -> dict:
    """把 录制/停止录制 转发给板子 POST /record。"""
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没收到板子状态，无法下发指令"}
    url = f"http://{board}:{web_port}/record?action={action}"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        # 开始录制要查话题+起进程，停止要等 rosbag2 写元数据，给足时间
        with urllib.request.urlopen(req, timeout=20) as resp:
            r = json.loads(resp.read().decode() or "{}")
        r["board"] = board
        print(f"[RECORD] {action} -> {url} : {r.get('msg')}", flush=True)
        return r
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        print(f"[RECORD] {action} 失败: {exc}", flush=True)
        return {"ok": False, "error": str(exc)}


def forward_clear_map() -> dict:
    """把「清空地图」转发给板子 POST /map/clear（板端 /a3d/clear_map 服务）。

    搬运机器人后必须做：不清图会留下旧位置的点云（幽灵障碍 → ICP 拉偏 →
    A3D 误判），而重启节点会丢 /odom、目标与录制状态。
    """
    snap = snapshot()
    board = BOARD_FIXED or snap["board"]
    web_port = ((snap["state"] or {}).get("web_port")) or BOARD_PORT
    if not board:
        return {"ok": False, "error": "还没收到板子状态，无法下发指令"}
    url = f"http://{board}:{web_port}/map/clear"
    try:
        req = urllib.request.Request(url, data=b"{}",
                                     headers={"Content-Type": "application/json"},
                                     method="POST")
        with urllib.request.urlopen(req, timeout=8) as resp:
            r = json.loads(resp.read().decode() or "{}")
        r["board"] = board
        if r.get("ok"):
            # 复位 = 重启 a3d_e_node + a3d_odom：ENU 原点、odom、yaw 基准全部重来，
            # 所以导航图上的轨迹/目标/朝向补偿也一起作废（否则新旧坐标系混画）。
            with LOCK:
                PANEL["trail"].clear()
                PANEL["origin"] = None       # 下一个 fix 重新定原点
                # 复位后 GNSS 基准也从头来：不清 gps/gps_t 的话，门控会拿
                # 旧基准去比新原点后的第一条 fix（被搬动/重启时可能误拒）。
                PANEL["gps"] = None
                PANEL["gps_t"] = 0.0
                PANEL["gps_seen"] = None
            r["nav_cleared"] = True
        print(f"[MAP] 清图 -> {url} : {r.get('msg') or r}", flush=True)
        return r
    except urllib.error.HTTPError as exc:
        # 板子用 409（车在动）/503（ROS 不可用）表达拒绝原因
        try:
            r = json.loads(exc.read().decode() or "{}")
        except Exception:  # noqa: BLE001
            r = {"ok": False, "error": f"HTTP {exc.code}"}
        r.setdefault("ok", False)
        print(f"[MAP] 清图被拒绝（HTTP {exc.code}）: {r.get('msg') or r}", flush=True)
        return r
    except (urllib.error.URLError, socket.timeout, ValueError) as exc:
        print(f"[MAP] 清图失败: {exc}", flush=True)
        return {"ok": False, "error": str(exc)}


def save_pcd() -> dict:
    xyz = cloud_xyz()
    if xyz is None or xyz.shape[0] == 0:
        return {"ok": False, "error": "还没有点云"}
    data = np.ascontiguousarray(xyz, dtype='<f4')
    name = os.path.abspath(f"a3d_map_{time.strftime('%Y%m%d_%H%M%S')}.pcd")
    n = data.shape[0]
    header = ("# .PCD v0.7 - Point Cloud Data file format\nVERSION 0.7\n"
              "FIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {n}\nDATA binary\n")
    with open(name, 'wb') as f:
        f.write(header.encode('ascii'))
        f.write(data.tobytes())
    print(f"[save] {name} ({n} 点)", flush=True)
    return {"ok": True, "file": name, "points": n}


# --------------------------------------------------------------------------- #
PAGE = r"""<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A3D 导航 (PC)</title><style>
*{box-sizing:border-box}
body{margin:0;background:#0f1216;color:#e6edf3;font:14px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
.wrap{max-width:1240px;margin:0 auto;padding:14px 18px}
h1{font-size:17px;margin:0}
.top{display:flex;align-items:center;gap:10px;margin-bottom:2px}
.dot{width:9px;height:9px;border-radius:50%;background:#f85149;display:inline-block}
.dot.on{background:#3fb950;box-shadow:0 0 8px #3fb950}
.sub{color:#8b949e;font-size:12px;margin:0 0 12px}
.grid{display:grid;gap:12px;grid-template-columns:1fr 1fr 1fr}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:10px 14px}
.box h2{font-size:11px;color:#8b949e;margin:0 0 6px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:2px 0;font-variant-numeric:tabular-nums;gap:8px}
.r span:first-child{color:#8b949e;flex:none}
.ok{color:#3fb950}.bad{color:#f85149}.warnc{color:#d29922}.big{font-size:18px;font-weight:600}
#stop{width:100%;padding:16px;font-size:21px;font-weight:700;letter-spacing:5px;color:#fff;
 background:#c62828;border:none;border-radius:9px;cursor:pointer;box-shadow:0 4px 0 #7f1d1d}
#stop:hover{background:#e53935}#stop:active{transform:translateY(3px);box-shadow:0 1px 0 #7f1d1d}
#stopmsg{margin-top:6px;font-size:12px;min-height:16px;color:#8b949e}
#stopmsg.ok{color:#3fb950}#stopmsg.bad{color:#f85149}
canvas{display:block;width:100%;border-radius:8px;border:1px solid #2a313a;background:#080b0f}
canvas.pick{cursor:crosshair;border-color:#f0b132;box-shadow:0 0 0 1px #f0b132 inset}
.maps{display:flex;gap:12px;align-items:flex-start;flex-wrap:wrap}
.mapcol{min-width:280px}
.hint{font-size:12px;color:#8b949e;margin-top:6px;min-height:16px}
button.b.on{background:#3d2f12;color:#f0b132;border-color:#f0b132}
.viewbar{display:flex;align-items:center;gap:10px;color:#8b949e;font-size:12px;margin:14px 0 8px;flex-wrap:wrap}
input{width:150px;background:#222831;color:#e6edf3;border:1px solid #2a313a;border-radius:6px;padding:4px 8px}
button.b{background:#222831;color:#c9d1d9;border:1px solid #2a313a;border-radius:6px;padding:5px 12px;cursor:pointer}
button.b:hover{background:#2d3540}
/* ---- 任务手动启停 ---- */
.mbtns{display:flex;gap:10px}
button.go{flex:1;background:#12341c;color:#7ee787;border:1px solid #2ea043;border-radius:6px;
 padding:10px 14px;cursor:pointer;font-size:14px;font-weight:600}
button.go:hover{background:#1a4a28}
button.halt{flex:1;background:#331f13;color:#ffb27a;border:1px solid #b26a2e;border-radius:6px;
 padding:10px 14px;cursor:pointer;font-size:14px;font-weight:600}
button.halt:hover{background:#452a19}
button.go:disabled,button.halt:disabled{opacity:.4;cursor:not-allowed}
#mmsg,#mmsg2{margin-top:8px;font-size:12px;min-height:16px;color:#8b949e}
#mmsg.ok,#mmsg2.ok{color:#3fb950}#mmsg.bad,#mmsg2.bad{color:#f85149}
#mstate.run{color:#3fb950}#mstate.halt{color:#ffb27a}
/* ---- ROSBAG 录制 ---- */
button.rec{flex:1;background:#2a1220;color:#ff7b72;border:1px solid #a1303a;border-radius:6px;
 padding:10px 14px;cursor:pointer;font-size:14px;font-weight:600}
button.rec:hover{background:#3a1729}
button.recstop{flex:1;background:#222831;color:#c9d1d9;border:1px solid #444d57;border-radius:6px;
 padding:10px 14px;cursor:pointer;font-size:14px;font-weight:600}
button.recstop:hover{background:#2d3540}
button.rec:disabled,button.recstop:disabled{opacity:.4;cursor:not-allowed}
.rec-dot{display:inline-block;width:8px;height:8px;border-radius:50%;background:#8b949e;margin-right:6px}
.rec-dot.on{background:#f85149;animation:blink 1s infinite}
@keyframes blink{50%{opacity:.25}}
#rmsg{margin-top:8px;font-size:12px;min-height:16px;color:#8b949e;word-break:break-all}
#rmsg.ok{color:#3fb950}#rmsg.bad{color:#f85149}
#rpath{font-size:11px;color:#6e7681;word-break:break-all}
.warn{background:#2a1a1a;border:1px solid #7f1d1d;color:#ffb4ab;padding:8px 12px;border-radius:8px;
 margin:10px 0;font-size:12px;display:none}
</style></head><body><div class="wrap">
<div class="top"><h1>A3D 导航监视</h1><span class="dot" id="dot"></span>
 <span id="conn" class="sub" style="margin:0">连接中</span></div>
<p class="sub">板子 <b id="board">--</b> · 更新 <b id="upd">--</b></p>
<div class="warn" id="warn"></div>

<div class="grid">
 <div class="box"><h2>紧急停机</h2>
  <button id="stop">紧 急 停 机</button>
  <div id="stopmsg">点击立即向底盘发送 S</div>
  <div class="r" style="margin-top:6px"><span>底盘 state / yaw</span><span id="cs">--</span></div>
 </div>
 <div class="box"><h2>任务手动启停</h2>
  <div class="mbtns">
   <button class="go" id="mstart">▶ 启 动</button>
   <button class="halt" id="mstop">■ 停 止</button>
  </div>
  <div id="mmsg">启动 = 解除停机闩锁；停止 = 拉停机闩锁（车不再动）</div>
  <div class="r" style="margin-top:6px"><span>状态 / 目标</span><span id="mstate">--</span></div>
 </div>
 <div class="box"><h2>清空地图 local-map</h2>
  <div class="mbtns">
   <button class="halt" id="mapclear">🗑 清空地图</button>
  </div>
  <div id="mmsg2">搬运/挪车后点这里：<b>复位</b>（重启 A3D-E + 里程计，旧图旧目标一起作废，约 12 s 后重新给目标）</div>
 </div>
 <div class="box"><h2>ROSBAG 录制</h2>
  <div class="mbtns">
   <button class="rec" id="recstart">● 录 制</button>
   <button class="recstop" id="recstop">■ 停止录制</button>
  </div>
  <div id="rmsg"><span class="rec-dot" id="rdot"></span><span id="rtext">未录制</span></div>
  <div id="rpath"></div>
  <div class="r" style="margin-top:6px"><span>话题 / 大小</span><span id="rstat">--</span></div>
 </div>
 <div class="box"><h2>A3D 24 相位势场</h2>
  <canvas id="pol" style="height:280px"></canvas>
  <div class="r"><span>theta / vR / dist</span><span id="pth">--</span></div>
 </div>
 <div class="box"><h2>A3DE 状态机</h2>
  <div class="r"><span>state</span><span class="big" id="pst">--</span></div>
  <div class="r"><span>状态串</span><span id="praw" style="font-size:11px">--</span></div>
  <div class="r"><span>ENU 位姿 / GNSS 修正</span><span id="podom" style="font-size:11px">--</span></div>
  <div class="r"><span>GNSS 解 / 卫星</span><span id="gfix">--</span></div>
  <div class="r"><span>HDOP / 经纬度</span><span id="ghdop">--</span></div>
 </div>
</div>

<div class="maps">
 <div class="mapcol" style="flex:2 1 0">
  <div class="viewbar">
   <b style="color:#e6edf3">GNSS 导航图</b><span id="navinfo">等待定位…</span>
   <button class="b" id="btnpick" title="按下后在导航图上点一下选目标">🎯 手动指定导航点</button>
   <input id="glat" placeholder="目标纬度"><input id="glon" placeholder="目标经度">
   <button class="b" id="btngoto">➤ 前往目标</button><span id="gotomsg"></span>
  </div>
  <canvas id="gn" style="height:420px"></canvas>
  <div id="navhint" class="hint"></div>
 </div>
 <div class="mapcol" style="flex:1 1 0">
  <div class="viewbar">
   <b style="color:#e6edf3">2.5D localmap 俯视</b><span id="lminfo">等待点云…</span>
  </div>
  <canvas id="lm" style="height:420px"></canvas>
  <div id="lmhint" class="hint"></div>
 </div>
</div>
</div>
<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);
let PD=null, GOAL=null, LAST_OD={};
const pol=$('pol'), pg=pol.getContext('2d'), gn=$('gn'), gg=gn.getContext('2d');
const lmc=$('lm'), lg=lmc.getContext('2d');

function drawPolar(){
  const W=pol.clientWidth,H=pol.clientHeight;
  if(pol.width!==W||pol.height!==H){pol.width=W;pol.height=H;}
  pg.clearRect(0,0,W,H);
  const cx=W/2, cy=H/2, R=Math.min(W,H)*0.42;
  pg.strokeStyle='#2a313a'; pg.lineWidth=1;
  // 三条圆环 = h（扇区级自由空间）0.33 / 0.67 / 1.00，固定刻度
  pg.fillStyle='#6e7681'; pg.font='11px sans-serif';
  for(let r=1;r<=3;r++){
    pg.beginPath();pg.arc(cx,cy,R*r/3,0,6.3);pg.stroke();
    pg.fillText((r/3).toFixed(2), cx+R*r/3+3, cy-2);
  }
  if(!PD||!PD.sectors||!PD.sectors.length) return;
  // 半径 ∝ h_i 本身（0…1），**不要**按当帧最大值归一化 —— 那样每帧比例尺都在变，
  // 看起来像"尺度不对"：明明 24 个扇区都很通畅，也会被画成一根满格 + 一堆小条。
  const step=2*Math.PI/24;
  for(let i=0;i<24;i++){
    const v=Math.max(0,Math.min(1,PD.sectors[i])), a=-Math.PI/2+i*step;
    pg.strokeStyle=PD.sectors[i]<0.15?'#f85149':(v>0.5?'#3fb950':'#d29922');
    pg.lineWidth=Math.max(3,W/60);
    pg.beginPath();pg.moveTo(cx,cy);pg.lineTo(cx+Math.cos(a)*R*v, cy+Math.sin(a)*R*v);pg.stroke();
  }
  pg.strokeStyle='#58a6ff'; pg.lineWidth=3; pg.beginPath(); pg.moveTo(cx,cy);
  pg.lineTo(cx, cy-R*0.85); pg.stroke();
  pg.fillStyle='#58a6ff'; pg.beginPath(); pg.arc(cx,cy,4,0,6.3); pg.fill();
}


/** ?demo=1 用的假高度图：西边平地下沉、中间一个 1.2 m 的凸台、东边升起 0.8 m。
 *  纯粹为了让"没有板子也能看界面 / 截图按像素验证色标"这件事成立。 */
function demoLocalmap(){
  const n=121, res=0.2;
  const data=new Int16Array(n*n).fill(LM_EMPTY);
  for(let r=0;r<n;r++){
    for(let c=0;c<n;c++){
      const x=(c-n*0.5)*res, y=(r-n*0.5)*res;
      if(Math.hypot(x,y)>11.5) continue;
      let z=0;
      if(x<-4) z=-0.6;                                  // 西侧低地
      else if(x>6) z=0.8;                               // 东侧台阶
      if(Math.hypot(x-2,y-3) < 2.5) z=1.2;              // 凸台
      data[r*n+c]=Math.round(z*1000);
    }
  }
  LM={w:n,h:n,res,ox:0,oy:0,zmin:-0.6,zmax:1.2,cx:0,cy:0,version:-1,
      pts:n*n, cells:n*n, alpha:0.35, smooth:5, stat:'p35', data};
  drawLocalmap();
}

// ---- 2.5D localmap 俯视（按高程着色）---------------------------------------
// 数据：板端点云（V3 用 --cloud-topic /a3d/local_map）经 PC 端栅格化成
// int16 mm 高度图，每格取最大 z，空格 = LM_EMPTY。**不追求和 RViz2 一样**：
// 只要能一眼看出"哪高哪低、哪儿有台阶/障碍"就够，所以没做插值、没做占位膨胀。
const LM_EMPTY=-32768;
let LM=null, LMOFF=null;
const LMAP=(()=>{                       // 256 级色标：低=蓝 → 青 → 绿 → 黄 → 红=高
  const a=[];
  const stops=[[0,  40, 90,220],[0.28, 0,180,200],[0.5, 60,200, 80],
               [0.75,240,210, 40],[1, 230, 60, 40]];
  for(let i=0;i<256;i++){
    const t=i/255;
    let k=0; while(k<stops.length-2 && t>stops[k+1][0]) k++;
    const s0=stops[k], s1=stops[k+1];
    const w=(t-s0[0])/Math.max(1e-6,(s1[0]-s0[0]));
    a.push([Math.round(s0[1]+(s1[1]-s0[1])*w),
            Math.round(s0[2]+(s1[2]-s0[2])*w),
            Math.round(s0[3]+(s1[3]-s0[3])*w)]);
  }
  return a;
})();

async function pullLocalmap(){
  if(DEMO) return;
  try{
    const meta=await (await fetch('/localmap2d?t='+Date.now())).json();
    if(!meta||!meta.w||!meta.h){$('lminfo').textContent='等待点云…';return;}
    if(LM && meta.version===LM.version && LM.data){drawLocalmap();return;}
    const buf=await (await fetch('/localmap2d.bin?t='+Date.now())).arrayBuffer();
    const d=new Int16Array(buf);
    if(d.length!==meta.w*meta.h) return;
    LM={...meta, data:d};
    drawLocalmap();
  }catch(e){}
}

function drawLocalmap(){
  const W=lmc.clientWidth, H=lmc.clientHeight;
  if(!W||!H) return;
  if(lmc.width!==W||lmc.height!==H){lmc.width=W;lmc.height=H;}
  lg.clearRect(0,0,W,H);
  if(!LM||!LM.data){$('lminfo').textContent='等待点云…';return;}
  const n=LM.w, m=LM.h;
  if(!LMOFF||LMOFF.width!==n||LMOFF.height!==m){
    LMOFF=document.createElement('canvas'); LMOFF.width=n; LMOFF.height=m;
  }
  const oc=LMOFF.getContext('2d');
  const img=oc.createImageData(n,m), px=img.data;
  const z0=LM.zmin, span=Math.max(0.2, LM.zmax-LM.zmin);
  let filled=0;
  for(let i=0;i<n*m;i++){
    const v=LM.data[i], o=i*4;
    if(v===LM_EMPTY){px[o]=8;px[o+1]=11;px[o+2]=15;px[o+3]=255;continue;}
    filled++;
    let t=(v/1000-z0)/span; t=t<0?0:(t>1?1:t);
    const c=LMAP[(t*255)|0];
    px[o]=c[0]; px[o+1]=c[1]; px[o+2]=c[2]; px[o+3]=255;
  }
  oc.putImageData(img,0,0);
  // 等比放进画布，行 0 = 最南边 → 画的时候翻 y
  const side=Math.min(W,H)*0.9, s=side/n;
  lg.save();
  lg.imageSmoothingEnabled=false;
  lg.translate(W/2,H/2); lg.scale(1,-1);
  lg.drawImage(LMOFF, -side/2, -side/2, side, side);
  lg.restore();
  // 5 m 网格 + 中心十字（视窗中心 = 当前 localmap 窗口中心 ≈ 车的位置）
  const m5=5/LM.res*s;
  lg.strokeStyle='rgba(255,255,255,0.10)'; lg.lineWidth=1;
  for(let k=-10;k<=10;k++){
    const x=W/2+k*m5; if(x>0&&x<W){lg.beginPath();lg.moveTo(x,H/2-side/2);lg.lineTo(x,H/2+side/2);lg.stroke();}
    const y=H/2+k*m5; if(y>0&&y<H){lg.beginPath();lg.moveTo(W/2-side/2,y);lg.lineTo(W/2+side/2,y);lg.stroke();}
  }
  lg.strokeStyle='#58a6ff'; lg.lineWidth=1.5;
  lg.beginPath(); lg.moveTo(W/2-7,H/2); lg.lineTo(W/2+7,H/2);
  lg.moveTo(W/2,H/2-7); lg.lineTo(W/2,H/2+7); lg.stroke();
  // 比例尺（右下角 5 m）
  const bx=W-12-5/LM.res*s, by=H-14;
  lg.strokeStyle='#8b949e'; lg.lineWidth=2;
  lg.beginPath(); lg.moveTo(bx,by); lg.lineTo(bx+5/LM.res*s,by); lg.stroke();
  lg.fillStyle='#8b949e'; lg.font='11px sans-serif'; lg.fillText('5 m', bx+2, by-4);
  // 色标（左上角，竖条）
  const gx=10, gy=12, gw=10, gh=Math.min(120,H*0.3);
  for(let i=0;i<gh;i++){
    const c=LMAP[(255*(1-i/(gh-1)))|0];
    lg.fillStyle=`rgb(${c[0]},${c[1]},${c[2]})`;
    lg.fillRect(gx, gy+i, gw, 1);
  }
  lg.strokeStyle='#2a313a'; lg.strokeRect(gx, gy, gw, gh);
  lg.fillStyle='#8b949e'; lg.font='11px sans-serif';
  lg.fillText(LM.zmax.toFixed(1)+'m', gx+gw+4, gy+9);
  lg.fillText(LM.zmin.toFixed(1)+'m', gx+gw+4, gy+gh);
  $('lminfo').textContent=`${n}×${m} 格 · ${LM.res.toFixed(2)} m · 填 ${filled} 格`
    +(LM.cells!==undefined&&LM.cells!==null?`（融合 ${LM.cells}）`:'');
  const h=$('lmhint');
  if(h){
    const sm=(LM.smooth===undefined||LM.smooth===null||LM.smooth<3)
      ?'无邻域平滑':`${LM.smooth}×${LM.smooth} 邻域加权`;
    const al=(LM.alpha===undefined||LM.alpha===null)?'--':LM.alpha.toFixed(2);
    h.textContent=`高程 ${LM.zmin.toFixed(2)}…${LM.zmax.toFixed(2)} m · `
      +`每格 ${LM.stat||'p35'} · ${sm} · 时序 α ${al}（与旧图加权平均） · `
      +`视窗 ±${(n*LM.res/2).toFixed(0)} m`;
  }
}

// ---- GNSS 导航图 ---------------------------------------------------------
// 坐标系：x = 东，y = 北（北朝上的地理图）。板端 /a3d/status 的 yaw 是
// 「图坐标系」下的角度（x 轴向东、逆时针），屏幕系 y 向下 → 画的时候要取负。
const TAU=Math.PI*2;
const wrapA=a=>{a=(a+Math.PI)%TAU; if(a<0)a+=TAU; return a-Math.PI;};
const NAV={az:null,      // 板端朝向（数学角，rad，图坐标系）
           cog:null,     // 航迹角（数学角：atan2(北,东)）
           off:0,        // 帧旋转差 = yaw − 航迹角（板端 initial_psi 没标定时不为 0）
           n:0,          // 已采纳的航迹样本数
           ref:null};    // 直线段采样参考 {lat,lon,yaw,t}
let NAVVIEW=null;        // 上一帧的几何，点击取点用同一套（保证"点哪打哪"）
let PICK=null;           // 'arm' = 等待点击 | null
let PICKV=null;          // 光标预览的 [lat,lon]
let PENDING=null;        // 已点但还没被板端确认的目标

// 米/度：纬向 k，经向 k·cos(lat)。**kc 是纯余弦**（和老代码一致），
// 所有东西向换算都必须写成 *k*kc —— 写成 kc=k*cos 会让经向尺度虚高 1.1e5 倍。
function geoK(lat0){
  const k=Math.PI/180*6378137;
  return [k, Math.cos(lat0*Math.PI/180)];
}

/** 用最近一段 ≥1 m 的直线位移估"板端 yaw 与真实航迹角"的差（帧旋转补偿）。
 *  只当显示用：板端 gnss_psi_auto 标定完之后这个差会自己回到 0。
 *  拐弯超过 30°、或位移不足 1 m 的段不采样（方向不可比）。 */
function updateHeading(){
  const tr=(PD&&PD.trail)||[], od=LAST_OD||{};
  const yaw=(od.yaw===null||od.yaw===undefined)?null:Number(od.yaw);
  if(!tr.length||yaw===null) return;
  const cur=tr[tr.length-1], now=Date.now()/1000;
  NAV.az=yaw;
  if(!NAV.ref){NAV.ref={lat:cur[0],lon:cur[1],yaw:yaw,t:now};return;}
  const r=NAV.ref, [k,kc]=geoK(r.lat);
  const dE=(cur[1]-r.lon)*kc*k, dN=(cur[0]-r.lat)*k;
  const dist=Math.hypot(dE,dN), turn=Math.abs(wrapA(yaw-r.yaw));
  if(turn>Math.PI/6 || now-r.t>30){NAV.ref={lat:cur[0],lon:cur[1],yaw:yaw,t:now};return;}
  if(dist<1.0) return;
  NAV.cog=Math.atan2(dN,dE);
  if(NAV.cog!==null){
    const off=wrapA(yaw-NAV.cog);
    NAV.off=(NAV.n===0)?off:wrapA(NAV.off+0.4*wrapA(off-NAV.off));
    NAV.n++;
  }
  NAV.ref={lat:cur[0],lon:cur[1],yaw:yaw,t:now};
}

/** 画机器人：箭头指向朝向（已按航迹角补偿帧旋转）+ 一条虚线航迹角。 */
function drawRobot(T,x,y){
  const m=T(x,y);
  const az=(NAV.az===null)?null:wrapA(NAV.az-NAV.off);   // 补偿后的图系角度
  const cog=NAV.cog;
  if(cog!==null){                                        // 航迹角（实测）
    const L=34, c=-cog;                                  // 数学角 → 屏幕角
    gg.save(); gg.setLineDash([4,4]); gg.strokeStyle='#2ea043';
    gg.lineWidth=1.5; gg.beginPath(); gg.moveTo(m[0],m[1]);
    gg.lineTo(m[0]+Math.cos(c)*L, m[1]+Math.sin(c)*L); gg.stroke(); gg.restore();
  }
  if(az===null){                                         // 朝向未知：只画点
    gg.fillStyle='#58a6ff'; gg.beginPath(); gg.arc(m[0],m[1],6,0,TAU); gg.fill();
    return;
  }
  const s=-az, cs=Math.cos(s), sn=Math.sin(s);
  const L=17, Wd=8.5;                                    // 箭头长/半宽
  const tip=[m[0]+cs*L, m[1]+sn*L];
  const bk=[m[0]-cs*L*0.6, m[1]-sn*L*0.6];
  const lf=[bk[0]-sn*Wd, bk[1]+cs*Wd], rg=[bk[0]+sn*Wd, bk[1]-cs*Wd];
  gg.fillStyle='#58a6ff';
  gg.beginPath(); gg.moveTo(tip[0],tip[1]); gg.lineTo(lf[0],lf[1]);
  gg.lineTo(rg[0],rg[1]); gg.closePath(); gg.fill();
  gg.fillStyle='#0f1216'; gg.beginPath(); gg.arc(m[0],m[1],2.5,0,TAU); gg.fill();
}

function drawNav(){
  const W=gn.clientWidth,H=gn.clientHeight;
  if(gn.width!==W||gn.height!==H){gn.width=W;gn.height=H;}
  gg.clearRect(0,0,W,H); NAVVIEW=null;
  const tr=(PD&&PD.trail)||[];
  // 原点用**第一个 fix**（= 板端 ENU 原点），不用 trail[0]：清空导航图会清 trail
  const org=(PD&&(PD.origin||PD.trail&&PD.trail[0]))||null;
  if(!tr.length||!org){$('navinfo').textContent='等待 GNSS 定位…';return;}
  const lat0=org[0], lon0=org[1], [k,kc]=geoK(lat0);
  const toXY=p=>[(p[1]-lon0)*k*kc,(p[0]-lat0)*k];
  const curXY=toXY(tr[tr.length-1]);
  const M=tr.map(toXY).concat([curXY]);
  if(GOAL) M.push(toXY(GOAL));
  if(PENDING) M.push(toXY(PENDING));
  if(PICKV) M.push(toXY(PICKV));
  let mnx=1e9,mxx=-1e9,mny=1e9,mxy=-1e9;
  M.forEach(p=>{mnx=Math.min(mnx,p[0]);mxx=Math.max(mxx,p[0]);mny=Math.min(mny,p[1]);mxy=Math.max(mxy,p[1]);});
  const span=Math.max(4,mxx-mnx,mxy-mny)+6, sc=Math.min(W,H)/span;
  const cx=(mnx+mxx)/2, cy=(mny+mxy)/2;
  const T=(x,y)=>[W/2+(x-cx)*sc, H/2-(y-cy)*sc];
  NAVVIEW={T,sc,cx,cy,lat0,lon0,k,kc,W,H};
  gg.strokeStyle='#1e242c';
  for(let g0=-10;g0<=10;g0++){const p=T(cx+g0*2,cy);gg.beginPath();gg.moveTo(p[0],0);gg.lineTo(p[0],H);gg.stroke();
    const q=T(cx,cy+g0*2);gg.beginPath();gg.moveTo(0,q[1]);gg.lineTo(W,q[1]);gg.stroke();}
  gg.strokeStyle='#3fb950'; gg.lineWidth=2; gg.beginPath();
  tr.forEach((p,i)=>{const m=T(...toXY(p)); i?gg.lineTo(m[0],m[1]):gg.moveTo(m[0],m[1]);});
  gg.stroke();
  if(GOAL){const m=T(...toXY(GOAL));
    gg.fillStyle='#f0b132';gg.beginPath();gg.arc(m[0],m[1],6,0,TAU);gg.fill();
    gg.strokeStyle='#f0b132';gg.beginPath();gg.arc(m[0],m[1],11,0,TAU);gg.stroke();
    gg.fillStyle='#f0b132'; gg.font='11px sans-serif';
    gg.fillText('目标', m[0]+13, m[1]-12);}
  if(PENDING && !GOAL){const m=T(...toXY(PENDING));   // 已点、还没确认
    gg.strokeStyle='#f0b132'; gg.setLineDash([3,3]); gg.lineWidth=2;
    gg.beginPath(); gg.arc(m[0],m[1],9,0,TAU); gg.stroke(); gg.setLineDash([]);}
  if(PICKV){const m=T(...toXY(PICKV));                 // 光标预览十字
    gg.strokeStyle='#f0b132'; gg.lineWidth=1;
    gg.beginPath(); gg.moveTo(m[0]-12,m[1]); gg.lineTo(m[0]+12,m[1]);
    gg.moveTo(m[0],m[1]-12); gg.lineTo(m[0],m[1]+12); gg.stroke();}
  drawRobot(T, curXY[0], curXY[1]);
  const cur=tr[tr.length-1];
  $('navinfo').textContent=`当前 ${cur[0].toFixed(6)}, ${cur[1].toFixed(6)} · 轨迹 ${tr.length} 点`;
  drawNavHint();
}

/** 导航图下方那行：朝向 / 航迹角 / 帧旋转差（差大了要人看着办）。 */
function drawNavHint(){
  const h=$('navhint'); if(!h) return;
  if(PICK) return;                       // 选点模式下这行由 mousemove 写
  if(NAV.az===null){h.textContent='朝向未知（板端还没推 yaw）';return;}
  const fmt=v=>(v>=0?'+':'')+v.toFixed(0)+'°';
  const d=wrapA(NAV.off);
  const parts=[`朝向 ${fmt(wrapA(NAV.az-NAV.off)*180/Math.PI)}`];
  if(NAV.cog!==null) parts.push(`航迹角 ${fmt(NAV.cog*180/Math.PI)}`);
  if(NAV.n>0){
    parts.push(`帧旋转差 ${fmt(d*180/Math.PI)} 已补偿`);
    if(Math.abs(d)>Math.PI/9) parts.push('initial_psi 可能没标定');
  }
  h.textContent=parts.join(' · ');
}

/** 画布像素 → 经纬度（纯函数，和 drawNav 用同一套几何 → "点哪打哪"）。
 *  T(x,y)=[W/2+(x-cx)*sc, H/2-(y-cy)*sc]，这里就是它的逆。 */
function llFromPx(px,py,view){
  if(!view) return null;
  const {sc,cx,cy,lat0,lon0,k,kc,W,H}=view;
  if(!sc||!isFinite(sc)) return null;
  const x=cx+(px-W/2)/sc, y=cy-(py-H/2)/sc;        // 米（东，北）
  const lat=lat0+y/k, lon=lon0+x/(k*kc);
  if(!isFinite(lat)||!isFinite(lon)||Math.abs(lat)>90||Math.abs(lon)>180) return null;
  return [lat,lon];
}

/** 鼠标事件 → 画布像素 → 经纬度（CSS 尺寸和 canvas 位图尺寸可能不同，要换算）。 */
function pxToLatLon(ev){
  if(!NAVVIEW) return null;
  const r=gn.getBoundingClientRect();
  if(!r.width||!r.height) return null;
  return llFromPx((ev.clientX-r.left)*(gn.width/r.width),
                  (ev.clientY-r.top)*(gn.height/r.height), NAVVIEW);
}

/** 重置导航图上的所有"旧坐标系"痕迹（清图 = 复位重启后必须做）。 */
function clearNavDisplay(msg){
  GOAL=null; PENDING=null; PICKV=null; PICK=null;
  NAV.az=null; NAV.cog=null; NAV.off=0; NAV.n=0; NAV.ref=null;
  if(PD){PD.trail=[];PD.origin=null;}
  $('btnpick').classList.remove('on');
  gn.classList.remove('pick');
  $('navhint').textContent=msg||'';
  drawNav();
}

async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const p=d.state||{}, c=p.chassis||{};
    $('dot').className='dot'+(d.online?' on':'');
    $('conn').textContent=d.online?'在线':'等板子状态';
    $('board').textContent=d.board||'--';
    $('upd').textContent=d.age_s===null?'--':d.age_s+' s 前';
    $('cs').textContent=(c.state===undefined?'--':'state='+c.state)+' / '+n(c.yaw,1)+'°';
    // ROSBAG 录制状态（板子随 /push 一起推上来）
    const bg=p.bag||{};
    const dot=$('rdot'), rt=$('rtext');
    if(bg.running){
      const d=Math.floor(bg.duration_s||0);
      const mm=String(Math.floor(d/60)).padStart(2,'0'), ss=String(d%60).padStart(2,'0');
      dot.className='rec-dot on';
      rt.textContent='录制中 '+mm+':'+ss;
      $('recstart').disabled=true; $('recstop').disabled=false;
    }else{
      dot.className='rec-dot';
      rt.textContent='未录制';
      $('recstart').disabled=false; $('recstop').disabled=true;
    }
    $('rstat').textContent=(bg.topics&&bg.topics.length?bg.topics.length+' 个话题':'--')
      +' / '+(bg.size_mb!==undefined?bg.size_mb.toFixed(1)+' MB':'--');
    if(bg.dir&&!$('rpath').textContent){$('rpath').textContent='📁 '+bg.dir;}
    const ms=p.mission||{}, st=$('mstate');
    const g=ms.goal;
    const gt=(g&&g.length===2)?('目标 ('+g[0].toFixed(1)+', '+g[1].toFixed(1)+') m'):'未设目标';
    if(ms.estop){st.textContent='已停止（停机闩锁中）';st.className='halt';}
    else{st.textContent='运行中 · '+gt;st.className='run';}
    const errs=(p.errs||[]).filter(Boolean);
    $('warn').style.display=errs.length?'block':'none';
    $('warn').textContent=errs.join(' · ');
  }catch(e){$('dot').className='dot';$('conn').textContent='与本地服务断开';}
}

async function pullPanel(){
  if(DEMO) return;                              // demo 模式用假数据，别被真实/空数据覆盖
  try{
    const d=await (await fetch('/panel_data?t='+Date.now())).json();
    PD=d;
    $('pth').textContent=(d.theta!==undefined?(d.theta*180/Math.PI).toFixed(0):'--')+'° / '+
      n(d.vratio,2)+' / '+n(d.dist,1)+' m';
    const st=(d.state||'').match(/state=([A-Z_]+)/);
    $('pst').textContent=st?st[1]:(d.state?'—':'--');
    $('pst').className='big '+((st&&st[1]==='NAVIGATE')?'ok':((st&&st[1]==='STALLED')?'warnc':''));
    $('praw').textContent=(d.state||'--').slice(0,80);
    // 板端 ENU 位姿 + GNSS 修正健康度（0.2 Hz 均值观测，见 enu_kf.windowed_gnss）
    const od=d.odom||{};
    LAST_OD=od;                 // 导航图上要画朝向（yaw），见 updateHeading()
    updateHeading();
    if(od.x===undefined||od.x===null){$('podom').textContent='--';}
    else{
      const d2=(od.gnss_d2===undefined||od.gnss_d2===null)?null:od.gnss_d2;
      let txt='x '+n(od.x,2)+', y '+n(od.y,2)+' m / '+n((od.yaw||0)*180/Math.PI,1)+'°';
      txt+=' · d2 '+(d2===null?'--':(d2>13.8?'✘ '+n(d2,1):n(d2,1)));
      if(od.odom_scale!==undefined&&od.odom_scale!==null) txt+=' · scale '+n(od.odom_scale,2);
      if(od.gnss_mode) txt+=' · '+(od.gnss_mode==='delta'?'增量':'绝对');
      $('podom').textContent=txt;
      $('podom').className=(d2!==null&&d2>13.8)?'bad':'';
    }
    const g=d.gnss||{};
    $('gfix').textContent=(g.fix>0?'✔ '+g.fix:'✘ 无解')+' / '+(g.sats??'--')+' 颗';
    $('gfix').className=(g.fix>0?'ok':'bad');
    $('ghdop').textContent=(g.hdop!==null&&g.hdop!==undefined?g.hdop.toFixed(1):'--')+' · '+
      (d.gps?(d.gps[0].toFixed(5)+', '+d.gps[1].toFixed(5)):'无定位')+
      (d.gps_rej?(' · 跳变拒收 '+d.gps_rej):'');
    drawPolar(); drawNav();
  }catch(e){}
}

$('stop').onclick=async()=>{
  const b=$('stop'), m=$('stopmsg');
  b.disabled=true; m.className=''; m.textContent='发送中…';
  try{
    const r=await (await fetch('/estop',{method:'POST'})).json();
    if(r.ok){m.className='ok';m.textContent='✔ 已停机 '+new Date().toLocaleTimeString()+
      ' '+((r.reply&&r.reply.join(' '))||'');}
    else{m.className='bad';m.textContent='✘ '+(r.error||'失败');}
  }catch(e){m.className='bad';m.textContent='✘ '+e;}
  b.disabled=false;
  tick();
};
// ---- 任务手动启停：转给板子 /mission?action=start|stop ----
async function mission(action){
  const m=$('mmsg'), a=$('mstart'), b=$('mstop');
  m.className=''; m.textContent=(action==='start'?'启动中…':'停止中…');
  a.disabled=true; b.disabled=true;
  try{
    const r=await (await fetch('/mission?action='+action,{method:'POST'})).json();
    if(r.ok){m.className='ok';
      m.textContent='✔ '+(r.msg||(action==='start'?'已启动':'已停止'))
        +' · '+new Date().toLocaleTimeString();}
    else{m.className='bad';m.textContent='✘ '+(r.error||'失败');}
  }catch(e){m.className='bad';m.textContent='✘ '+e;}
  a.disabled=false; b.disabled=false;
  tick();
}
$('mstart').onclick=()=>mission('start');
$('mstop').onclick=()=>mission('stop');
// ---- ROSBAG 录制 ----
async function record(action){
  const m=$('rmsg'), a=$('recstart'), b=$('recstop');
  a.disabled=true; b.disabled=true;
  m.className=''; m.textContent=(action==='start'?'正在启动录制…':'正在停止并写入元数据…');
  try{
    const r=await (await fetch('/record?action='+action,{method:'POST'})).json();
    if(r.ok){m.className='ok';m.textContent='✔ '+(r.msg||'ok');}
    else{m.className='bad';m.textContent='✘ '+(r.error||r.msg||'失败');}
    if(r.dir){$('rpath').textContent='📁 '+r.dir;}
  }catch(e){m.className='bad';m.textContent='✘ '+e;}
  a.disabled=false; b.disabled=false;
  tick();
}
// ---- 清空 local-map（搬运后防幽灵障碍）----
$('mapclear').onclick=async()=>{
  const m=$('mmsg2'), b=$('mapclear');
  if(!confirm('确认清空板端 local-map？\n\n'
    +'V3 的图在 a3d_e_node 进程里，没有「只清一部分」的接口，所以这个按钮 = 复位：\n'
    +'· 重启 A3D-E + 里程计（约 12 s 后才好重新给目标）\n'
    +'· ENU 原点 / odom / 朝向基准全部重来，旧目标作废\n'
    +'· 导航图上的轨迹、目标、朝向补偿一起清掉\n\n'
    +'⚠ 正在录的 bag 不受影响。搬运/挪车后一定要点。')) return;
  b.disabled=true; m.className=''; m.textContent='正在复位（板端要杀两个进程，最多 10 s）…';
  try{
    const r=await (await fetch('/map/clear',{method:'POST'})).json();
    if(r.ok){m.className='ok';
      m.textContent='✔ '+(r.msg||'已复位')
        +' · '+new Date().toLocaleTimeString();
      // 复位 = 重启 a3d_e_node + a3d_odom：ENU 原点 / odom / 朝向基准全部重来，
      // 旧的轨迹线、旧目标、朝向补偿值一起作废（否则新旧坐标系混在图上）。
      clearNavDisplay('🗑 已复位：轨迹与目标已清空，朝向基准已重置（等台 A3D-E 起来后重新指定导航点）');}
    else{m.className='bad';m.textContent='✘ '+(r.msg||r.error||'失败')
      +(r.reason?'（'+r.reason+'）':'');}
  }catch(e){m.className='bad';m.textContent='✘ '+e;}
  b.disabled=false;
};
$('recstart').onclick=()=>record('start');
$('recstop').onclick=()=>record('stop');
// ---- 下发目标（经纬度输入框 和 导航图点选 共用这一条路径）----
async function gotoLL(lat, lon, src){
  $('gotomsg').textContent='下发中…（板子在等 A3D 确认，最多几秒）';
  try{
    const r=await (await fetch(`/goto?lat=${lat}&lon=${lon}`,{method:'POST'})).json();
    // 板子现在回 confirmed：只有 A3D 回显了同样的目标才算真的接上了
    if(r.ok&&r.confirmed!==false){
      GOAL=[lat,lon]; PENDING=null;
      $('gotomsg').textContent='✔ '+(r.msg||('已下发 '+JSON.stringify(r.target_m||'')))
        +' · '+lat.toFixed(6)+', '+lon.toFixed(6);
      $('glat').value=lat.toFixed(6); $('glon').value=lon.toFixed(6);
      if(src==='pick') setPick(false);        // 选完就退出选点模式
      drawNav();
    }else if(r.ok){
      $('gotomsg').textContent='⚠ '+(r.msg||'已发送但 A3D 未确认');
    }else{
      $('gotomsg').textContent='✘ '+(r.error||r.msg||'失败');
    }
  }catch(e){$('gotomsg').textContent='✘ '+e;}
  drawNav();
}
$('btngoto').onclick=()=>{
  const lat=parseFloat($('glat').value), lon=parseFloat($('glon').value);
  if(isNaN(lat)||isNaN(lon)){$('gotomsg').textContent='请输入经纬度';return;}
  gotoLL(lat, lon, 'input');
};

// ---- 手动指定导航点：按下 → 在导航图上点一下 → 直接下发 ----
function setPick(on){
  PICK=on?'arm':null; PICKV=null;
  $('btnpick').classList.toggle('on', !!on);
  gn.classList.toggle('pick', !!on);
  if(on){
    $('gotomsg').textContent='';
    $('navhint').textContent='点导航图选目标（Esc 或再按一次按钮取消）';
  }else{ drawNavHint(); }
  drawNav();
}
$('btnpick').onclick=()=>setPick(!PICK);
gn.addEventListener('click', ev=>{
  if(!PICK) return;
  const ll=pxToLatLon(ev);
  if(!ll){$('navhint').textContent='这一下没落在图里，再点一次';return;}
  PENDING=ll; PICKV=null; drawNav();
  gotoLL(ll[0], ll[1], 'pick');
});
gn.addEventListener('mousemove', ev=>{
  if(!PICK) return;
  const ll=pxToLatLon(ev);
  PICKV=ll;
  if(ll) $('navhint').textContent='目标 '+ll[0].toFixed(6)+', '+ll[1].toFixed(6)
    +'（点击确认，Esc 取消）';
  drawNav();
});
gn.addEventListener('mouseleave', ()=>{if(PICK){PICKV=null;drawNav();}});
document.addEventListener('keydown', e=>{if(e.key==='Escape'&&PICK) setPick(false);});

// ---- 自测（只有 ?selftest=1 才跑）：把几何/朝向约定变成可断言的，方便无人值守验证
//      结果写进 <title> 和页面里的 <pre id="st">，headless 抓 DOM 就能判。
function selftest(){
  const R=[], t=(name,ok,extra)=>{R.push((ok?'PASS':'FAIL')+' '+name
    +(extra!==undefined?' ('+extra+')':''));};
  // 1) 角度归一化
  t('wrapA(0)=0', Math.abs(wrapA(0))<1e-12);
  t('wrapA(3π)=±π', Math.abs(Math.abs(wrapA(3*Math.PI))-Math.PI)<1e-9, wrapA(3*Math.PI).toFixed(4));
  t('wrapA(-190°)=+170°', Math.abs(wrapA(-190*Math.PI/180)-170*Math.PI/180)<1e-9);
  // 2) 像素 → 经纬度 → 米 往返（这是"点哪打哪"的核心）
  const lat0=34.0294693, lon0=108.7615000, [k,kc]=geoK(lat0);
  const view={sc:20, cx:0, cy:0, lat0, lon0, k, kc, W:800, H:420};
  const px=500.5, py=290.25;      // 中心 (400,210) 的右下方 → 东南
  const ll=llFromPx(px,py,view);
  const ex=view.cx+(px-view.W/2)/view.sc, ny=view.cy-(py-view.H/2)/view.sc;
  const bx=(ll[1]-lon0)*k*kc, by=(ll[0]-lat0)*k;
  const err=Math.hypot(bx-ex, by-ny);
  t('px→经纬→米 往返 <1cm', err<0.01, err.toExponential(2)+' m');
  t('取点方向：右侧=东', ll[1]>lon0);
  t('取点方向：下方=南', ll[0]<lat0);
  // 3) 屏幕角约定（drawRobot 里是 s=-az，y 轴向下）
  const sAng=az=>-az;
  t('az=0°(东) 指屏幕右', Math.abs(Math.cos(sAng(0))-1)<1e-12 && Math.abs(Math.sin(sAng(0)))<1e-12);
  t('az=+90°(北) 指屏幕上', Math.abs(Math.sin(sAng(Math.PI/2))+1)<1e-12);
  t('az=-90°(南) 指屏幕下', Math.abs(Math.sin(sAng(-Math.PI/2))-1)<1e-12);
  // 4) 帧旋转补偿：补偿后的朝向必须等于航迹角
  for(const [yd,cgd] of [[167,0],[0,167],[-105,45],[30,-150]]){
    const yaw=yd*Math.PI/180, cog=cgd*Math.PI/180, off=wrapA(yaw-cog);
    t(`补偿后朝向=航迹角 (yaw ${yd}°, cog ${cgd}°)`,
      Math.abs(wrapA(yaw-off-cog))<1e-12);
  }
  // 5) 事件路径（含 CSS→位图像素换算）
  NAVVIEW=view;
  const rect=gn.getBoundingClientRect();
  const ev={clientX:rect.left+px*(rect.width/gn.width),
            clientY:rect.top+py*(rect.height/gn.height)};
  const ll2=pxToLatLon(ev);
  const err2=(ll2&&ll)?Math.hypot((ll2[0]-ll[0])*k,(ll2[1]-ll[1])*k*kc):1e9;
  t('事件→经纬 与 纯函数一致 <1cm', err2<0.01, err2.toExponential(2)+' m');
  NAVVIEW=null;
  // 6) 选点按钮的界面状态
  setPick(true);
  t('#btnpick 高亮', $('btnpick').classList.contains('on'));
  t('canvas 十字光标', gn.classList.contains('pick'));
  setPick(false);
  t('取消后恢复', !$('btnpick').classList.contains('on') && !gn.classList.contains('pick'));
  // 7) 页面元素齐不齐
  ['btnpick','navhint','gn','glat','glon'].forEach(id=>t('存在 #'+id, !!$(id)));
  // 8) 清图后导航图必须真的空（不能让旧轨迹在刷新后回来）
  clearNavDisplay('selftest');
  t('清图后 GOAL/轨迹为空', GOAL===null && NAV.off===0 && NAV.n===0);
  // 9) 带数据的整链路：假 trail + 假 yaw 走真 drawNav / updateHeading
  //    场景：车实际向北走了 5 m，但板端 yaw 说"朝东"（= ENU 帧整体转了 90°，
  //    就是 initial_psi 没标定的情形）。PC 应当用航迹角把它补偿回来。
  const lat0s=34.0, lon0s=108.0, [ks,kcs]=geoK(lat0s);
  PANEL_RESET: {
    PD={trail:[[lat0s,lon0s]], origin:[lat0s,lon0s], sectors:[], gnss:{}};
    LAST_OD={}; NAV.ref=null; NAV.n=0; NAV.off=0; NAV.az=null; NAV.cog=null;
    updateHeading();                       // 没 yaw → 不建参考点
    LAST_OD={yaw:0};                       // 板端 yaw = 0（朝东，错的）
    updateHeading();                       // 建参考点
    PD.trail.push([lat0s+5/ks, lon0s]);    // 再向北 5 m
    updateHeading();                       // 位移 5 m 直线 → 采到样本
  }
  t('航迹角 = +90°(向北)', Math.abs(wrapA(NAV.cog-Math.PI/2))<1e-6,
    (NAV.cog*180/Math.PI).toFixed(2)+'°');
  t('帧旋转差 = -90°', Math.abs(wrapA(NAV.off+Math.PI/2))<1e-6,
    (NAV.off*180/Math.PI).toFixed(2)+'°');
  t('补偿后朝向 = 航迹角(北)', Math.abs(wrapA(NAV.az-NAV.off-Math.PI/2))<1e-6,
    ((NAV.az-NAV.off)*180/Math.PI).toFixed(2)+'°');
  drawNav();
  t('drawNav 建立了可点击的视图', !!NAVVIEW && isFinite(NAVVIEW.sc) && NAVVIEW.W>0,
    NAVVIEW?('sc='+NAVVIEW.sc.toFixed(2)+' px/m'):'null');
  // 点"原点正北 5 m"的像素 → 经纬度必须北移 5 m（点哪打哪）
  // 米制换算用**独立算出来的**常数（不借用 NAVVIEW 里的 k/kc），
  // 否则"两边一起错"的 bug 会被自洽性掩盖（geoK 的 kc 定义就踩过这个坑）。
  const kB=Math.PI/180*6378137, kcB=Math.cos(lat0s*Math.PI/180);
  const mp=NAVVIEW.T(0,5), llc=llFromPx(mp[0],mp[1],NAVVIEW);
  const dN=(llc[0]-lat0s)*kB, dE=(llc[1]-lon0s)*kB*kcB;
  t('点正北 5m → 纬度北移 5m', Math.abs(dN-5)<0.05, dN.toFixed(3)+' m');
  t('点正北 5m → 经度不变', Math.abs(dE)<0.05, dE.toFixed(3)+' m');
  // 点"原点正东 4 m" → 东移 4 m（东西向有 cos(lat) 因子，最容易错的一步）
  const mp2=NAVVIEW.T(4,0), ll2b=llFromPx(mp2[0],mp2[1],NAVVIEW);
  const dN2=(ll2b[0]-lat0s)*kB;
  const dE2=(ll2b[1]-lon0s)*kB*kcB;
  t('点正东 4m → 东移 4m', Math.abs(dE2-4)<0.05, dE2.toFixed(3)+' m');
  t('点正东 4m → 纬度不变', Math.abs(dN2)<0.05, dN2.toFixed(3)+' m');
  // 航迹角样本只在"走够 1 m 且没拐弯"时才采
  const n0=NAV.n;
  PD.trail.push([lat0s+5.2/ks, lon0s]);     // 只走 0.2 m
  LAST_OD={yaw:0}; updateHeading();
  t('位移 <1m 不采样', NAV.n===n0, 'n='+NAV.n);
  LAST_OD={yaw:90*Math.PI/180};             // 拐了 90°
  PD.trail.push([lat0s+9/ks, lon0s]);
  updateHeading();
  t('拐弯段不采样', NAV.n===n0, 'n='+NAV.n);
  clearNavDisplay('selftest-end');
  // 10) 2.5D 俯视图：色标方向 + 画到画布上的颜色与高程一致（直接读回像素）
  t('色标低端偏蓝', LMAP[0][2] > LMAP[0][0] + 60, LMAP[0].join(','));
  t('色标高偏红', LMAP[255][0] > LMAP[255][2] + 60, LMAP[255].join(','));
  t('色标中段偏绿', LMAP[128][1] > 150, LMAP[128].join(','));
  demoLocalmap();
  const LW=lmc.clientWidth, LH=lmc.clientHeight;
  t('俯视画布有尺寸', LW>50 && LH>50, LW+'×'+LH);
  // side/n 是"每格多少像素"，世界坐标要乘"每米多少像素"= side/n/res
  const nL=LM.w, side=Math.min(LW,LH)*0.9, sCell=side/nL, sM=sCell/LM.res;
  const px2=(x,y)=>[Math.round(LW/2+x*sM), Math.round(LH/2-y*sM)];
  const pxOf=(x,y)=>{const q=px2(x,y);return lg.getImageData(q[0],q[1],1,1).data;};
  const bump=pxOf(2,3), low=pxOf(-7,0), east=pxOf(8,-6), outside=lg.getImageData(2,2,1,1).data;
  t('凸台(1.2m) 是红的', bump[0]>150 && bump[1]<120, `rgb(${bump[0]},${bump[1]},${bump[2]})`);
  t('西侧低地(-0.6m) 是蓝的', low[2]>120 && low[0]<120, `rgb(${low[0]},${low[1]},${low[2]})`);
  t('东侧台阶(0.8m) 比低地更亮红', east[0]>low[0]+40, `rgb(${east[0]},${east[1]},${east[2]})`);
  t('图外是背景色', outside[0]<30 && outside[1]<30, `rgb(${outside[0]},${outside[1]},${outside[2]})`);
  const mid=lg.getImageData(Math.round(LW/2),Math.round(LH/2),1,1).data;
  t('中心有十字准星(蓝)', mid[2]>150 && mid[0]<150, `rgb(${mid[0]},${mid[1]},${mid[2]})`);
  t('信息行显示格数', /121×121/.test($('lminfo').textContent), $('lminfo').textContent);
  // 假高度图本身：凸台中心 1200mm、低地 -600mm、圆外为空
  t('假高度图 凸台=1200mm', LM.data[(60+15)*nL+(60+10)]===1200, LM.data[(60+15)*nL+(60+10)]);
  t('假高度图 低地=-600mm', LM.data[(60)*nL+(60-30)]===-600, LM.data[(60)*nL+(60-30)]);
  t('假高度图 圆外为空', LM.data[0]===LM_EMPTY, LM.data[0]);
  t('俯视提示行含高程范围', /0\.60|1\.20/.test($('lmhint').textContent), $('lmhint').textContent.slice(0,40));

  // DEBUG 剖面：沿中线从左到右采样，看红蓝到底画在哪
  if(/[?&]dbg=1/.test(location.search)){
    const row=[];
    for(let k=0;k<21;k++){
      const X=Math.round(LW*k/20), d=lg.getImageData(X,Math.round(LH/2),1,1).data;
      row.push(`x${X}:${d[0]},${d[1]},${d[2]}`);
    }
    const off=(()=>{  // 离屏栅格本体（未经缩放/翻转）
      const a=[]; const oc=LMOFF.getContext('2d');
      for(let k=0;k<21;k++){
        const c=Math.round(120*k/20), d=oc.getImageData(c,60,1,1).data;
        a.push(`c${c}:${d[0]},${d[1]},${d[2]}`);
      }
      return a;
    })();
    const pre0=document.createElement('pre'); pre0.id='dbg';
    pre0.textContent='MAIN '+row.join(' | ')+'\nOFF '+off.join(' | ')
      +`\nLM w=${LM.w} res=${LM.res} zmin=${LM.zmin} zmax=${LM.zmax}`
      +` side=${side.toFixed(1)} pxPerCell=${sCell.toFixed(2)} pxPerM=${sM.toFixed(2)} W=${LW} H=${LH}`;
    document.body.appendChild(pre0);
  }

  const ok=R.every(x=>x.startsWith('PASS'));
  document.title=ok?'SELFTEST-OK':'SELFTEST-FAIL';
  const pre=document.createElement('pre');
  pre.id='st'; pre.textContent=R.join('\n')+'\nTOTAL '+(ok?'PASS':'FAIL');
  document.body.appendChild(pre);
}
if(/[?&]selftest=1/.test(location.search)) setTimeout(selftest,400);

// ---- ?demo=1：没有板子也能看这张图（假轨迹 + 假朝向），离线检查/截图用 ----
let DEMO=false;
function demoInject(){
  const lat0=34.0, lon0=108.0, [k,kc]=geoK(lat0);
  const tr=[];
  for(let i=0;i<=40;i++){                       // L 形：先向北 15 m，再向东 10 m
    const s=i/40;
    if(s<0.6) tr.push([lat0+(15*s/0.6)/k, lon0]);
    else tr.push([lat0+15/k, lon0+(10*(s-0.6)/0.4)/(k*kc)]);
  }
  PD={trail:tr, origin:[lat0,lon0], sectors:[], gnss:{fix:12,sats:18,hdop:0.8}};
  const q=new URLSearchParams(location.search);
  const yawd=(q.get('yaw')===null)?90:parseFloat(q.get('yaw'));
  LAST_OD={yaw:(isNaN(yawd)?90:yawd)*Math.PI/180, x:0, y:0};   // 板端 yaw（默认朝北）
  GOAL=[lat0+18/k, lon0+9/(k*kc)];
  NAV.ref=null; NAV.n=0; NAV.off=0; NAV.az=null; NAV.cog=null;
  updateHeading();                              // 让 NAV.az 拿到假 yaw
  drawNav();
  demoLocalmap();
}
// ?dbg=1：把画布在页面里的精确矩形写进 DOM，给无人值守的截图检查用
// （比在截图里靠底色找方块靠谱：网格线/文字会把"连续底色"切断）。
function dumpRects(){
  const r=o=>{const b=o.getBoundingClientRect();
    return [Math.round(b.left),Math.round(b.top),Math.round(b.width),
            Math.round(b.height),o.width,o.height];};
  const pre=document.createElement('pre'); pre.id='rects';
  pre.textContent=JSON.stringify({gn:r(gn), lm:r(lmc), dpr:window.devicePixelRatio||1});
  document.body.appendChild(pre);
}
if(/[?&]dbg=1/.test(location.search)){
  if(/[?&]demo=1/.test(location.search)) setTimeout(dumpRects, 300);
  else setTimeout(dumpRects, 300);
}

if(/[?&]demo=1/.test(location.search)){
  DEMO=true; demoInject();
  setInterval(demoInject, 1000);                // 每秒重画一次，模拟实时刷新
}

tick(); setInterval(tick,1000);
pullPanel(); setInterval(pullPanel,600);
pullLocalmap(); setInterval(pullLocalmap,1000);   // 俯视图 1 Hz 就够
</script></body></html>
"""


# --------------------------------------------------------------------------- #
class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _reply(self, code, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_GET(self):  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/":
            self._reply(200, PAGE.encode("utf-8"), "text/html; charset=utf-8")
        elif path == "/data":
            self._reply(200, json.dumps(snapshot(), ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/panel_data":
            import json as _json
            with LOCK:
                d = _json.loads(_json.dumps(PANEL))
            d["server_time"] = time.strftime("%H:%M:%S")
            self._reply(200, _json.dumps(d, ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/map_data":
            with LOCK:
                m = {k: MAP[k] for k in ("w", "h", "res", "ox", "oy", "version")}
            self._reply(200, json.dumps(m).encode(), "application/json")
        elif path == "/map.bin":
            with LOCK:
                d = MAP["data"]
            self._reply(200, b"" if d is None else d.tobytes(),
                        "application/octet-stream")
        elif path == "/nav_data":
            with LOCK:
                n = {k: NAV[k] for k in ("x", "y", "yaw", "path")}
            self._reply(200, json.dumps(n, ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/slam_info":
            self._reply(200, json.dumps(slam_info(), ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/localmap2d":
            lm = localmap2d()
            meta = {k: lm[k] for k in ("w", "h", "res", "ox", "oy", "zmin",
                                       "zmax", "cx", "cy", "version", "pts",
                                       "cells", "alpha", "smooth", "stat")}
            meta["err"] = lm["err"]
            meta["empty"] = LM_EMPTY
            self._reply(200, json.dumps(meta, ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/localmap2d.bin":
            lm = localmap2d()
            d = lm["data"]
            self._reply(200, b"" if d is None else d.astype('<i2').tobytes(),
                        "application/octet-stream")
        elif path == "/cloud_info":
            self._reply(200, json.dumps(cloud_info(), ensure_ascii=False).encode(),
                        "application/json; charset=utf-8")
        elif path == "/cloud.bin":
            xyz = cloud_xyz()
            data = b"" if xyz is None else np.ascontiguousarray(
                xyz, dtype="<f4").tobytes()
            self._reply(200, data, "application/octet-stream")
        else:
            self._reply(404, b'{"error":"not found"}', "application/json")

    def do_POST(self):  # noqa: N802
        from urllib.parse import parse_qs, urlparse
        path = self.path.split("?")[0]
        if path == "/mission":
            action = (parse_qs(urlparse(self.path).query).get("action") or [""])[0]
            if action not in ("start", "stop", "home"):
                self._reply(400, b'{"ok":false,"error":"unknown action"}',
                            "application/json")
                return
            r = forward_mission(action)
            self._reply(200, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
            return
        if path == "/record":
            action = (parse_qs(urlparse(self.path).query).get("action") or [""])[0]
            if action not in ("start", "stop", "status"):
                self._reply(400, b'{"ok":false,"error":"unknown action"}',
                            "application/json")
                return
            r = forward_record(action)
            self._reply(200, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
            return
        if path == "/goto":
            q = parse_qs(urlparse(self.path).query)
            try:
                lat = float((q.get("lat") or ["0"])[0])
                lon = float((q.get("lon") or ["0"])[0])
            except ValueError:
                self._reply(400, b'{"ok":false,"error":"bad lat/lon"}', "application/json")
                return
            self._reply(200, json.dumps(goto_gps(lat, lon), ensure_ascii=False).encode(),
                        "application/json")
            return
        if path == "/map/clear":
            r = forward_clear_map()
            self._reply(200, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
            return
        if path == "/push":
            try:
                length = int(self.headers.get("Content-Length") or 0)
                packet = json.loads(self.rfile.read(length).decode("utf-8"))
                if not isinstance(packet, dict):
                    raise ValueError("必须是 JSON 对象")
            except Exception as exc:  # noqa: BLE001
                self._reply(400, json.dumps({"error": str(exc)}).encode(),
                            "application/json")
                return
            with LOCK:
                STATE["state"] = packet
                STATE["rx"] += 1
                STATE["last_rx"] = time.time()
                STATE["board"] = packet.get("ip") or self.client_address[0]
            self._reply(200, b'{"ok":true}', "application/json")
        elif path == "/estop":
            r = forward_stop()
            with LOCK:
                STATE["estop"] = (time.strftime("%H:%M:%S")
                                  + (" 成功" if r.get("ok") else " 失败"))
            self._reply(200, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
        elif path == "/save_pcd":
            r = save_pcd()
            self._reply(200, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
        else:
            self._reply(404, b'{"error":"not found"}', "application/json")


# --------------------------------------------------------------------------- #
def local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"


def main() -> int:
    global ARGS, BOARD_PORT, BOARD_FIXED, GNSS_STEP_MAX, GNSS_STEP_RATE
    ap = argparse.ArgumentParser(
        description="A3D PC 监视器（Windows 可用，不需要 ROS）")
    ap.add_argument("-p", "--port", type=int, default=8099, help="网页端口")
    ap.add_argument("--data-port", type=int, default=9099, help="接开发板数据的端口")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--board", default="", help="板子 IP（默认从状态包自动学）")
    ap.add_argument("--board-port", type=int, default=8080)
    ap.add_argument("--gnss-step-max", type=float, default=2.0,
                    help="[m] 单条 GNSS fix 距上一条已接受 fix 超这个 → 拒收"
                         "（轨迹/原点不动；和板端 gnss_step_max 同口径）")
    ap.add_argument("--gnss-step-rate", type=float, default=1.0,
                    help="[m/s] fix 间隔拉长（丢星）时按 max(step_max, rate*dt) 放宽")
    ap.add_argument("--voxel", type=float, default=0.12, help="点云去重体素（米）")
    ap.add_argument("--max-points", type=int, default=400000)
    ap.add_argument("--no-data", action="store_true", help="不监听开发板数据")
    ap.add_argument("--map2d-res", type=float, default=0.20,
                    help="2.5D 俯视图的格子边长（米），默认 0.20")
    ap.add_argument("--map2d-radius", type=float, default=12.0,
                    help="俯视图半边长（米），默认 12（= 24 m 见方）")
    ap.add_argument("--map2d-hz", type=float, default=1.0,
                    help="俯视图重算频率（Hz），默认 1：只要看着舒服，不追求实时")
    # ---- 草地地形的地面识别（每个 XY 只留一个 z）----------------------------
    ap.add_argument("--map2d-cell-stat", default="p35",
                    choices=["p35", "p25", "median", "min", "max", "mean"],
                    help="每格先取什么统计量：p35 默认（偏地面、抗草尖）；"
                         "max=老行为（草高当地形）；mean 最平但怕离群")
    ap.add_argument("--map2d-smooth", type=int, default=5,
                    help="邻域加权平均的边长（奇数，默认 5×5；0/1=关）")
    ap.add_argument("--map2d-alpha", type=float, default=0.35,
                    help="新观测在时序加权平均里的权重（0.35≈3 帧≈1.5 s；"
                         "1=完全信新观测，越小越平但越跟不上变化）")
    ap.add_argument("--map2d-new-frames", type=int, default=4,
                    help="「新观测」用最近几帧点云（默认 4 帧 ≈2 s @2Hz）")
    ap.add_argument("--slam", choices=["icp", "none"], default="none",
                    help="none=直接用板子发来的已配准点云（默认）；"
                         "icp=PC 自发配准（板子--mode raw 时才用）")
    ap.add_argument("--map-voxel", type=float, default=0.25, help="地图体素（米）")
    ap.add_argument("--scan-voxel", type=float, default=0.30, help="配准用降采样体素（米）")
    ARGS = ap.parse_args()
    BOARD_PORT = ARGS.board_port
    BOARD_FIXED = ARGS.board
    GNSS_STEP_MAX = float(ARGS.gnss_step_max)
    GNSS_STEP_RATE = float(ARGS.gnss_step_rate)

    ip = local_ip()
    global MAPPER
    if ARGS.slam == "icp":
        MAPPER = IcpMapper(map_voxel=ARGS.map_voxel, scan_voxel=ARGS.scan_voxel)
        print(f"配准建图：IMU先验 + ICP（地图体素 {ARGS.map_voxel} m）")
    else:
        print("配准建图：关闭（原始帧直接堆叠，只适合静止观察）")
    if not ARGS.no_data:
        threading.Thread(target=data_server, daemon=True).start()

    print(f"浏览器打开： http://127.0.0.1:{ARGS.port}/")
    print("开发板上执行：")
    # V3 没有 FAST-LIO，world 系点云就是 /a3d/local_map（2.5D 局部图，2 Hz）；
    # 指到它，PC 的「2.5D 俯视」才是一张真正的地图（而不是一帧帧雷达原始点）。
    print(f"  ros2 run a3d_bringup livox_bridge_tx.py --host {ip} --port {ARGS.data_port} "
          f"--cloud-topic /a3d/local_map --rate-div 1")
    print(f"  python3 web_ui.py --push-to http://{ip}:{ARGS.port}/push")
    print(flush=True)

    httpd = ThreadingHTTPServer((ARGS.bind, ARGS.port), Handler)
    httpd.daemon_threads = True
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
