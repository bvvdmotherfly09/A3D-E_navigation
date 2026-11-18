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
import os
import socket
import struct
import sys
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np

LOCK = threading.Lock()
STATE: dict = {"state": None, "board": "", "rx": 0, "last_rx": 0.0, "estop": None}
CLOUD: dict = {"chunks": [], "keys": set(), "version": 0, "count": 0,
               "t": 0.0, "err": ""}
MAP: dict = {"w": 0, "h": 0, "res": 0.05, "ox": 0.0, "oy": 0.0,
             "data": None, "version": 0}
NAV: dict = {"x": 0.0, "y": 0.0, "yaw": 0.0, "path": [], "t": 0.0}
PANEL: dict = {"sectors": [], "theta": 0.0, "vratio": 0.0, "dist": 0.0,
               "state": "", "gnss": {"fix": 0, "sats": 0, "hdop": None,
                                     "alive": False},
               "gps": None, "trail": [], "t": 0.0}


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
        if gps:
            PANEL["gps"] = gps
            trail = PANEL["trail"]
            if not trail or (abs(trail[-1][0] - gps[0]) > 1e-7
                             or abs(trail[-1][1] - gps[1]) > 1e-7):
                trail.append(gps)
                del trail[:-600]
        PANEL["t"] = time.time()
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
    """增量加入：只对新点做体素判重，避免每帧全量 np.unique（省 CPU）。"""
    if pts.size == 0:
        return
    keys = np.floor(pts / ARGS.voxel).astype(np.int64)
    off = 1 << 20                       # 支持 ±120 km，够用
    enc = (((keys[:, 0] + off) << 42) | ((keys[:, 1] + off) << 21)
           | (keys[:, 2] + off))
    with LOCK:
        seen = CLOUD["keys"]
        fresh = [i for i, v in enumerate(enc.tolist()) if v not in seen]
        if not fresh:
            return
        add = pts[fresh]
        seen.update(enc[fresh].tolist())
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
        n0 = {"lidar": 0, "imu": 0}
        try:
            buf = b""
            while True:
                chunk = conn.recv(1 << 20)
                if not chunk:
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
                    if kind == KIND_POINTS:
                        # 板子已经用 FAST-LIO 配准好了，直接并入地图（无需 ICP）
                        n0["lidar"] += 1
                        try:
                            arr = np.frombuffer(payload, dtype='<f4')
                            if arr.size >= 3:
                                add_points(arr[: arr.size - arr.size % 3]
                                           .reshape(-1, 3).astype(np.float32))
                        except Exception as exc:  # noqa: BLE001
                            with LOCK:
                                CLOUD["err"] = f"点云解析失败：{exc}"
                    elif kind == KIND_LIDAR:
                        n0["lidar"] += 1
                        try:
                            pts, _pn = parse_custom_msg(payload)
                            feed_frame(pts)
                        except Exception as exc:  # noqa: BLE001
                            with LOCK:
                                CLOUD["err"] = f"点云解析失败：{exc}"
                    elif kind == KIND_PANEL:
                        try:
                            update_panel(json.loads(payload.decode('utf-8')))
                        except Exception:  # noqa: BLE001
                            pass
                    elif kind == KIND_MAP:
                        try:
                            w, h, res, ox, oy, ver = struct.unpack_from('<HHfffI', payload, 0)
                            grid = np.frombuffer(payload, dtype=np.int8,
                                                 count=w * h, offset=struct.calcsize('<HHfffI'))
                            with LOCK:
                                MAP.update({"w": w, "h": h, "res": res, "ox": ox,
                                            "oy": oy, "data": grid.copy(),
                                            "version": MAP["version"] + 1})
                        except Exception as exc:  # noqa: BLE001
                            with LOCK:
                                CLOUD["err"] = f"地图解析失败：{exc}"
                    elif kind == KIND_NAV:
                        try:
                            x, y, yaw = struct.unpack_from('<fff', payload, 0)
                            (n,) = struct.unpack_from('<I', payload, 12)
                            path = []
                            if n:
                                arr = np.frombuffer(payload, dtype='<f4', count=n * 2,
                                                    offset=16).reshape(n, 2)
                                path = arr.tolist()
                            with LOCK:
                                NAV.update({"x": x, "y": y, "yaw": yaw,
                                            "path": path, "t": time.time()})
                        except Exception:  # noqa: BLE001
                            pass
                    elif kind == KIND_IMU:
                        n0["imu"] += 1
                        on_imu(payload)
                    now = time.time()
                    if now - t_last >= 2.0:
                        with LOCK:
                            LINK["lidar_frames"] += n0["lidar"]
                            LINK["imu_frames"] += n0["imu"]
                            LINK["lidar_hz"] = round(n0["lidar"] / (now - t_last), 1)
                            LINK["imu_hz"] = round(n0["imu"] / (now - t_last), 1)
                        n0 = {"lidar": 0, "imu": 0}
                        t_last = now
        except Exception as exc:  # noqa: BLE001
            print(f"[data] 连接异常：{exc}", flush=True)
        finally:
            try:
                conn.close()
            except OSError:
                pass
            with LOCK:
                LINK["connected"] = False
                LINK["lidar_hz"] = LINK["imu_hz"] = 0.0
            print("[data] 开发板断开", flush=True)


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
        origin = PANEL["trail"][0] if PANEL["trail"] else PANEL["gps"]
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
        with urllib.request.urlopen(req, timeout=6) as resp:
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
<title>A3D 监视 (PC)</title><style>
*{box-sizing:border-box}
body{margin:0;background:#0f1216;color:#e6edf3;font:14px/1.55 -apple-system,"Segoe UI","Microsoft YaHei",sans-serif}
.wrap{max-width:1200px;margin:0 auto;padding:14px 18px}
h1{font-size:17px;margin:0}
.top{display:flex;align-items:center;gap:10px;margin-bottom:2px}
.dot{width:9px;height:9px;border-radius:50%;background:#f85149;display:inline-block}
.dot.on{background:#3fb950;box-shadow:0 0 8px #3fb950}
.sub{color:#8b949e;font-size:12px;margin:0 0 12px}
.grid{display:grid;gap:12px;grid-template-columns:1fr 1fr 1fr}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:10px 14px}
.box h2{font-size:11px;color:#8b949e;margin:0 0 6px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:2px 0;font-variant-numeric:tabular-nums}
.r span:first-child{color:#8b949e}
.ok{color:#3fb950}.bad{color:#f85149}.big{font-size:17px;font-weight:600}
#stop{width:100%;padding:16px;font-size:22px;font-weight:700;letter-spacing:5px;color:#fff;
  background:#c62828;border:none;border-radius:9px;cursor:pointer;box-shadow:0 4px 0 #7f1d1d;transition:.08s}
#stop:hover{background:#e53935}#stop:active{transform:translateY(3px);box-shadow:0 1px 0 #7f1d1d}
#stopmsg{margin-top:7px;font-size:12px;min-height:18px;color:#8b949e}
#stopmsg.ok{color:#3fb950}#stopmsg.bad{color:#f85149}
#cv{width:100%;height:520px;display:block;background:#080b0f;border-radius:8px;
  border:1px solid #2a313a;cursor:grab}
#cv:active{cursor:grabbing}
.viewbar{display:flex;align-items:center;gap:12px;color:#8b949e;font-size:12px;margin:10px 0 8px;flex-wrap:wrap}
.viewbar button{background:#222831;color:#c9d1d9;border:1px solid #2a313a;border-radius:6px;
  padding:4px 10px;cursor:pointer;font-size:12px}
.viewbar button:hover{background:#2d3540}
.warn{background:#2a1a1a;border:1px solid #7f1d1d;color:#ffb4ab;padding:8px 12px;
  border-radius:8px;margin:10px 0;font-size:12px;display:none}
</style></head><body><div class="wrap">
<div class="top"><h1>A3D 远程监视</h1><span class="dot" id="dot"></span>
  <span id="conn" class="sub" style="margin:0">连接中</span></div>
<p class="sub">板子 <b id="board">--</b> · 收包 <b id="rx">0</b> · 更新 <b id="upd">--</b></p>

<div class="grid">
  <div class="box">
    <h2>紧急停机</h2>
    <button id="stop">紧 急 停 机</button>
    <div id="stopmsg">点击立即向底盘发送停止指令（S）</div>
  </div>
  <div class="box"><h2>GNSS</h2>
    <div class="r"><span>定位</span><span class="big" id="fix">--</span></div>
    <div class="r"><span>卫星 可见/使用</span><span id="sats">--</span></div>
    <div class="r"><span>纬度 / 经度</span><span id="ll">--</span></div>
    <div class="r"><span>海拔 / HDOP</span><span id="alt">--</span></div>
    <div class="r"><span>天线</span><span id="ant">--</span></div>
  </div>
  <div class="box"><h2>底盘 / 数据链路</h2>
    <div class="r"><span>state</span><span class="big" id="cs">--</span></div>
    <div class="r"><span>yaw</span><span id="cyaw">--</span></div>
    <div class="r"><span>点云帧率</span><span id="lhz">--</span></div>
    <div class="r"><span>IMU 帧率</span><span id="ihz">--</span></div>
    <div class="r"><span>配准内点率</span><span id="sfit">--</span></div>
    <div class="r"><span>建图帧 成功/失败</span><span id="sfrm">--</span></div>
    <div class="r"><span>位姿 x / y / yaw</span><span id="spose">--</span></div>
  </div>
</div>

<div class="warn" id="warn"></div>

<div class="viewbar">
  <b style="color:#e6edf3">3D 点云</b>
  <span id="cinfo">等待点云…</span>
  <button id="btnreset">复位视角</button>
  <button id="btntop">俯视</button>
  <button id="btnsave">保存 PCD</button>
  <span>拖拽旋转 · 滚轮缩放</span>
</div>
<canvas id="cv"></canvas>

<div class="viewbar" style="margin-top:14px">
  <b style="color:#e6edf3">Nav2 俯视图</b>
  <span id="minfo">等待地图…</span>
  <button id="btnstart">▶ 开始探索</button>
  <button id="btnhome">⌂ 返回原点</button>
  <button id="btnstop2" style="border-color:#7f1d1d;color:#ffb4ab">■ 停止</button>
  <span id="mmsg"></span>
</div>
<canvas id="mv" style="width:100%;height:460px;display:block;background:#080b0f;
  border-radius:8px;border:1px solid #2a313a"></canvas>

<div class="grid" style="margin-top:14px">
  <div class="box">
    <h2>A3D 24 相位势场</h2>
    <canvas id="pol" style="width:100%;height:300px;display:block"></canvas>
    <div class="r" style="margin-top:6px"><span>theta / vR / dist</span><span id="pth">--</span></div>
  </div>
  <div class="box">
    <h2>A3DE 状态机</h2>
    <div class="r"><span>state</span><span class="big" id="pst">--</span></div>
    <div class="r"><span>原始状态串</span><span id="praw" style="font-size:11px">--</span></div>
  </div>
  <div class="box">
    <h2>GNSS 搜星 / 连接</h2>
    <div class="r"><span>定位解</span><span class="big" id="gfix">--</span></div>
    <div class="r"><span>卫星数</span><span id="gsat">--</span></div>
    <div class="r"><span>HDOP</span><span id="ghdop">--</span></div>
    <div class="r"><span>经纬度</span><span id="gll" style="font-size:11px">--</span></div>
  </div>
</div>

<div class="viewbar" style="margin-top:14px">
  <b style="color:#e6edf3">GNSS 导航图</b>
  <span id="navinfo">等待定位…</span>
  <input id="glat" placeholder="目标纬度 lat" style="width:150px;background:#222831;
    color:#e6edf3;border:1px solid #2a313a;border-radius:6px;padding:4px 8px">
  <input id="glon" placeholder="目标经度 lon" style="width:150px;background:#222831;
    color:#e6edf3;border:1px solid #2a313a;border-radius:6px;padding:4px 8px">
  <button id="btngoto">➤ 前往目标</button>
  <span id="gotomsg"></span>
</div>
<canvas id="gn" style="width:100%;height:420px;display:block;background:#080b0f;
  border-radius:8px;border:1px solid #2a313a"></canvas>
</div>

<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);

async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const p=d.state||{}, g=p.gnss||{}, c=p.chassis||{};
    const ci=await (await fetch('/cloud_info?t='+Date.now())).json();
    const lk=ci.link||{};
    $('dot').className='dot'+(d.online?' on':'');
    $('conn').textContent=d.online?'状态在线':'等板子状态推送';
    $('board').textContent=d.board||'--';
    $('rx').textContent=d.rx;
    $('upd').textContent=d.age_s===null?'--':d.age_s+' s 前';
    $('fix').textContent=g.fix||'--';
    $('fix').className='big '+((g.fix&&g.fix!=='未定位'&&g.fix!=='--')?'ok':'bad');
    $('sats').textContent=(g.sats??'--')+' / '+(g.used??'--');
    $('ll').textContent=(g.lat===null||g.lat===undefined?'--':g.lat.toFixed(6))+' / '+
                        (g.lon===null||g.lon===undefined?'--':g.lon.toFixed(6));
    $('alt').textContent=n(g.alt,1)+' m / '+n(g.hdop,1);
    $('ant').textContent=g.antenna||'--';
    $('cs').textContent=c.state===undefined?'--':'state='+c.state;
    $('cyaw').textContent=n(c.yaw,1)+'°';
    $('lhz').textContent=lk.connected?(n(lk.lidar_hz,1)+' Hz'):'未连接';
    $('ihz').textContent=lk.connected?(n(lk.imu_hz,1)+' Hz'):'--';
    try{
      const si=await (await fetch('/slam_info?t='+Date.now())).json();
      if(si.mode==='icp'){
        $('sfit').textContent=(si.fitness*100).toFixed(0)+' %';
        $('sfit').className = si.fitness>0.5?'ok':(si.fitness>0.25?'':'bad');
        $('sfrm').textContent=si.ok+' / '+si.fail;
        const p=si.pose||{};
        $('spose').textContent=(p.x??0).toFixed(2)+' / '+(p.y??0).toFixed(2)+' / '+(p.yaw??0).toFixed(0)+'°';
      }else{
        $('sfit').textContent='板端 FAST-LIO';
        $('sfit').className='ok';
        $('sfrm').textContent='PC 不做配准';
        $('spose').textContent='见板端 /Odometry';
      }
    }catch(e){}
  }catch(e){ $('dot').className='dot'; $('conn').textContent='与本地服务断开'; }
}

$('stop').onclick=async()=>{
  const b=$('stop'), m=$('stopmsg');
  b.disabled=true; m.className=''; m.textContent='正在发送停止指令…';
  try{
    const r=await (await fetch('/estop',{method:'POST'})).json();
    const at=new Date().toLocaleTimeString();
    if(r.ok){ m.className='ok';
      m.textContent='✔ 已发送（'+at+'）底盘回复：'+((r.reply&&r.reply.join(' '))||'无回显'); }
    else{ m.className='bad'; m.textContent='✘ 停机失败（'+at+'）：'+(r.error||JSON.stringify(r)); }
  }catch(e){ m.className='bad'; m.textContent='✘ 请求失败：'+e; }
  b.disabled=false;
};

const cv=$('cv'), gl=cv.getContext('webgl',{antialias:true});
let prog=null, buf=null, count=0, viewVersion=-1;
let cam={yaw:0.6, pitch:0.75, dist:16, target:[0,0,0]};

function initGL(){
  if(!gl) return;
  const vs='attribute vec3 p;attribute float h;uniform mat4 m;uniform float s;'+
    'varying float vh;void main(){vh=h;gl_Position=m*vec4(p*s,1.0);gl_PointSize=2.4;}';
  const fs='precision mediump float;varying float vh;'+
    'void main(){float t=clamp((vh+1.0)*0.5,0.0,1.0);'+
    'vec3 c=mix(vec3(0.25,0.55,1.0),vec3(1.0,0.72,0.25),t);gl_FragColor=vec4(c,0.95);}';
  function mk(t,src){const sh=gl.createShader(t);gl.shaderSource(sh,src);gl.compileShader(sh);
    if(!gl.getShaderParameter(sh,gl.COMPILE_STATUS))console.error(gl.getShaderInfoLog(sh));return sh;}
  prog=gl.createProgram();
  gl.attachShader(prog,mk(gl.VERTEX_SHADER,vs));
  gl.attachShader(prog,mk(gl.FRAGMENT_SHADER,fs));
  gl.linkProgram(prog); gl.useProgram(prog);
  buf=gl.createBuffer(); gl.enable(gl.DEPTH_TEST); gl.clearColor(0.03,0.04,0.06,1.0);
}
const sub=(a,b)=>[a[0]-b[0],a[1]-b[1],a[2]-b[2]];
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const dot=(a,b)=>a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
const norm=a=>{const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];};
function perspective(fovy,aspect,near,far){
  const f=1/Math.tan(fovy/2), nf=1/(near-far);
  return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
}
function lookAt(eye,ctr,up){
  const z=norm(sub(eye,ctr)), x=norm(cross(up,z)), y=cross(z,x);
  return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0,
    -dot(x,eye),-dot(y,eye),-dot(z,eye),1]);
}
function mul4(a,b){const o=new Float32Array(16);
  for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;
    for(let k=0;k<4;k++)s+=a[k*4+j]*b[i*4+k]; o[i*4+j]=s;} return o;}
function draw(){
  if(!gl||!prog) return;
  const w=cv.clientWidth, h=cv.clientHeight;
  if(cv.width!==w||cv.height!==h){cv.width=w;cv.height=h;}
  gl.viewport(0,0,w,h); gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  if(count){
    const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
    const eye=[cam.target[0]+cam.dist*cp*Math.sin(cam.yaw),
               cam.target[1]+cam.dist*sp,
               cam.target[2]+cam.dist*cp*Math.cos(cam.yaw)];
    const proj=perspective(0.9,w/h,0.1,600);
    const view=lookAt(eye,cam.target,[0,1,0]);
    gl.uniformMatrix4fv(gl.getUniformLocation(prog,'m'),false,mul4(proj,view));
    gl.uniform1f(gl.getUniformLocation(prog,'s'),1.0);
    gl.drawArrays(gl.POINTS,0,count);
  }
  requestAnimationFrame(draw);
}
async function pullCloud(){
  try{
    const info=await (await fetch('/cloud_info?t='+Date.now())).json();
    if(info.err){ $('cinfo').textContent='点云：'+info.err; return; }
    if(info.version===viewVersion) return;
    const ab=await (await fetch('/cloud.bin')).arrayBuffer();
    const f=new Float32Array(ab);
    const nPts=f.length/3;
    if(!nPts){ $('cinfo').textContent='点云为空'; return; }
    let zmin=1e9,zmax=-1e9;
    for(let i=0;i<nPts;i++){const z=f[i*3+1]; if(z<zmin)zmin=z; if(z>zmax)zmax=z;}
    const span=Math.max(0.5,zmax-zmin);
    const arr=new Float32Array(nPts*4);
    for(let i=0;i<nPts;i++){
      arr[i*4]=f[i*3]; arr[i*4+1]=f[i*3+1]; arr[i*4+2]=f[i*3+2];
      arr[i*4+3]=(f[i*3+1]-zmin)/span*2-1;
    }
    gl.bindBuffer(gl.ARRAY_BUFFER,buf);
    gl.bufferData(gl.ARRAY_BUFFER,arr,gl.STATIC_DRAW);
    const pl=gl.getAttribLocation(prog,'p'), hl=gl.getAttribLocation(prog,'h');
    gl.enableVertexAttribArray(pl); gl.vertexAttribPointer(pl,3,gl.FLOAT,false,16,0);
    gl.enableVertexAttribArray(hl); gl.vertexAttribPointer(hl,1,gl.FLOAT,false,16,12);
    count=nPts; viewVersion=info.version;
    $('cinfo').textContent=nPts+' 点 · 体素去重 · 更新 '+
      (info.t?new Date(info.t*1000).toLocaleTimeString():'--');
  }catch(e){}
}
let drag=null;
cv.addEventListener('mousedown',e=>{drag=[e.clientX,e.clientY];});
window.addEventListener('mouseup',()=>{drag=null;});
window.addEventListener('mousemove',e=>{
  if(!drag)return;
  cam.yaw-=(e.clientX-drag[0])*0.006;
  cam.pitch=Math.max(-1.45,Math.min(1.45,cam.pitch+(e.clientY-drag[1])*0.006));
  drag=[e.clientX,e.clientY];
});
cv.addEventListener('wheel',e=>{e.preventDefault();
  cam.dist=Math.max(1.5,Math.min(150,cam.dist*(1+Math.sign(e.deltaY)*0.12)));},{passive:false});
$('btnreset').onclick=()=>{cam={yaw:0.6,pitch:0.75,dist:16,target:[0,0,0]};};
$('btntop').onclick=()=>{cam={yaw:0.0,pitch:1.45,dist:18,target:[0,0,0]};};
$('btnsave').onclick=async()=>{
  const r=await (await fetch('/save_pcd',{method:'POST'})).json();
  $('cinfo').textContent = r.ok ? ('已保存 '+r.points+' 点 → '+r.file) : ('保存失败：'+r.error);
};
/* ---------------- Nav2 俯视图 ---------------- */
const mv=$('mv'), mg=mv.getContext('2d');
let mapVer=-1, mapMeta=null, mapData=null, mapImg=null;

async function pullMap(){
  try{
    const m=await (await fetch('/map_data?t='+Date.now())).json();
    if(!m.w){ return; }
    mapMeta=m;
    if(m.version!==mapVer){
      const buf=await (await fetch('/map.bin')).arrayBuffer();
      if(buf.byteLength===m.w*m.h){
        mapData=new Int8Array(buf);
        // 生成调色后的离屏图
        const off=document.createElement('canvas');
        off.width=m.w; off.height=m.h;
        const oc=off.getContext('2d');
        const img=oc.createImageData(m.w,m.h);
        for(let i=0;i<mapData.length;i++){
          const v=mapData[i];
          let r,g,b;
          if(v<0){ r=26;g=31;b=38; }                 // 未知
          else if(v>=50){ r=8;g=10;b=14; }           // 障碍
          else { const t=v/50; r=232-t*90; g=238-t*90; b=245-t*90; }  // 空闲
          img.data[i*4]=r; img.data[i*4+1]=g; img.data[i*4+2]=b; img.data[i*4+3]=255;
        }
        oc.putImageData(img,0,0);
        mapImg=off; mapVer=m.version;
      }
    }
    drawMap();
    $('minfo').textContent=`${m.w}×${m.h} @ ${m.res.toFixed(2)}m · 更新 ${new Date().toLocaleTimeString()}`;
  }catch(e){}
}

function drawMap(){
  const W=mv.clientWidth, H=mv.clientHeight;
  if(mv.width!==W||mv.height!==H){mv.width=W;mv.height=H;}
  mg.clearRect(0,0,W,H);
  if(!mapMeta||!mapImg) return;
  const {w,h,res,ox,oy}=mapMeta;
  const scale=Math.min(W/w, H/h);
  const dw=w*scale, dh=h*scale;
  const dx=(W-dw)/2, dy=(H-dh)/2;
  mg.imageSmoothingEnabled=false;
  // ROS 栅格第 0 行是地图底部，而 canvas 第 0 行在顶部 → 必须垂直翻转
  mg.save(); mg.translate(dx, dy + dh); mg.scale(1, -1);
  mg.drawImage(mapImg, 0, 0, dw, dh);
  mg.restore();
  // 世界坐标 → 画布坐标（注意 y 轴翻转）
  const toPx=(x,y)=>[dx+((x-ox)/res)*scale, dy+dh-((y-oy)/res)*scale];
  // 规划路径
  if(NAVC.path&&NAVC.path.length>1){
    mg.strokeStyle='#58a6ff'; mg.lineWidth=2; mg.beginPath();
    NAVC.path.forEach((p,i)=>{ const q=toPx(p[0],p[1]); i?mg.lineTo(q[0],q[1]):mg.moveTo(q[0],q[1]); });
    mg.stroke();
    const goal=toPx(NAVC.path[NAVC.path.length-1][0], NAVC.path[NAVC.path.length-1][1]);
    mg.fillStyle='#f0b132'; mg.beginPath(); mg.arc(goal[0],goal[1],5,0,6.3); mg.fill();
  }
  // 机器人
  const rp=toPx(NAVC.x, NAVC.y);
  mg.save(); mg.translate(rp[0],rp[1]); mg.rotate(-NAVC.yaw);
  mg.fillStyle='#3fb950'; mg.beginPath();
  mg.moveTo(9,0); mg.lineTo(-6,6); mg.lineTo(-6,-6); mg.closePath(); mg.fill();
  mg.restore();
}
function pullNav(){
  fetch('/nav_data?t='+Date.now()).then(r=>r.json()).then(n=>{
    const moved = (Math.abs(n.x-NAVC.x)>1e-3||Math.abs(n.y-NAVC.y)>1e-3||
                   Math.abs(n.yaw-NAVC.yaw)>1e-3||(n.path||[]).length!==(NAVC.path||[]).length);
    NAVC=n;
    if(moved) drawMap();
  }).catch(()=>{});
}
let NAVC={x:0,y:0,yaw:0,path:[]};

async function mission(action){
  $('mmsg').textContent='发送中…';
  try{
    const r=await (await fetch('/mission?action='+action,{method:'POST'})).json();
    $('mmsg').textContent = r.ok ? ('✔ '+(r.msg||action)) : ('✘ '+(r.error||'失败'));
  }catch(e){ $('mmsg').textContent='✘ '+e; }
}
$('btnstart').onclick=()=>mission('start');
$('btnhome').onclick=()=>mission('home');
$('btnstop2').onclick=()=>mission('stop');

/* ---------------- A3D 面板 ---------------- */
const pol=$('pol'), pg=pol.getContext('2d');
const gn=$('gn'), gg=gn.getContext('2d');
let PD=null, GOAL=null;

function drawPolar(){
  const W=pol.clientWidth, H=pol.clientHeight;
  if(pol.width!==W||pol.height!==H){pol.width=W;pol.height=H;}
  pg.clearRect(0,0,W,H);
  const cx=W/2, cy=H/2, R=Math.min(W,H)*0.42;
  pg.strokeStyle='#2a313a'; pg.lineWidth=1;
  for(let r=1;r<=3;r++){ pg.beginPath(); pg.arc(cx,cy,R*r/3,0,6.3); pg.stroke(); }
  if(!PD||!PD.sectors||!PD.sectors.length) return;
  const n=24, step=2*Math.PI/n;
  const maxv=Math.max(0.3, ...PD.sectors);
  for(let i=0;i<n;i++){
    const v=PD.sectors[i]/maxv;
    const a=-Math.PI/2 + i*step;
    const x=cx+Math.cos(a)*R*v, y=cy+Math.sin(a)*R*v;
    const blocked = PD.sectors[i] < 0.15;
    pg.strokeStyle = blocked ? '#f85149' : (v>0.5?'#3fb950':'#d29922');
    pg.lineWidth=Math.max(3, W/60);
    pg.beginPath(); pg.moveTo(cx,cy); pg.lineTo(x,y); pg.stroke();
  }
  // 机器人朝向
  pg.strokeStyle='#58a6ff'; pg.lineWidth=3;
  pg.beginPath(); pg.moveTo(cx,cy);
  pg.lineTo(cx+Math.cos(-Math.PI/2)*R*0.85, cy+Math.sin(-Math.PI/2)*R*0.85);
  pg.stroke();
  pg.fillStyle='#58a6ff'; pg.beginPath(); pg.arc(cx,cy,4,0,6.3); pg.fill();
}

function drawNav(){
  const W=gn.clientWidth, H=gn.clientHeight;
  if(gn.width!==W||gn.height!==H){gn.width=W;gn.height=H;}
  gg.clearRect(0,0,W,H);
  if(!PD||!PD.trail||PD.trail.length<1) return;
  const tr=PD.trail, lat0=tr[0][0], lon0=tr[0][1];
  const R=6378137, k=Math.PI/180*R, kc=Math.cos(lat0*Math.PI/180);
  const M=tr.map(p=>[ (p[1]-lon0)*k*kc, (p[0]-lat0)*k ]);
  if(GOAL){ M.push([(GOAL[1]-lon0)*k*kc, (GOAL[0]-lat0)*k]); }
  let minx=1e9,maxx=-1e9,miny=1e9,maxy=-1e9;
  M.forEach(p=>{minx=Math.min(minx,p[0]);maxx=Math.max(maxx,p[0]);
                miny=Math.min(miny,p[1]);maxy=Math.max(maxy,p[1]);});
  const pad=3, span=Math.max(4, maxx-minx, maxy-miny)+pad*2;
  const s=Math.min(W,H)/span;
  const cxm=(minx+maxx)/2, cym=(miny+maxy)/2;
  const T=(x,y)=>[W/2+(x-cxm)*s, H/2-(y-cym)*s];
  // 网格
  gg.strokeStyle='#1e242c'; gg.lineWidth=1;
  for(let g=-10;g<=10;g++){
    const p=T(cxm+g*2,cym); gg.beginPath(); gg.moveTo(p[0],0); gg.lineTo(p[0],H); gg.stroke();
    const q=T(cxm,cym+g*2); gg.beginPath(); gg.moveTo(0,q[1]); gg.lineTo(W,q[1]); gg.stroke();
  }
  // 轨迹
  gg.strokeStyle='#3fb950'; gg.lineWidth=2; gg.beginPath();
  tr.forEach((p,i)=>{ const m=T((p[1]-lon0)*k*kc,(p[0]-lat0)*k);
    i?gg.lineTo(m[0],m[1]):gg.moveTo(m[0],m[1]); });
  gg.stroke();
  // 目标
  if(GOAL){ const m=T((GOAL[1]-lon0)*k*kc,(GOAL[0]-lat0)*k);
    gg.fillStyle='#f0b132'; gg.beginPath(); gg.arc(m[0],m[1],6,0,6.3); gg.fill();
    gg.strokeStyle='#f0b132'; gg.beginPath(); gg.arc(m[0],m[1],11,0,6.3); gg.stroke(); }
  // 机器人
  const cur=tr[tr.length-1];
  const m=T((cur[1]-lon0)*k*kc,(cur[0]-lat0)*k);
  gg.fillStyle='#58a6ff'; gg.beginPath(); gg.arc(m[0],m[1],6,0,6.3); gg.fill();
  $('navinfo').textContent=
    `当前 ${cur[0].toFixed(6)}, ${cur[1].toFixed(6)} · 轨迹 ${tr.length} 点`;
}

async function pullPanel(){
  try{
    const d=await (await fetch('/panel_data?t='+Date.now())).json();
    PD=d;
    $('pth').textContent=(d.theta!==undefined?(d.theta*180/Math.PI).toFixed(0):'--')+'° / '+
      (d.vratio!==undefined?d.vratio.toFixed(2):'--')+' / '+
      (d.dist!==undefined?d.dist.toFixed(1):'--')+' m';
    const st=(d.state||'').match(/state=([A-Z_]+)/);
    $('pst').textContent=st?st[1]:(d.state?'—':'--');
    $('pst').className='big '+(st&&st[1]==='DRIVE'?'ok':'warn');
    $('praw').textContent=(d.state||'--').slice(0,90);
    const g=d.gnss||{};
    $('gfix').textContent=g.fix>0?('✔ '+g.fix):'✘ 无解';
    $('gfix').className='big '+(g.fix>0?'ok':'bad');
    $('gsat').textContent=(g.sats??'--')+' 颗';
    $('ghdop').textContent=g.hdop!==null&&g.hdop!==undefined?g.hdop.toFixed(1):'--';
    $('gll').textContent=d.gps?(d.gps[0].toFixed(6)+', '+d.gps[1].toFixed(6)):'--';
    drawPolar(); drawNav();
  }catch(e){}
}
$('btngoto').onclick=async()=>{
  const lat=parseFloat($('glat').value), lon=parseFloat($('glon').value);
  if(isNaN(lat)||isNaN(lon)){ $('gotomsg').textContent='请输入经纬度'; return; }
  $('gotomsg').textContent='下发中…';
  try{
    const r=await (await fetch(`/goto?lat=${lat}&lon=${lon}`,{method:'POST'})).json();
    if(r.ok){ GOAL=[lat,lon]; $('gotomsg').textContent='✔ 目标已下发 '+
      JSON.stringify(r.target_m||''); drawNav(); }
    else $('gotomsg').textContent='✘ '+(r.error||'失败');
  }catch(e){ $('gotomsg').textContent='✘ '+e; }
};

initGL(); draw();
tick(); setInterval(tick,1000);
pullPanel(); setInterval(pullPanel,600);
pullMap(); setInterval(pullMap,1500);
pullNav(); setInterval(pullNav,400);
pullCloud(); setInterval(pullCloud,2000);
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
    global ARGS, BOARD_PORT, BOARD_FIXED
    ap = argparse.ArgumentParser(
        description="A3D PC 监视器（Windows 可用，不需要 ROS）")
    ap.add_argument("-p", "--port", type=int, default=8099, help="网页端口")
    ap.add_argument("--data-port", type=int, default=9099, help="接开发板数据的端口")
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--board", default="", help="板子 IP（默认从状态包自动学）")
    ap.add_argument("--board-port", type=int, default=8080)
    ap.add_argument("--voxel", type=float, default=0.12, help="点云去重体素（米）")
    ap.add_argument("--max-points", type=int, default=400000)
    ap.add_argument("--no-data", action="store_true", help="不监听开发板数据")
    ap.add_argument("--slam", choices=["icp", "none"], default="none",
                    help="none=直接用板子发来的已配准点云（默认）；"
                         "icp=PC 自发配准（板子--mode raw 时才用）")
    ap.add_argument("--map-voxel", type=float, default=0.25, help="地图体素（米）")
    ap.add_argument("--scan-voxel", type=float, default=0.30, help="配准用降采样体素（米）")
    ARGS = ap.parse_args()
    BOARD_PORT = ARGS.board_port
    BOARD_FIXED = ARGS.board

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
    print(f"开发板上执行：")
    print(f"  ros2 run a3d_bringup livox_bridge_tx.py --host {ip} --port {ARGS.data_port} --rate-div 2")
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
