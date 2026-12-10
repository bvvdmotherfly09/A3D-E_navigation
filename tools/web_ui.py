#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""最简本地 Web UI：GNSS + 下位机底盘 + MID360s 雷达，浏览器打开就能看。
单文件；串口部分零依赖，雷达部分可选（装了 ROS 2 才有）。

    python3 web_ui.py                 # 然后浏览器开 http://<板子IP>:8080/
    python3 web_ui.py --port 9000
    python3 web_ui.py --no-gnss       # 只看底盘和雷达
    python3 web_ui.py --no-lidar      # 不看雷达（没装/没起 ROS 时）

页面每秒刷新一次。串口拔了/没插不影响页面，会显示"未连接"并每 5 秒自动重试。
雷达是订阅 ROS 2 话题（/livox/lidar、/livox/imu）统计频率与点数，不参与建图，
所以驱动要自己另外起：ros2 launch livox_ros_driver2 msg_MID360s_launch.py
注意：同一个串口同时只能被一个进程打开，别和别的脚本抢。
"""

from __future__ import annotations

import argparse
import json
import os
import select
import signal
import subprocess
import sys
import socket
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

REMOTE_STOP = True          # 是否允许 POST /estop 远程紧急停机
NO_CHASSIS = False          # --no-chassis：串口归 lower_bridge，本进程不得再写
WEB_PORT = 8080             # 本机 web 端口（随数据包上报，PC 据此转发停机）

SPEED = {4800: termios.B4800, 9600: termios.B9600, 19200: termios.B19200,
         38400: termios.B38400, 57600: termios.B57600, 115200: termios.B115200}

STATE: dict = {"gnss": None, "chassis": None, "lidar": None,
               "errs": [], "time": "--"}
LOCK = threading.Lock()


def set_state(**kw) -> None:
    with LOCK:
        STATE.update(kw)


# 底盘串口句柄 + 锁：让采集线程和 HTTP 线程（紧急停机）安全共用
CHASSIS: dict = {"port": None, "lock": threading.Lock()}


def chassis_cmd(cmd: str, wait: float = 0.6) -> list[str] | None:
    """从任意线程给底盘发一条命令并收集回复（紧急停机用）。"""
    with CHASSIS["lock"]:
        port = CHASSIS["port"]
        if port is None:
            return None
        try:
            port.write(cmd)
        except OSError:
            return None
        lines: list[str] = []
        end = time.monotonic() + wait
        while time.monotonic() < end:
            try:
                got = port.lines(max(0.05, min(0.2, end - time.monotonic())))
            except OSError:
                break
            lines.extend(got)
            if any(x.startswith(("OK", "ERR")) for x in got):
                break
        return lines


# --------------------------------------------------------------------------- #
# 串口
# --------------------------------------------------------------------------- #
class Port:
    """8N1 raw 串口，按行读。"""

    def __init__(self, path: str, baud: int):
        self.fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attr = termios.tcgetattr(self.fd)
        iflag, oflag, cflag, lflag, _i, _o, cc = attr
        iflag &= ~(termios.IGNBRK | termios.BRKINT | termios.PARMRK | termios.ISTRIP
                   | termios.INLCR | termios.IGNCR | termios.ICRNL
                   | termios.IXON | termios.IXOFF)
        oflag &= ~termios.OPOST
        lflag &= ~(termios.ECHO | termios.ECHONL | termios.ICANON
                   | termios.ISIG | termios.IEXTEN)
        cflag &= ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS)
        cflag |= termios.CS8 | termios.CREAD | termios.CLOCAL
        cc[termios.VMIN] = 0
        cc[termios.VTIME] = 0
        sp = SPEED[baud]
        termios.tcsetattr(self.fd, termios.TCSANOW,
                          [iflag, oflag, cflag, lflag, sp, sp, cc])
        self.buf = b""

    def lines(self, timeout: float = 0.5) -> list[str]:
        out, end = [], time.monotonic() + timeout
        while True:
            left = max(0.0, end - time.monotonic())
            if not select.select([self.fd], [], [], left)[0]:
                break
            try:
                chunk = os.read(self.fd, 4096)
            except (BlockingIOError, OSError):
                break
            if not chunk:
                break
            self.buf += chunk
            while b"\n" in self.buf:
                raw, _, self.buf = self.buf.partition(b"\n")
                text = raw.decode("ascii", "ignore").strip()
                if text:
                    out.append(text)
        return out

    def write(self, text: str) -> None:
        os.write(self.fd, (text + "\n").encode())

    def close(self) -> None:
        try:
            os.close(self.fd)
        except OSError:
            pass


# --------------------------------------------------------------------------- #
# 解析
# --------------------------------------------------------------------------- #
def dm2deg(value: str, hemi: str):
    """ddmm.mmmm -> 十进制度"""
    dot = value.find(".")
    if dot < 3:
        return None
    try:
        deg = float(value[: dot - 2]) + float(value[dot - 2:]) / 60.0
    except ValueError:
        return None
    return round(-deg if hemi in ("S", "W") else deg, 7)


class Gnss:
    FIX = {"0": "未定位", "1": "单点定位", "2": "差分定位", "3": "PPS",
           "4": "RTK 固定", "5": "RTK 浮点", "6": "航位推算"}

    def __init__(self):
        self.d: dict = {"fix": "未定位", "sats": 0, "used": 0, "lat": None,
                        "lon": None, "alt": None, "speed": None,
                        "course": None, "hdop": None, "utc": "--",
                        "antenna": "--"}
        self._view: dict[str, int] = {}   # 本轮各星座可见卫星数

    def feed(self, line: str) -> None:
        if not line.startswith("$"):
            return
        p = line[1:].split("*")[0].split(",")
        t = p[0]
        try:
            if t.endswith("GGA") and len(p) > 9:
                self.d["fix"] = self.FIX.get(p[6], "未知")
                self.d["used"] = int(p[7]) if p[7].isdigit() else 0
                self.d["hdop"] = float(p[8]) if p[8] else None
                self.d["alt"] = float(p[9]) if p[9] else None
                self.d["lat"] = dm2deg(p[2], p[3]) if p[2] else None
                self.d["lon"] = dm2deg(p[4], p[5]) if p[4] else None
                self.d["utc"] = (f"{p[1][:2]}:{p[1][2:4]}:{p[1][4:6]}"
                                 if len(p[1]) >= 6 else "--")
            elif t.endswith("GSV") and len(p) > 3:
                self._view[t[:2]] = int(p[3]) if p[3].isdigit() else 0
                self.d["sats"] = sum(self._view.values())
            elif t.endswith("RMC") and len(p) > 8:
                knots = float(p[7]) if p[7] else None
                if knots is not None and p[2] != "V":
                    self.d["speed"] = round(knots * 0.514444, 2)
                self.d["course"] = float(p[8]) if p[8] else None
            elif t.endswith("TXT") and len(p) > 4:
                self.d["antenna"] = p[4] or "--"
        except (ValueError, IndexError):
            pass

    def reset_cycle(self) -> None:
        """每轮先把本轮要重算的字段清掉，避免数据过期。"""
        self._view.clear()
        self.d["sats"] = 0


def parse_status(line: str) -> dict:
    """STATUS state=0 yaw=-9.6 ready=1 yawv=1 age=0 dirv=0 -> dict"""
    out = {"raw": line}
    for tok in line.split()[1:]:
        k, _, v = tok.partition("=")
        if k:
            try:
                out[k] = float(v) if "." in v else int(v)
            except ValueError:
                out[k] = v
    return out


# --------------------------------------------------------------------------- #
# 采集线程
# --------------------------------------------------------------------------- #
def collector(gnss_port, gnss_baud, chassis_port, chassis_baud,
              use_gnss: bool, use_chassis: bool) -> None:
    gnss = Gnss()
    g_link = c_link = None
    g_err = c_err = ""
    retry = 0.0

    while True:
        errs = []
        now = time.monotonic()

        # --- GNSS ---
        if use_gnss:
            if g_link is None and now >= retry:
                try:
                    g_link, g_err = Port(gnss_port, gnss_baud), ""
                    print(f"[gnss] 打开 {gnss_port} @ {gnss_baud}", flush=True)
                except OSError as exc:
                    g_err = f"{gnss_port}: {exc.strerror or exc}"
            if g_link is not None:
                try:
                    gnss.reset_cycle()
                    for line in g_link.lines(0.6):
                        gnss.feed(line)
                except OSError as exc:
                    g_err = str(exc)
                    g_link.close()
                    g_link = None
            if g_link is None:
                errs.append(f"GNSS 未连接（{g_err}）")

        # --- 底盘 ---
        chassis = None
        if use_chassis:
            if c_link is None and now >= retry:
                try:
                    c_link, c_err = Port(chassis_port, chassis_baud), ""
                    CHASSIS["port"] = c_link
                    print(f"[chassis] 打开 {chassis_port} @ {chassis_baud}", flush=True)
                except OSError as exc:
                    c_err = f"{chassis_port}: {exc.strerror or exc}"
                    CHASSIS["port"] = None
            if c_link is not None:
                try:
                    with CHASSIS["lock"]:
                        c_link.write("?")
                        for line in c_link.lines(0.4):
                            if line.startswith("STATUS"):
                                chassis = parse_status(line)
                                break
                    if chassis is None:
                        errs.append("底盘：'?' 无回复")
                except OSError as exc:
                    c_err = str(exc)
                    c_link.close()
                    c_link = None
            if c_link is None:
                errs.append(f"底盘未连接（{c_err}）")

        if g_link is None or (use_chassis and c_link is None):
            retry = time.monotonic() + 5.0
        else:
            retry = 0.0

        with LOCK:
            STATE["gnss"] = gnss.d if use_gnss else None
            STATE["chassis"] = chassis
            STATE["errs"] = errs
            STATE["time"] = time.strftime("%H:%M:%S")
        time.sleep(0.2)


# --------------------------------------------------------------------------- #
# ROS 访问层：进程内常驻节点（快）+ 独立进程 CLI 兜底（一定走得通）
# --------------------------------------------------------------------------- #
# 踩过的坑（2026-12-10 实机）：rclpy 默认在 init 时装自己的信号处理器
# （SignalHandlerOptions.ALL = SIGINT + SIGTERM）。于是
#
#     pkill(SIGTERM) web_ui.py
#       → 进程**不退出**，只是 rcl_shutdown 了上下文
#       → lidar_watch 的 spin 抛 ExternalShutdownException → finally 里
#         destroy_node + rclpy.shutdown
#       → HTTP 页面照旧（serve_forever 在另一个线程）、任务启停照旧（纯子进程 +
#         闩锁文件）——**但进程内的 client/publisher 全废**：
#         "cannot use Destroyable because destruction was requested"
#       → 「清空地图」「前往目标」永远失败；更糟的是这僵尸进程占着 8080，
#         下次 run_a3de.sh 起的 web_ui 抢不到端口直接退出，PC 连的还是僵尸页。
#
# 三条修法，缺一不可：
#   1. `rclpy.init(signal_handler_options=NO)` —— 信号还给我们自己，
#      SIGTERM 能真的杀掉进程（见 main 里的 _install_signals）；
#   2. 节点死掉时**不**再连累整个上下文，而是标记 dead，让 C 端调用改走
#      `a3d_ros_cli.py`（独立进程，见 _ros_cli）；
#   3. 端口被占用时明确报错退出，不装死（见 main）。
ROS = {"node": None, "ok": False, "why": "", "lock": threading.Lock(),
       "dead_since": 0.0}


def ros_alive() -> bool:
    """进程内的监控节点还能用吗？（被 shutdown / 被 destroy 都算不能）"""
    with ROS["lock"]:
        node, ok = ROS["node"], ROS["ok"]
    if not ok or node is None:
        return False
    try:
        import rclpy

        return bool(rclpy.ok())
    except Exception:  # noqa: BLE001
        return False


def ros_state() -> str:
    if ros_alive():
        return "ok"
    with ROS["lock"]:
        why = ROS["why"]
    return why or "dead"


def _is_dead_ros(exc: BaseException) -> bool:
    """这个异常是不是"ROS 上下文已经没了"（而不是业务失败）。"""
    txt = f"{type(exc).__name__}: {exc}"
    for pat in ("Destroyable", "destruction was requested", "InvalidHandle",
                "context is not valid", "rcl_shutdown", "not initialized",
                "has been shut down"):
        if pat.lower() in txt.lower():
            return True
    return False


def _mark_ros_dead(why: str) -> None:
    with ROS["lock"]:
        if ROS["ok"]:
            print(f"[ROS] 监控节点失效（{why}）→ 清图/导航改用独立进程兜底",
                  flush=True)
        ROS["ok"] = False
        ROS["why"] = why
        ROS["dead_since"] = ROS["dead_since"] or time.time()


def _ros_cli(args: list[str], timeout: float = 12.0) -> dict:
    """在**独立进程**里跑一次 ROS 动作（a3d_ros_cli.py），返回它的 JSON。

    主进程的 rclpy 上下文死了也能用 —— 这就是兜底的意义。
    """
    exe = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       "a3d_ros_cli.py")
    if not os.path.isfile(exe):
        return {"ok": False, "reason": "cli_missing",
                "error": f"缺少兜底脚本 {exe}（tools/a3d_ros_cli.py 没拷到板端？）"}
    cmd = [sys.executable, exe] + args
    try:
        p = subprocess.run(cmd, env=_ros_env(), capture_output=True,
                           text=True, timeout=timeout)
    except subprocess.TimeoutExpired:
        return {"ok": False, "reason": "timeout",
                "error": f"兜底进程 {timeout:.0f}s 没返回"}
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "reason": "cli_error", "error": str(exc)}
    out = (p.stdout or "").strip().splitlines()
    for line in reversed(out):
        line = line.strip()
        if not line.startswith("{"):
            continue
        try:
            return json.loads(line)
        except ValueError:
            continue
    tail = ((p.stdout or "") + (p.stderr or "")).strip().splitlines()[-3:]
    return {"ok": False, "reason": "cli_error",
            "error": " | ".join(tail) or f"退出码 {p.returncode}"}


# --------------------------------------------------------------------------- #
# 雷达（可选）：订阅 /livox/lidar 与 /livox/imu，只统计频率/点数/消息数
# 不硬编码消息类型（xfer_format 0=PointCloud2，1=livox CustomMsg 都能吃）
# --------------------------------------------------------------------------- #
# 常驻的 /goal_pose 发布器：由 lidar_watch 里的 monitor 节点创建。
# 以前下发目标是 subprocess 起一次 `ros2 topic pub --once`：发完立刻退出，
# 既可能撞上发现竞态丢消息，又把 stdout/stderr 丢进 DEVNULL —— 失败完全看不见，
# 日志还照样打印「已下发目标」。现在改成常驻发布器 + 等 A3D 回显确认。
GOAL_PUB = {"pub": None, "lock": threading.Lock(), "a3d_goal": None,
            "last_error": ""}


def publish_goal(x: float, y: float, wait_s: float = 2.5) -> dict:
    """把目标发给 A3D，并等它通过 /a3d/status 回显确认。

    常驻发布器（快）→ 失败/节点已死则改走独立进程（a3d_ros_cli.py goal）。
    """
    with GOAL_PUB["lock"]:
        pub = GOAL_PUB["pub"]
    sent = False
    err = ""
    if pub is not None and ros_alive():
        try:
            from geometry_msgs.msg import PoseStamped

            msg = PoseStamped()
            msg.header.frame_id = 'map'
            msg.pose.position.x = float(x)
            msg.pose.position.y = float(y)
            msg.pose.orientation.w = 1.0
            for _ in range(5):             # 连发几次，绕开刚启动时的发现延迟
                pub.publish(msg)
                time.sleep(0.1)
            sent = True
        except Exception as exc:  # noqa: BLE001
            err = f"发布 /goal_pose 失败: {exc}"
            if _is_dead_ros(exc):
                _mark_ros_dead(f"publish_goal: {exc}")
    elif pub is None:
        err = "web_ui 的 ROS 监控节点没起来（用了 --no-lidar？或没 source ROS）"

    if not sent:
        # 兜底：独立进程发目标。慢 ~2 s，但不受主进程上下文死活影响。
        r = _ros_cli(["goal", repr(float(x)), repr(float(y)), "--frame", "map"])
        if not r.get("ok"):
            return {"ok": False, "via": "cli",
                    "error": (err + "；兜底也失败: " if err else "下发失败: ")
                             + f"{r.get('error') or r.get('reason')}"}
        print(f"[GOTO] 兜底进程已发目标 ({x:.2f}, {y:.2f})", flush=True)

    # 等 A3D 回显（它的 /a3d/status 里现在带 goal 字段）
    end = time.time() + wait_s
    while time.time() < end:
        with GOAL_PUB["lock"]:
            g = GOAL_PUB["a3d_goal"]
        if g and abs(g[0] - x) < 0.05 and abs(g[1] - y) < 0.05:
            return {"ok": True, "confirmed": True,
                    "via": "publisher" if sent else "cli"}
        time.sleep(0.1)
    return {"ok": True, "confirmed": False,
            "via": "publisher" if sent else "cli"}


# --------------------------------------------------------------------------- #
# 清空 local-map（搬运机器人之后用）：常驻的 /a3d/clear_map 客户端。
# V3 里这个服务是**复位**（重启 a3d_e_node + a3d_odom，见 pc_telemetry），
# 因为图在 a3d_e_node 进程内、旧目标也绑在旧坐标系上，没有"只清一部分"的接口。
# 这里只负责转发；快路是常驻 client，慢路是独立进程兜底。
CLEAR_MAP = {"client": None, "lock": threading.Lock(), "last": "", "last_at": 0.0}


def clear_map(timeout: float = 8.0) -> dict:
    """调用板端 /a3d/clear_map（复位）。

    返回值：{ok, reason, action, killed, msg, via}
    两条路：
      · 常驻 client（<1 s）—— 只在 web_ui 的 ROS 节点健康时可用；
      · `a3d_ros_cli.py service`（2–4 s）—— 节点被 shutdown 过也能清图，
        因为它是独立进程，不共享本进程那个已经死掉的 rclpy 上下文。
    """
    payload: dict | None = None
    with CLEAR_MAP["lock"]:
        cli = CLEAR_MAP["client"]

    if cli is not None and ros_alive():
        payload = _clear_map_via_client(cli, timeout)
        if payload is not None and payload.get("reason") != "ros_node_dead":
            return _finish_clear(payload)

    r = _ros_cli(["service", "/a3d/clear_map", "std_srvs/srv/Trigger",
                  "--timeout", repr(float(timeout))], timeout=timeout + 8.0)
    if not r.get("ok"):
        return _finish_clear({"ok": False, "via": "cli",
                              "reason": r.get("reason") or "cli_error",
                              "error": r.get("error") or ""})
    info: dict = {"ok": False, "via": "cli"}
    try:
        info.update(json.loads(r.get("message") or "{}"))
    except Exception:  # noqa: BLE001
        info["msg"] = r.get("message")
    if "ok" not in info or not isinstance(info.get("ok"), bool):
        info["ok"] = bool(r.get("success"))
    if not info.get("ok") and not info.get("reason"):
        info["reason"] = "rejected"
    return _finish_clear(info)


def _clear_map_via_client(cli, timeout: float) -> dict | None:
    """常驻 client 这条路。返回 None 表示"节点已死，请走兜底"。"""
    from std_srvs.srv import Trigger

    try:
        if not cli.wait_for_service(timeout_sec=min(2.0, timeout)):
            return {"ok": False, "reason": "service_unavailable", "via": "client",
                    "error": "/a3d/clear_map 不存在：A3D-E 在跑吗？"}
        fut = cli.call_async(Trigger.Request())
        end = time.time() + timeout
        while not fut.done() and time.time() < end:
            time.sleep(0.02)
        if not fut.done():
            return {"ok": False, "reason": "timeout", "via": "client",
                    "error": f"{timeout:.1f}s 内没有响应"
                             f"（板端复位要杀两个进程，可能 >2 s）"}
        res = fut.result()
    except Exception as exc:  # noqa: BLE001
        if _is_dead_ros(exc):
            _mark_ros_dead(f"clear_map: {exc}")
            return {"ok": False, "reason": "ros_node_dead", "via": "client",
                    "error": str(exc)}
        return {"ok": False, "reason": "exception", "via": "client",
                "error": str(exc)}

    payload: dict = {"ok": bool(res.success), "reason": "", "via": "client"}
    try:
        info = json.loads(res.message or "{}")
        payload.update(info)
        payload["reason"] = "" if payload.get("ok") else info.get("reason", "")
        payload["via"] = "client"
    except Exception:  # noqa: BLE001
        payload["msg"] = res.message
    return payload


def _finish_clear(payload: dict) -> dict:
    payload["msg"] = payload.get("msg") or _clear_map_msg(payload)
    with CLEAR_MAP["lock"]:
        CLEAR_MAP["last"] = payload["msg"]
        CLEAR_MAP["last_at"] = time.time()
    print(f"[MAP] {payload['msg']}（via {payload.get('via', '?')}）", flush=True)
    return payload


def _clear_map_msg(p: dict) -> str:
    if p.get("ok"):
        killed = p.get("killed") or []
        tail = f"，重启目标 {len(killed)} 个" if killed else ""
        return f"已复位：{p.get('msg') or 'A3D-E 与里程计正在重启'}{tail}"
    reason = p.get("reason") or ""
    table = {
        "moving": "车还在动（旧版限制；新版会自动先停车再清图）",
        "scanning": "正在 360° 扫描，扫描结束后再清",
        "map_disabled": "板端 map_enabled=false，没有可清的地图",
        "reset_disabled": "板端 map_reset_mode=none：V3 的图在 a3d_e_node 里，"
                          "只能复位重启才清得掉",
        "no_match": "板端找不到要重启的进程（pkill 全 miss）—— "
                    "a3d_e_node/a3d_odom 是别的路径起的？看 telemetry.log",
        "ros_unavailable": "ROS 不可用（web_ui 用 --no-lidar 启动？或没 source ROS）",
        "service_unavailable": "/a3d/clear_map 服务不存在（a3d_e_node / "
                               "a3d_pc_telemetry 没跑？）",
        "cli_missing": "缺少兜底脚本 a3d_ros_cli.py（tools/ 没拷到板端？）",
        "timeout": "板端没在超时内响应（复位要杀进程，给它 8 s）",
        "rejected": "板端拒绝了复位（看 telemetry.log 的原因）",
    }
    return table.get(reason) or (p.get("error") or f"清图失败（{reason or '未知'}）")


def lidar_watch() -> None:
    try:
        import rclpy
        from rclpy.qos import (DurabilityPolicy, QoSProfile,
                               ReliabilityPolicy, qos_profile_sensor_data)
        from rosidl_runtime_py.utilities import get_message
    except Exception as exc:  # noqa: BLE001 - 没装 ROS 或没 source
        set_state(lidar={"status": "ROS 不可用，先 source /opt/ros/$ROS_DISTRO/setup.bash",
                         "detail": f"{type(exc).__name__}: {exc}"})
        return

    # 关键：**不让 rclpy 接管 SIGINT/SIGTERM**。
    # 默认（SignalHandlerOptions.ALL）会把 SIGTERM 变成"只 shutdown 上下文"，
    # 进程不死 → 变成僵尸页面（见文件里 ROS 访问层的注释）。信号由 main()
    # 里的 _install_signals 自己处理，收到就干净退出。
    try:
        from rclpy.signals import SignalHandlerOptions

        rclpy.init(args=None, signal_handler_options=SignalHandlerOptions.NO)
    except (TypeError, ImportError):     # 老版本 rclpy 没有这个参数
        rclpy.init(args=None)
    node = rclpy.create_node("a3d_web_ui_monitor")
    stats = {k: {"n": 0, "ts": [], "size": 0} for k in ("lidar", "imu")}
    kinds: dict = {}
    subs: dict = {}
    topics = (("/livox/lidar", "lidar"), ("/livox/imu", "imu"))

    # 常驻目标发布器：进程一启动就建好，用户点「前往目标」时早已完成发现/匹配
    try:
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String as _String

        goal_qos = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        with GOAL_PUB["lock"]:
            GOAL_PUB["pub"] = node.create_publisher(
                PoseStamped, '/goal_pose', goal_qos)

        def on_a3d_status(msg: _String) -> None:
            """记录 A3D 当前目标，用来确认下发是否真的生效。"""
            try:
                d = json.loads(msg.data)
                g = d.get('goal')
                if g:
                    with GOAL_PUB["lock"]:
                        GOAL_PUB["a3d_goal"] = (float(g[0]), float(g[1]))
            except Exception:  # noqa: BLE001 - 状态串不是 JSON 就忽略
                pass

        node.create_subscription(_String, '/a3d/status', on_a3d_status, 10)
    except Exception as exc:  # noqa: BLE001
        with GOAL_PUB["lock"]:
            GOAL_PUB["last_error"] = f"{type(exc).__name__}: {exc}"
        print(f"[GOAL] 目标发布器创建失败: {exc}", flush=True)

    # 常驻清图服务客户端（搬运机器人后一键复位）
    try:
        from std_srvs.srv import Trigger

        with CLEAR_MAP["lock"]:
            CLEAR_MAP["client"] = node.create_client(Trigger, '/a3d/clear_map')
    except Exception as exc:  # noqa: BLE001
        print(f"[MAP] 清图客户端创建失败: {exc}", flush=True)

    with ROS["lock"]:
        ROS["node"] = node
        ROS["ok"] = True
        ROS["why"] = ""
    print("[ROS] 监控节点就绪（清图/目标走常驻 client，必要时自动兜底 CLI）",
          flush=True)

    def cb_for(key):
        # raw=True：回调收到的是序列化字节，不做反序列化。
        # 20k 点的 CustomMsg 在 Python 里反序列化要 ~150 ms，会把 10 Hz 拖成 6 Hz。
        def cb(data):
            s = stats[key]
            s["n"] += 1
            s["size"] = len(data)
            s["ts"].append(time.time())
            del s["ts"][:-30]
        return cb

    def publish():
        """订阅 + 统计：驱动晚起也能自动挂上；1 Hz 刷新一次页面数据。"""
        types = dict(node.get_topic_names_and_types())
        for topic, key in topics:
            if key not in subs and types.get(topic):
                try:
                    subs[key] = node.create_subscription(
                        get_message(types[topic][0]), topic, cb_for(key),
                        qos_profile_sensor_data, raw=True)
                    kinds[key] = types[topic][0].replace("msg/", "")
                except Exception:  # noqa: BLE001 - 类型还没注册好，下轮再试
                    pass
        now, out = time.time(), {}
        for key in ("lidar", "imu"):
            s = stats[key]
            ts = s["ts"]
            hz = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
            out[key] = {"hz": round(hz, 1), "n": s["n"], "size": s["size"],
                        "type": kinds.get(key, ""),
                        "age": round(now - ts[-1], 1) if ts else None}
        out["status"] = ("运行中" if subs else
                         "等待话题（驱动没起？ros2 launch livox_ros_driver2 "
                         "msg_MID360s_launch.py）")
        set_state(lidar=out)

    node.create_timer(1.0, publish)
    try:
        publish()
        rclpy.spin(node)
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 时 rclpy 抛 ExternalShutdownException，这属于正常退出。
        # 原来会把它当成故障写进页面（显示「雷达监控异常：」后面还什么都没有），
        # 正常停机时吓人一跳，所以这里只报真正的错误。
        if type(exc).__name__ not in ('ExternalShutdownException',
                                      'KeyboardInterrupt'):
            set_state(lidar={"status": f"雷达监控异常：{exc}"})
            _mark_ros_dead(f"spin: {type(exc).__name__}: {exc}")
        else:
            _mark_ros_dead(f"上下文被 shutdown（{type(exc).__name__}）")
    finally:
        # **不要**在这里 destroy_node / rclpy.shutdown：
        # 图传、目标、清图都共用这一份上下文，销毁它 = 把页面上所有 ROS 功能
        # 变成 "cannot use Destroyable"（这一步就是原来那个坑）。
        # 进程退出由 main() 统一收尾；真死了就让调用方走 CLI 兜底。
        with ROS["lock"]:
            ROS["ok"] = False
            if not ROS["why"]:
                ROS["why"] = "lidar_watch 退出"



# --------------------------------------------------------------------------- #
# 任务控制：从 PC 网页启停自主运动
# --------------------------------------------------------------------------- #
def _ros_env():
    env = dict(os.environ)
    env.setdefault("ROS_LOG_DIR", "/home/cat/work_space_A3DE/.ros_log")
    env.setdefault("ROS_HOME", "/home/cat/work_space_A3DE/.ros_home")
    return env


ESTOP_FILE = "/home/cat/work_space_A3DE/.estop"

# --------------------------------------------------------------------------- #
# ROSBAG 录制
# --------------------------------------------------------------------------- #
BAG_ROOT = "/home/cat/work_space_A3DE/bags"

# 想录的话题：点云 / IMU / 里程计 / TF / GNSS / A3D 势场与决策 / SS-Map。
# 启动时按"当前真存在的话题"过滤，不存在的跳过（比如没起 FAST-LIO 就没有
# /cloud_registered），免得 rosbag 因为话题不存在报错。
BAG_TOPICS = [
    "/livox/lidar",            # 点云（PointCloud2）
    "/livox/imu",              # IMU
    "/cloud_registered",       # FAST-LIO 已配准点云（起了才有）
    "/odom",                   # 里程计
    "/tf", "/tf_static",       # 坐标变换
    "/gnss/fix",               # GNSS 定位解
    "/gnss/status",            # GNSS 搜星/状态串
    "/a3d/status",             # A3D 决策：state/theta/v_ratio/h/flatness/candidates/goal/位姿
    "/a3d/sectors",            # 24 扇区势场（导航势场的原始数值）
    "/a3d/theta", "/a3d/v_ratio",
    "/a3d/markers",            # 势场/候选方向可视化
    "/a3d/ssmap",              # SS-Map（局部 2.5D 高程面）
    "/a3d/motion_setpoint",    # 发给底盘的速度
    "/cmd_vel",
    "/a3d/map_cleared",        # 清图事件（谁在什么时候清了多少 cell）
    "/odom/status",            # 里程计/定位健康度（GNSS 门控状态、被拒次数）
    # ---- V3（无 LIO）新增：标定要用的都在这里 -------------------------
    "/a3d/status_raw",         # 节点原始 status（带 source，未合并门控字段）
    "/a3d/odometry",           # 规划器输出的位姿（ENU/odom 系，帧内带 frame_id）
    "/a3d/body_odom",          # 车体里程计（odom 系 + TF odom->base_link 的真身）
    "/a3d/odom_cmd",           # 编码器实测位移 [d_m, d_theta, v, w] ← 标定必需
    "/a3d/local_map",          # 节点内 2.5D 局部图（SourceV15 直接发）
    "/a3d_e/status",           # A3D-E 逃逸状态 + field_blind ← 判断"不停车"
]

BAG = {"proc": None, "dir": "", "started": 0.0, "topics": [], "skipped": [],
       "log": "", "meta": {}, "error": ""}
BAG_LOCK = threading.Lock()


def _ros_topic_list() -> set:
    """当前真实存在的话题名（用 ros2 topic list，失败就返回空集）。"""
    import subprocess
    try:
        out = subprocess.run(["ros2", "topic", "list"], env=_ros_env(),
                             capture_output=True, text=True, timeout=8)
        return {ln.strip() for ln in out.stdout.splitlines() if ln.strip()}
    except Exception:  # noqa: BLE001
        return set()


def bag_status() -> dict:
    """给页面用：是否在录、目录、时长、大小、实际录了哪些话题。"""
    with BAG_LOCK:
        proc, d = BAG["proc"], BAG["dir"]
        started = BAG["started"]
        topics = list(BAG["topics"])
        skipped = list(BAG["skipped"])
        err = BAG["error"]
        log = BAG["log"]
    running = proc is not None and proc.poll() is None
    size_mb = 0.0
    if d and os.path.isdir(d):
        total = 0
        for root, _dirs, files in os.walk(d):
            for f in files:
                try:
                    total += os.path.getsize(os.path.join(root, f))
                except OSError:
                    pass
        size_mb = total / 1e6
    return {"running": running,
            "dir": d,
            "duration_s": round(time.time() - started, 1) if started else 0.0,
            "size_mb": round(size_mb, 1),
            "topics": topics, "skipped": skipped,
            "log": log, "error": err}


def bag_start(tag: str = "") -> tuple[bool, str]:
    """开始录 bag：过滤话题 → 建目录 → 起 ros2 bag record。"""
    import signal  # noqa: F401 - 停止时用
    import subprocess

    with BAG_LOCK:
        cur = BAG["proc"]
        if cur is not None and cur.poll() is None:
            return False, f"已经在录制：{BAG['dir']}"

    # 磁盘余量：点云 10 Hz 约 4 MB/s ≈ 240 MB/分钟，至少留 2 GB
    try:
        st = os.statvfs(BAG_ROOT if os.path.isdir(BAG_ROOT) else "/home/cat")
        free_gb = st.f_bavail * st.f_frsize / 1e9
        if free_gb < 2.0:
            return False, f"磁盘只剩 {free_gb:.1f} GB，不够录（建议先清 bags/）"
    except OSError:
        free_gb = float("nan")

    avail = _ros_topic_list()
    if not avail:
        return False, "拿不到话题列表（ros2 topic list 失败）—— 板子终端 source 过 ROS 环境吗？"
    use = [t for t in BAG_TOPICS if t in avail]
    skipped = [t for t in BAG_TOPICS if t not in avail]
    if not use:
        return False, "一个要录的话题都不存在，先确认雷达/A3D 起来了"

    os.makedirs(BAG_ROOT, exist_ok=True)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    suffix = f"_{tag}" if tag else ""
    bag_dir = os.path.join(BAG_ROOT, f"a3d_{stamp}{suffix}")
    os.makedirs(bag_dir, exist_ok=True)
    log_path = os.path.join(bag_dir, "record.log")

    # -o <dir>/bag：rosbag2 会在该路径下生成 bag/ 子目录（.db3 + metadata.yaml），
    # 这样同一个目录里还能并排放 meta.json 和日志，方便整包拷走分析。
    cmd = ["ros2", "bag", "record", "-o", os.path.join(bag_dir, "bag")] + use
    print(f"[BAG] 开始录制 → {bag_dir}\n      话题 {len(use)} 个: {' '.join(use)}"
          + (f"\n      跳过（不存在）: {' '.join(skipped)}" if skipped else ""),
          flush=True)
    try:
        log_fh = open(log_path, "w")
        proc = subprocess.Popen(cmd, env=_ros_env(), stdout=log_fh,
                                stderr=subprocess.STDOUT)
    except Exception as exc:  # noqa: BLE001
        return False, f"启动 ros2 bag record 失败: {exc}"

    # 记一份元信息，方便以后对着 bag 做数据分析
    meta = {"created": time.strftime("%Y-%m-%d %H:%M:%S"),
            "topics": use, "skipped": skipped,
            "note": "message 自身 header.stamp 与 rosbag 记录时间都在 bag 里；"
                    "gnss/status 与 a3d/status 是 JSON 字符串，按字符串解析",
            "a3d_params": "见 a3d_node 启动参数 / tools/A3D_RUNBOOK.md",
            "free_gb_at_start": round(free_gb, 1) if free_gb == free_gb else None}
    try:
        with open(os.path.join(bag_dir, "meta.json"), "w") as fh:
            json.dump(meta, fh, ensure_ascii=False, indent=2)
    except OSError:
        pass

    with BAG_LOCK:
        BAG.update({"proc": proc, "dir": bag_dir, "started": time.time(),
                    "topics": use, "skipped": skipped, "log": log_path,
                    "meta": meta, "error": ""})
    return True, (f"已开始录制 → {bag_dir}（{len(use)} 个话题"
                  + (f"，跳过 {len(skipped)} 个不存在" if skipped else "") + "）")


def bag_stop() -> tuple[bool, str]:
    """停止录制：给 ros2 bag record 发 SIGINT，等它写元数据收尾。"""
    import signal

    with BAG_LOCK:
        proc, d = BAG["proc"], BAG["dir"]
    if proc is None or proc.poll() is not None:
        with BAG_LOCK:
            BAG["proc"] = None
        return False, "当前没有在录制"

    dur = time.time() - (BAG["started"] or time.time())
    print(f"[BAG] 停止录制（已录 {dur:.0f}s）→ 发 SIGINT", flush=True)
    try:
        proc.send_signal(signal.SIGINT)
    except Exception as exc:  # noqa: BLE001
        print(f"[BAG] 发 SIGINT 失败: {exc}", flush=True)
    # rosbag2 正常要几秒把 metadata.yaml / db3 收尾写完
    for _ in range(80):
        if proc.poll() is not None:
            break
        time.sleep(0.1)
    if proc.poll() is None:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except Exception:  # noqa: BLE001
            proc.kill()

    st = bag_status()
    with BAG_LOCK:
        BAG["proc"] = None
        BAG["started"] = 0.0
    if st["size_mb"] <= 0:
        note = _tail(BAG["log"], 3)
        print(f"[BAG] 停止后大小 0 MB，record.log 末尾: {note}", flush=True)
        return False, f"已停止，但 bag 是空的（0 MB）——看 {BAG['log']}"
    print(f"[BAG] 已停止：{d}  时长 {dur:.0f}s  大小 {st['size_mb']} MB", flush=True)
    return True, (f"已停止录制：时长 {dur:.0f}s，大小 {st['size_mb']} MB → {d}")


def _tail(path: str, n: int = 3) -> str:
    try:
        with open(path, "r", errors="replace") as fh:
            return " | ".join(fh.read().strip().splitlines()[-n:])
    except OSError:
        return ""


def mission_stop() -> str:
    """停止：**拉停机闩锁** + 给底盘发 S。

    本项目只做"目标点导航"，没有自主探索进程；「停止」就是停车。
    A3D 是反应式控制器，会一直往 /a3d/motion_setpoint 发速度，所以必须靠
    闩锁让 lower_bridge 停发（见 a3d_nav/lower_bridge.py 的 _estop_active）。
    """
    try:
        with open(ESTOP_FILE, "w") as fh:
            fh.write(str(time.time()))
    except OSError as exc:
        chassis_cmd("S")
        return f"停机闩锁写入失败（底盘仍收到 S）: {exc}"
    chassis_cmd("S")
    print("[MISSION] 已拉停机闩锁", flush=True)
    return "已停止：已拉停机闩锁（点「启动」可解除）"


def mission_start() -> str:
    """解除停机闩锁，让 A3D 按当前目标继续导航。"""
    try:
        os.remove(ESTOP_FILE)
    except FileNotFoundError:
        return "已就绪：本来就没有停机闩锁，A3D 按当前目标导航"
    except OSError as exc:
        return f"清除停机闩锁失败: {exc}"
    print("[MISSION] 已清除停机闩锁", flush=True)
    return "已启动：停机闩锁已解除，A3D 按当前目标导航"


def mission_status() -> dict:
    """给 PC 页面用：是否处于停机闩锁 + A3D 当前目标。"""
    with GOAL_PUB["lock"]:
        goal = GOAL_PUB["a3d_goal"]
    return {"estop": os.path.exists(ESTOP_FILE),
            "latch": os.path.exists(ESTOP_FILE),
            "goal": list(goal) if goal else None}


def goto_xy_msg(x: float, y: float, r: dict) -> str:
    """把 publish_goal 的结果翻成人话（日志与页面提示共用）。"""
    if not r.get("ok"):
        msg = f"下发失败: {r.get('error')}"
        print(f"[GOTO] {msg}", flush=True)
        return msg
    if r.get("confirmed"):
        print(f"[GOTO] /goal_pose x={x:.2f} y={y:.2f} 已确认", flush=True)
        return f"已下发目标 ({x:.2f}, {y:.2f}) m，A3D 已确认收到"
    print(f"[GOTO] /goal_pose x={x:.2f} y={y:.2f} 未确认（A3D 没回显）", flush=True)
    return (f"已发送目标 ({x:.2f}, {y:.2f}) m，但 2.5 秒内没收到 A3D 回显 —— "
            f"a3d_node 在跑吗？看 tail .a3d_run/a3d.log | grep 'new goal'")


def goto_xy(x: float, y: float) -> str:
    """兼容旧调用：下发目标并返回提示语。"""
    return goto_xy_msg(x, y, publish_goal(x, y))


def mission_home() -> str:
    """回原点（走 A3D 的 /goal_pose）。"""
    r = publish_goal(0.0, 0.0)
    if not r.get("ok"):
        return f"回原点失败: {r.get('error')}"
    if r.get("confirmed"):
        return "已下发回原点目标 (0, 0) m，A3D 已确认"
    return "已发送回原点目标 (0, 0) m，但 A3D 没回显（a3d_node 在跑吗）"
    return "已下发返回原点目标"



# --------------------------------------------------------------------------- #
# 页面
# --------------------------------------------------------------------------- #
PAGE = """<!DOCTYPE html><html lang="zh-CN"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>A3D 状态</title><style>
body{margin:0;background:#0f1216;color:#e6edf3;font:15px/1.6 -apple-system,"Noto Sans CJK SC",sans-serif}
.wrap{max-width:760px;margin:0 auto;padding:20px}
h1{font-size:17px;margin:0 0 4px}
.sub{color:#8b949e;font-size:12px;margin-bottom:16px}
.box{background:#171c22;border:1px solid #2a313a;border-radius:8px;padding:12px 16px;margin-bottom:12px}
.box h2{font-size:12px;color:#8b949e;margin:0 0 8px;font-weight:600;letter-spacing:.5px}
.r{display:flex;justify-content:space-between;padding:3px 0;font-variant-numeric:tabular-nums}
.r span:first-child{color:#8b949e}
.ok{color:#3fb950}.bad{color:#f85149}.big{font-size:19px;font-weight:600}
.err{color:#f85149;font-size:13px}
</style></head><body><div class="wrap">
<h1>A3D 状态</h1><div class="sub">每 1 秒刷新 · 更新于 <b id="t">--</b></div>

<div class="box"><h2>GNSS</h2>
  <div class="r"><span>定位</span><span class="big" id="fix">--</span></div>
  <div class="r"><span>卫星（可见 / 用于定位）</span><span id="sats">--</span></div>
  <div class="r"><span>纬度</span><span id="lat">--</span></div>
  <div class="r"><span>经度</span><span id="lon">--</span></div>
  <div class="r"><span>海拔 / HDOP</span><span id="alt">--</span></div>
  <div class="r"><span>速度 / 航向</span><span id="spd">--</span></div>
  <div class="r"><span>UTC / 天线</span><span id="utc">--</span></div>
</div>

<div class="box"><h2>下位机底盘</h2>
  <div class="r"><span>state</span><span class="big" id="cs">--</span></div>
  <div class="r"><span>yaw</span><span id="cyaw">--</span></div>
  <div class="r"><span>ready / yawv</span><span id="cr">--</span></div>
</div>

<div class="box"><h2>MID360s 雷达</h2>
  <div class="r"><span>状态</span><span class="big" id="lst">--</span></div>
  <div class="r"><span>点云频率 / 单帧大小</span><span id="lhz">--</span></div>
  <div class="r"><span>IMU 频率</span><span id="limu">--</span></div>
  <div class="r"><span>消息类型 / 累计帧</span><span id="lkind">--</span></div>
  <div class="r"><span>最近一帧</span><span id="lage">--</span></div>
</div>

<div class="err" id="err"></div>
</div>
<script>
const $=i=>document.getElementById(i);
const n=(v,d=2)=>(v===null||v===undefined||v==='')?'--':(typeof v==='number'?v.toFixed(d):v);
async function tick(){
  try{
    const d=await (await fetch('/data?t='+Date.now())).json();
    const g=d.gnss||{}, c=d.chassis||{};
    $('t').textContent=d.time;
    $('fix').textContent=g.fix||'--';
    $('fix').className='big '+((g.fix&&g.fix!=='未定位'&&g.fix!=='--')?'ok':'bad');
    $('sats').textContent=(g.sats??'--')+' / '+(g.used??'--');
    $('lat').textContent=n(g.lat,7);
    $('lon').textContent=n(g.lon,7);
    $('alt').textContent=n(g.alt,1)+' m / '+n(g.hdop,1);
    $('spd').textContent=n(g.speed,2)+' m/s / '+n(g.course,1)+'°';
    $('utc').textContent=(g.utc||'--')+' / '+(g.antenna||'--');
    $('cs').textContent=c.state===undefined?'--':'state='+c.state;
    $('cyaw').textContent=n(c.yaw,1)+'°';
    $('cr').textContent=(c.ready??'--')+' / '+(c.yawv??'--');
    const l=d.lidar||{}, lr=l.lidar||{}, li=l.imu||{}, kb=v=>v?(v/1024).toFixed(0)+' KB':'--';
    const online=lr.age!==null && lr.age!==undefined && lr.age<2;
    $('lst').textContent=online?'在线':(l.status||'离线');
    $('lst').className='big '+(online?'ok':'bad');
    $('lhz').textContent=n(lr.hz,1)+' Hz / '+kb(lr.size);
    $('limu').textContent=n(li.hz,1)+' Hz';
    $('lkind').textContent=(lr.type||'--')+' / '+(lr.n??'--');
    $('lage').textContent=lr.age===null||lr.age===undefined?'--':lr.age+' s 前';
    $('err').textContent=(d.errs||[]).join(' · ');
  }catch(e){ $('err').textContent='页面与板子断开：'+e; }
}
tick(); setInterval(tick,1000);
</script></body></html>
"""


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):  # noqa: N802
        path = self.path.split("?")[0]
        if path == "/":
            body = PAGE.encode()
            ctype = "text/html; charset=utf-8"
        elif path == "/data":
            with LOCK:
                snap = dict(STATE)
            snap["mission"] = mission_status()   # 本机页面也能看到闩锁/目标
            snap["bag"] = bag_status()           # 录制状态
            snap["ros"] = {"alive": ros_alive(), "state": ros_state()}
            body = json.dumps(snap, ensure_ascii=False).encode()
            ctype = "application/json; charset=utf-8"
        elif path == "/diag":
            # 台架/PC 排查用：ROS 节点还活着吗、清图客户端还有效吗、
            # 上一次复位的结果是什么。全绿才能说"清空地图"这条路是通的。
            with CLEAR_MAP["lock"]:
                with_cli = CLEAR_MAP["client"] is not None
                last, last_at = CLEAR_MAP["last"], CLEAR_MAP["last_at"]
            body = json.dumps({
                "ok": True,
                "port": WEB_PORT,
                "ros": {"alive": ros_alive(), "state": ros_state()},
                "clear_map": {"client": with_cli, "last": last,
                              "last_age_s": (round(time.time() - last_at, 1)
                                             if last_at else None)},
                "fallback_cli": os.path.isfile(os.path.join(
                    os.path.dirname(os.path.abspath(__file__)),
                    "a3d_ros_cli.py")),
                "estop_file": os.path.exists(ESTOP_FILE),
                "time": time.strftime("%H:%M:%S"),
            }, ensure_ascii=False).encode()
            ctype = "application/json; charset=utf-8"
        else:
            self.send_response(404)
            self.end_headers()
            return
        self._reply(200, body, ctype)

    def _reply(self, code: int, body: bytes, ctype: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def do_POST(self):  # noqa: N802
        """POST /estop 紧急停机；POST /mission?action=start|stop|home 任务控制。"""
        if self.path.split("?")[0] == "/goto":
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(self.path).query)
            try:
                x = float((q.get("x") or ["0"])[0])
                y = float((q.get("y") or ["0"])[0])
            except ValueError:
                self._reply(400, b'{"ok":false,"error":"bad x/y"}', "application/json")
                return
            # 只做目标点导航：直接发给 A3D。
            # 若车正处在停机闩锁里，先解除，否则给了目标也不会动。
            if os.path.exists(ESTOP_FILE):
                try:
                    os.remove(ESTOP_FILE)
                    unlocked = "（已自动解除停机闩锁）"
                except OSError:
                    unlocked = "（⚠ 停机闩锁还在，车不会动，请点「启动」）"
            else:
                unlocked = ""
            r = publish_goal(x, y)
            msg = goto_xy_msg(x, y, r) + unlocked
            self._reply(200, json.dumps(
                {"ok": r.get("ok", False), "confirmed": r.get("confirmed", False),
                 "unlocked": unlocked, "msg": msg},
                ensure_ascii=False).encode(), "application/json")
            return
        if self.path.split("?")[0] == "/map/clear":
            r = clear_map()
            code = 200
            if not r.get("ok"):
                code = 409 if r.get("reason") in ("moving", "scanning") else 503
            self._reply(code, json.dumps(r, ensure_ascii=False).encode(),
                        "application/json")
            return
        if self.path.split("?")[0] == "/mission":
            _mission_handler(self, self.path)
            return
        if self.path.split("?")[0] == "/record":
            from urllib.parse import parse_qs, urlparse
            q = parse_qs(urlparse(self.path).query)
            action = (q.get("action") or ["status"])[0]
            if action == "start":
                ok, msg = bag_start((q.get("tag") or [""])[0])
            elif action == "stop":
                ok, msg = bag_stop()
            else:
                ok, msg = True, "录制状态"
            st = bag_status()
            st.update({"ok": ok, "msg": msg})
            self._reply(200, json.dumps(st, ensure_ascii=False).encode(),
                        "application/json")
            return
        if self.path.split("?")[0] != "/estop":
            self._reply(404, b'{"error":"not found"}', "application/json")
            return
        if not REMOTE_STOP:
            self._reply(403, b'{"ok":false,"error":"remote stop disabled"}',
                        "application/json")
            return
        # 写停机闩锁（跨进程）——这是**主机制**：
        #   a3d_pc_telemetry 看到它在就只发零速，lower_bridge 0.2 s 内发 S。
        latched = False
        try:
            with open(ESTOP_FILE, "w") as fh:
                fh.write(str(time.time()))
            latched = True
        except OSError:
            pass
        if NO_CHASSIS:
            # 串口被 lower_bridge 独占（V3 链路）：**不要**再去抢。
            # 两个进程同时往 /dev/ttyACM0 写会把 V,<l>,<r> 的帧打散，
            # 而闩锁本身已经足够让车停（实测 门控 4/4 PASS）。
            lines = ["(停机闩锁；串口归 lower_bridge，未直接写)"]
        else:
            lines = chassis_cmd("S")
            if lines is None:  # 串口不归我管（cmd_vel_uart 占着）→ 直接写一条 S
                try:
                    with open("/dev/ttyACM0", "wb", buffering=0) as port:
                        port.write(b"S\n")
                    lines = ["(直接写入 S)"]
                except OSError:
                    lines = None
        ok = bool(latched or (lines is not None))
        payload = {"ok": ok, "sent": ok, "latched": latched,
                   "reply": lines or [], "at": time.strftime("%H:%M:%S")}
        if ok:
            set_state(estop=payload["at"])
            print(f"[ESTOP] 收到紧急停机，已发 S -> {lines}", flush=True)
        self._reply(200, json.dumps(payload, ensure_ascii=False).encode(),
                    "application/json")


# --------------------------------------------------------------------------- #
def _mission_handler(handler, path: str) -> bool:
    """处理 POST /mission?action=start|stop|home。"""
    from urllib.parse import parse_qs, urlparse
    q = parse_qs(urlparse(path).query)
    action = (q.get("action") or [""])[0]
    fn = {"start": mission_start, "stop": mission_stop,
          "home": mission_home}.get(action)
    if fn is None:
        return False
    try:
        msg = fn()
        handler._reply(200, json.dumps({"ok": True, "action": action,
                                        "msg": msg}).encode(),
                       "application/json")
    except Exception as exc:  # noqa: BLE001
        handler._reply(500, json.dumps({"ok": False, "error": str(exc)}).encode(),
                       "application/json")
    return True


def scan_ip() -> str:
    """兜底：找第一个非回环的 IPv4 地址。"""
    try:
        import subprocess
        out = subprocess.run(["ip", "-4", "-o", "addr", "show"],
                             capture_output=True, text=True, timeout=2).stdout
        for line in out.splitlines():
            parts = line.split()
            if len(parts) >= 4 and parts[1] != "lo":
                return parts[3].split("/")[0]
    except Exception:  # noqa: BLE001
        pass
    return "127.0.0.1"


def pusher(url: str) -> None:
    """主动把最新状态 POST 给 PC（板子开热点、PC 显示的场景）。"""
    import urllib.error
    import urllib.parse
    import urllib.request

    # 粘贴命令时经常带进 ~ / 引号 / 空格，URL 里有这些字符会直接解析失败，
    # 而下面又是静默重试 —— 结果就是「PC 那边什么都没收到，板上也不报错」。
    url = url.strip().strip('\'"').replace('`', '').replace('~', '')
    if '://' not in url:
        url = 'http://' + url.lstrip('/')

    pc_host = urllib.parse.urlparse(url).hostname or ""
    my_ip = board_ip(pc_host)
    print(f"[push] 本机在到 PC({pc_host}) 的链路上是 {my_ip}", flush=True)

    fails = 0
    while True:
        with LOCK:
            snap = dict(STATE)
        snap.update({"host": socket.gethostname(), "ip": my_ip,
                     "web_port": WEB_PORT, "mission": mission_status(),
                     "bag": bag_status()})
        try:
            req = urllib.request.Request(
                url, data=json.dumps(snap, ensure_ascii=False).encode(),
                headers={"Content-Type": "application/json"}, method="POST")
            with urllib.request.urlopen(req, timeout=2) as resp:
                resp.read()
            if fails:
                print(f"[push] 已恢复推送（之前失败 {fails} 次）", flush=True)
                fails = 0
        except Exception as exc:  # noqa: BLE001 - 继续重试，但不再静默
            fails += 1
            # 只在前几次和每 30 次打印一次，避免刷屏
            if fails <= 3 or fails % 30 == 0:
                print(f"[push] 推送失败第 {fails} 次 → {url} : "
                      f"{type(exc).__name__}: {exc}", flush=True)
                if fails == 1:
                    print(f"[push]   PC 地址对不对？在板子上先自检："
                          f"ping -c2 {pc_host} && "
                          f"python3 -c \"import socket;s=socket.socket();"
                          f"s.settimeout(3);s.connect(('{pc_host}',"
                          f"{urllib.parse.urlparse(url).port or 8099}));"
                          f"print('端口 OK')\"", flush=True)
        time.sleep(1.0)


def board_ip(to_host: str = "") -> str:
    """本机在"通往 to_host"这条链路上的地址。

    热点模式下没有默认路由，不能靠 8.8.8.8 探测，否则会退回 127.0.0.1，
    导致 PC 把停机/任务指令发给自己（WinError 10061）。
    """
    for target in ([to_host] if to_host else []) + ["8.8.8.8"]:
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sk:
                sk.connect((target, 80))       # UDP connect 不发包，只选路由
                ip = sk.getsockname()[0]
                if ip and not ip.startswith("127."):
                    return ip
        except OSError:
            continue
    return scan_ip()


# --------------------------------------------------------------------------- #
def _port_busy(port: int, bind: str = "0.0.0.0") -> bool:
    """端口是不是已经有别的进程在监听（用 SO_REUSEADDR 试着绑一下）。"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        try:
            s.bind((bind, port))
        except OSError:
            return True
    return False


def _port_owner(port: int) -> str:
    """尽力查出占用端口的进程（ss -ltnp 需要权限，查不到就返回空串）。"""
    for args in (["ss", "-ltnp"], ["ss", "-ltn"]):
        try:
            out = subprocess.run(args, capture_output=True, text=True,
                                 timeout=3).stdout
        except Exception:  # noqa: BLE001
            return ""
        for line in out.splitlines():
            if f":{port} " in line + " " or line.rstrip().endswith(f":{port}"):
                if "users:" in line:
                    return line.split("users:")[-1].strip("() ")
                return f"（无权限查占用者：{line.strip()}）"
    return ""


def _install_signals(shutdown: threading.Event) -> None:
    """SIGTERM/SIGINT 都要能干净退出。

    必须自己做：rclpy 默认会接管这两个信号（只 shutdown 上下文、进程不退），
    run_a3de.sh 的 pkill(SIGTERM) 就会留下一个占着 8080 的僵尸页面 —— 于是
    下一次启动的 web_ui 绑不上端口直接退出，PC 连的还是那个死页面，
    表现就是「其他功能都正常，只有清空地图/前往目标失败」。
    """
    def _handler(signum, _frame):  # noqa: ANN001
        print(f"\n收到信号 {signum}（SIGTERM/SIGINT）→ 退出", flush=True)
        shutdown.set()

    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, _handler)
        except (ValueError, OSError):    # 非主线程 / 平台不支持
            pass


def main() -> int:
    ap = argparse.ArgumentParser(description="最简本地 Web UI（板子自己起页面）")
    ap.add_argument("-p", "--port", type=int, default=8080)
    ap.add_argument("--bind", default="0.0.0.0")
    ap.add_argument("--gnss-port", default="/dev/ttyUSB0")
    ap.add_argument("--gnss-baud", type=int, default=9600)
    ap.add_argument("--chassis-port", default="/dev/ttyACM0")
    ap.add_argument("--chassis-baud", type=int, default=115200)
    ap.add_argument("--no-gnss", action="store_true")
    ap.add_argument("--no-chassis", action="store_true")
    ap.add_argument("--no-lidar", action="store_true")
    ap.add_argument("--push-to", default="",
                    help="把状态 POST 给 PC，例如 http://10.42.0.2:8099/push")
    ap.add_argument("--no-remote-stop", action="store_true",
                    help="禁用 POST /estop（默认允许局域网紧急停机）")
    ap.add_argument("--force", action="store_true",
                    help="端口被占用时把占用者杀掉再启动（默认只报错退出）")
    a = ap.parse_args()

    global REMOTE_STOP, WEB_PORT, NO_CHASSIS
    REMOTE_STOP = not a.no_remote_stop
    NO_CHASSIS = bool(a.no_chassis)
    WEB_PORT = a.port

    shutdown = threading.Event()
    _install_signals(shutdown)

    # 端口预检：老版本被 SIGTERM 打死过一次就会变成占着 8080 的僵尸页面
    # （HTTP 活着、ROS 全死）。这里**明确报错**，不再静默失败。
    if _port_busy(a.port, a.bind):
        owner = _port_owner(a.port)
        print(f"[web] ✘ 端口 {a.port} 已被占用 {owner}".strip(), flush=True)
        print("[web]   PC 连的可能是上一轮遗留的旧页面（它的 ROS 可能已经死了）。",
              flush=True)
        print(f"[web]   处理：kill -9 <pid>  或  python3 web_ui.py --force",
              flush=True)
        if a.force:
            rc = subprocess.run(["fuser", "-k", "-9", f"{a.port}/tcp"],
                                capture_output=True, text=True)
            print(f"[web] --force：fuser -k -9 {a.port}/tcp → rc={rc.returncode}",
                  flush=True)
            time.sleep(1.0)
            if _port_busy(a.port, a.bind):
                print(f"[web] ✘ 端口 {a.port} 仍被占用，放弃启动", flush=True)
                return 3
        else:
            return 3

    threading.Thread(target=collector, daemon=True, args=(
        a.gnss_port, a.gnss_baud, a.chassis_port, a.chassis_baud,
        not a.no_gnss, not a.no_chassis)).start()
    if not a.no_lidar:
        threading.Thread(target=lidar_watch, daemon=True).start()
    if a.push_to:
        print(f"[push] 每秒推送到 {a.push_to}", flush=True)
        threading.Thread(target=pusher, args=(a.push_to,), daemon=True).start()

    try:
        httpd = ThreadingHTTPServer((a.bind, a.port), Handler)
    except OSError as exc:
        print(f"[web] ✘ 监听 {a.bind}:{a.port} 失败: {exc}", flush=True)
        return 3
    httpd.daemon_threads = True
    ip = "127.0.0.1"
    try:
        import socket
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
    except OSError:
        pass
    print(f"打开浏览器： http://{ip}:{a.port}/   （Ctrl-C 退出）", flush=True)
    threading.Thread(target=lambda: (shutdown.wait(),
                                     httpd.shutdown()), daemon=True).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出（Ctrl-C）")
    finally:
        # 正在录制时直接 Ctrl-C，也要让 rosbag2 把 metadata.yaml 写完，
        # 否则 bag 会缺元数据、后面读不出来
        try:
            if BAG["proc"] is not None and BAG["proc"].poll() is None:
                print("[BAG] 退出前先停止录制…", flush=True)
                ok, msg = bag_stop()
                print(f"[BAG] {msg}", flush=True)
        except Exception as exc:  # noqa: BLE001
            print(f"[BAG] 停止录制失败: {exc}", flush=True)
        with ROS["lock"]:
            node = ROS["node"]
            ROS["ok"] = False
        if node is not None:
            try:
                node.destroy_node()
                import rclpy

                rclpy.try_shutdown()
            except Exception:  # noqa: BLE001
                pass
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
