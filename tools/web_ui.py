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
import sys
import socket
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

REMOTE_STOP = True          # 是否允许 POST /estop 远程紧急停机
MISSION = {"proc": None, "name": ""}   # 正在运行的任务进程（探索）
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
    """把目标发给 A3D，并等它通过 /a3d/status 回显确认。"""
    with GOAL_PUB["lock"]:
        pub = GOAL_PUB["pub"]
    if pub is None:
        return {"ok": False,
                "error": "web_ui 的 ROS 监控节点没起来（用了 --no-lidar？或没 source ROS）"}
    try:
        from geometry_msgs.msg import PoseStamped

        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.pose.position.x = float(x)
        msg.pose.position.y = float(y)
        msg.pose.orientation.w = 1.0
        for _ in range(5):                 # 连发几次，绕开刚启动时的发现延迟
            pub.publish(msg)
            time.sleep(0.1)
    except Exception as exc:  # noqa: BLE001
        return {"ok": False, "error": f"发布 /goal_pose 失败: {exc}"}

    # 等 A3D 回显（它的 /a3d/status 里现在带 goal 字段）
    end = time.time() + wait_s
    while time.time() < end:
        with GOAL_PUB["lock"]:
            g = GOAL_PUB["a3d_goal"]
        if g and abs(g[0] - x) < 0.05 and abs(g[1] - y) < 0.05:
            return {"ok": True, "confirmed": True}
        time.sleep(0.1)
    return {"ok": True, "confirmed": False}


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
    finally:
        try:
            node.destroy_node()
            rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass



# --------------------------------------------------------------------------- #
# 任务控制：从 PC 网页启停自主运动
# --------------------------------------------------------------------------- #
def _ros_env():
    env = dict(os.environ)
    env.setdefault("ROS_LOG_DIR", "/home/cat/work_space_A3DE/.ros_log")
    env.setdefault("ROS_HOME", "/home/cat/work_space_A3DE/.ros_home")
    return env


ESTOP_FILE = "/home/cat/work_space_A3DE/.estop"


def mission_stop() -> str:
    """停探索进程 + **拉停机闩锁** + 给底盘发 S。

    只 terminate 探索进程是不够的：A3D 是反应式控制器，会继续往 /cmd_vel 发速度，
    车照样往前走。所以「停止」必须走和「紧急停机」同一条闩锁路径
    （lower_bridge 现在会读这个闩锁，见 a3d_nav/lower_bridge.py）。
    """
    p = MISSION.get("proc")
    stopped_task = False
    if p is not None and p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=3)
        except Exception:  # noqa: BLE001
            p.kill()
        MISSION["proc"] = None
        stopped_task = True
    try:
        with open(ESTOP_FILE, "w") as fh:
            fh.write(str(time.time()))
    except OSError as exc:
        chassis_cmd("S")
        return f"任务已停，但停机闩锁写入失败（底盘仍收到 S）: {exc}"
    chassis_cmd("S")
    return ("已停止：探索进程已终止 + 已拉停机闩锁"
            if stopped_task else "已拉停机闩锁（探索本来没在跑）")


def mission_start() -> str:
    """清除停机闩锁 + 启动前沿探索（若已在跑则忽略）。"""
    import subprocess
    # 先清闩锁：否则 lower_bridge 一直停在停机状态，启动了也不会动
    cleared = False
    try:
        os.remove(ESTOP_FILE)
        cleared = True
    except FileNotFoundError:
        pass
    except OSError as exc:
        return f"清除停机闩锁失败: {exc}"
    p = MISSION.get("proc")
    if p is not None and p.poll() is None:
        return "探索已在运行" + ("（已清除停机闩锁）" if cleared else "")
    script = "/home/cat/work_space_A3DE/ws_lio/install/a3d_bringup/lib/a3d_bringup/explore_return.py"
    if not os.path.exists(script):
        return f"找不到 {script}"
    if not os.environ.get("AMENT_PREFIX_PATH"):
        return "板子终端没有 source ROS 环境（env_ros.sh），无法启动探索"
    MISSION["proc"] = subprocess.Popen([sys.executable, script], env=_ros_env())
    print("[MISSION] 已启动前沿探索", flush=True)
    return "已启动前沿探索" + ("（已清除停机闩锁）" if cleared else "")


def mission_status() -> dict:
    """给 PC 页面用：探索任务在不在跑、是否处于停机闩锁。"""
    p = MISSION.get("proc")
    running = p is not None and p.poll() is None
    return {"running": running,
            "name": MISSION.get("name") or "前沿探索",
            "estop": os.path.exists(ESTOP_FILE)}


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


def mission_cancel_explore() -> str:
    """只终止「前沿探索」，**不**拉停机闩锁。

    下发手动目标时必须走这条：mission_stop() 会拉闩锁把车停死，
    目标也就走不动了；但探索不停，Nav2 那套控制器会和 A3D 抢车。
    """
    p = MISSION.get("proc")
    was_running = p is not None and p.poll() is None
    if was_running:
        p.terminate()
        try:
            p.wait(timeout=3)
        except Exception:  # noqa: BLE001
            p.kill()
    MISSION["proc"] = None
    if was_running:
        print("[MISSION] 下发手动目标 → 已终止前沿探索", flush=True)
        return "已停掉前沿探索，改走 A3D 手动目标"
    return ""


def mission_home() -> str:
    """取消当前任务，导航回原点。"""
    import subprocess
    mission_stop()
    if not os.environ.get("AMENT_PREFIX_PATH"):
        return "没有 source ROS 环境，无法下发导航目标"
    cmd = ["ros2", "action", "send_goal", "/navigate_to_pose",
           "nav2_msgs/action/NavigateToPose",
           "{pose: {header: {frame_id: 'map'}, "
           "pose: {position: {x: 0.0, y: 0.0}, orientation: {w: 1.0}}}}"]
    subprocess.Popen(cmd, env=_ros_env(),
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    print("[MISSION] 已下发返回原点目标", flush=True)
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
                body = json.dumps(STATE, ensure_ascii=False).encode()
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
            # 手动目标优先：先停掉「前沿探索」（它是 Nav2 那套控制器，
            # 不停会和 A3D 抢 /cmd_vel）。注意这里**不**拉停机闩锁，
            # 否则车会停死、目标也就走不了。
            stopped = mission_cancel_explore()
            r = publish_goal(x, y)
            msg = goto_xy_msg(x, y, r)
            if stopped:
                msg += f"（{stopped}）"
            self._reply(200, json.dumps(
                {"ok": r.get("ok", False), "confirmed": r.get("confirmed", False),
                 "stopped_explore": stopped, "msg": msg},
                ensure_ascii=False).encode(), "application/json")
            return
        if self.path.split("?")[0] == "/mission":
            _mission_handler(self, self.path)
            return
        if self.path.split("?")[0] != "/estop":
            self._reply(404, b'{"error":"not found"}', "application/json")
            return
        if not REMOTE_STOP:
            self._reply(403, b'{"ok":false,"error":"remote stop disabled"}',
                        "application/json")
            return
        # 写停机闩锁（跨进程），让 cmd_vel_uart 也停下来
        try:
            with open("/home/cat/work_space_A3DE/.estop", "w") as fh:
                fh.write(str(time.time()))
        except OSError:
            pass
        lines = chassis_cmd("S")
        if lines is None:      # 串口不归我管（cmd_vel_uart 占着）→ 直接写一条 S
            try:
                with open("/dev/ttyACM0", "wb", buffering=0) as port:
                    port.write(b"S\n")
                lines = ["(直接写入 S)"]
            except OSError:
                lines = None
        ok = lines is not None
        payload = {"ok": ok, "sent": ok, "reply": lines or [],
                   "at": time.strftime("%H:%M:%S")}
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
                     "web_port": WEB_PORT, "mission": mission_status()})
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
    a = ap.parse_args()

    global REMOTE_STOP, WEB_PORT
    REMOTE_STOP = not a.no_remote_stop
    WEB_PORT = a.port

    threading.Thread(target=collector, daemon=True, args=(
        a.gnss_port, a.gnss_baud, a.chassis_port, a.chassis_baud,
        not a.no_gnss, not a.no_chassis)).start()
    if not a.no_lidar:
        threading.Thread(target=lidar_watch, daemon=True).start()
    if a.push_to:
        print(f"[push] 每秒推送到 {a.push_to}", flush=True)
        threading.Thread(target=pusher, args=(a.push_to,), daemon=True).start()

    httpd = ThreadingHTTPServer((a.bind, a.port), Handler)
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
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\n退出")
    finally:
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
