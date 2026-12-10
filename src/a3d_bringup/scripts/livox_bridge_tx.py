#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""板子端：把点云/地图/位姿/面板推给 PC。

数据源自动选择（--mode auto，默认）
------------------------------------
本机雷达驱动 xfer_format=0，`/livox/lidar` 发的是 **PointCloud2**（不是 CustomMsg），
而 `/cloud_registered` 又只有 FAST-LIO 起来才有。所以三种源都要能接：

  auto   ：有 /cloud_registered 就优先用它（world 系，PC 直接堆叠即可），
           否则退回 /livox/lidar 的 PointCloud2，再否则退回 CustomMsg。
  cloud  ：只订阅 /cloud_registered（PointCloud2）
  points ：只订阅 /livox/lidar 当 PointCloud2 用（没有 FAST-LIO 时用这个）
  raw    ：只订阅 /livox/lidar 的 CustomMsg（xfer_format=1 时才有）

帧格式（小端）： [1B kind][4B 长度][payload]
    kind=0  原始 CustomMsg      kind=1  Imu
    kind=2  点云 N×3 float32    kind=3  2D 栅格地图
    kind=4  位姿+路径           kind=5  A3D/GNSS 面板 JSON

连接策略
--------
主动连接（不等有数据才连）：连上后即使还没收到点云，也会每秒推一次面板 JSON，
所以 PC 页面能立刻显示「已连接」+ GNSS/状态，点云为空就是数据源没起来——
一眼能分清「网络不通」还是「没有数据」。

发送在自己的线程里做，ROS 回调绝不阻塞；带 TCP keepalive + 发送超时，
链路半死（WiFi 掉线/PC 休眠）时会被检测出来并打印原因，而不是卡住。
"""

import argparse
import json
import math
import queue
import socket
import struct
import sys
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import Float32MultiArray, String
from sensor_msgs.msg import Imu, NavSatFix, PointCloud2
from tf2_ros import Buffer, TransformListener

try:
    from livox_ros_driver2.msg import CustomMsg
except ImportError:
    CustomMsg = None

KIND_LIDAR = 0
KIND_IMU = 1
KIND_POINTS = 2          # 点云：N×3 float32（x y z）
KIND_MAP = 3             # 2D 栅格地图
KIND_NAV = 4             # 机器人位姿 + 规划路径
KIND_PANEL = 5           # A3D 面板：24 相位势场 + 状态机 + GNSS
HEADER = struct.Struct('<BI')

PCD_TYPES = ('sensor_msgs/msg/PointCloud2',)
CUSTOM_TYPES = ('livox_ros_driver2/msg/CustomMsg',)


def cloud_to_xyz(msg: PointCloud2) -> np.ndarray:
    """PointCloud2 → (P,3) float32，去掉非有限点。

    不能用 sensor_msgs_py.read_points_numpy：livox 的 PointCloud2 里
    x/y/z 是 float32，但 timestamp 是 float64，混了数据类型，它会直接抛
    "All fields need to have the same datatype"。所以按字段偏移自己看视图。
    """
    n = int(msg.width) * int(msg.height)
    if n <= 0 or msg.point_step <= 0:
        return np.zeros((0, 3), dtype=np.float32)
    offsets = {f.name: int(f.offset) for f in msg.fields}
    if not {'x', 'y', 'z'} <= set(offsets):
        return np.zeros((0, 3), dtype=np.float32)
    dt = np.dtype('>f4' if msg.is_bigendian else '<f4')
    step = int(msg.point_step)
    cols = []
    for name in ('x', 'y', 'z'):
        if offsets[name] + 4 > step:            # 字段越界，数据不合法
            return np.zeros((0, 3), dtype=np.float32)
        cols.append(np.ndarray((n,), dtype=dt, buffer=msg.data,
                               offset=offsets[name], strides=(step,)))
    pts = np.stack(cols, axis=1).astype(np.float32)
    return pts[np.isfinite(pts).all(axis=1)]


class BridgeTx(Node):
    def __init__(self, args):
        super().__init__('livox_bridge_tx')
        self.args = args
        self.sock = None
        self.tx_q = queue.Queue(maxsize=args.max_queue)
        self.lock = threading.Lock()
        self.sent_frames = 0
        self.sent_bytes = 0
        self.dropped = 0
        self.recv_frames = 0          # 从 ROS 收到的源帧数
        self.connected_at = 0.0
        self.disconnects = 0
        self.stop_evt = threading.Event()
        self.source = None            # 'cloud' | 'points' | 'raw'
        self._probe_count = 0

        # ---- 2D 地图 / 位姿 / 路径（所有模式都发，PC 画俯视图） ----
        self.path = np.zeros((0, 2), dtype=np.float32)
        self.tf_buf = Buffer()
        TransformListener(self.tf_buf, self)
        self.create_subscription(OccupancyGrid, args.map_topic, self.on_map, 1)
        self.create_subscription(Path, args.plan_topic, self.on_plan, 1)

        # ---- A3D 面板（2 Hz 推 JSON，同时充当链路心跳） ----
        self.panel = {"sectors": [], "a3d_status": "", "gnss_status": "",
                      "gnss_fix": None}
        self.create_subscription(Float32MultiArray, '/a3d/sectors',
                                 self.on_sectors, 5)
        self.create_subscription(String, '/a3d/status', self.on_a3d_status, 10)
        self.create_subscription(String, '/gnss/status', self.on_gnss_status, 10)
        self.create_subscription(NavSatFix, '/gnss/fix', self.on_gnss_fix, 10)

        self.create_timer(0.5, self.send_nav)
        self.create_timer(0.5, self.send_panel)
        self.create_timer(5.0, self.report)

        # ---- 数据源 ----
        if args.mode == 'auto':
            self.create_timer(1.0, self.choose_source)
            self.choose_source()
        else:
            self.bind_source(args.mode)

        # ---- 发送线程（与 ROS executor 解耦） ----
        self.tx_thread = threading.Thread(target=self._tx_loop, daemon=True)
        self.tx_thread.start()

        self.get_logger().info(
            f"目标 PC {args.host}:{args.port}（mode={args.mode} "
            f"rate_div={args.rate_div} voxel={args.voxel}）")

    # ------------------------------------------------------------ 数据源选择
    def bind_source(self, mode):
        if self.source == mode:
            return
        qos = qos_profile_sensor_data
        if mode == 'cloud':
            self.create_subscription(PointCloud2, self.args.cloud_topic,
                                     self.on_cloud_pc, qos)
            self.get_logger().info(
                f"数据源 = {self.args.cloud_topic}（PointCloud2，world 系已配准）")
        elif mode == 'points':
            self.create_subscription(PointCloud2, self.args.lidar_topic,
                                     self.on_lidar_pc, qos)
            self.get_logger().info(
                f"数据源 = {self.args.lidar_topic}（PointCloud2，雷达原始系）")
        elif mode == 'raw':
            if CustomMsg is None:
                self.get_logger().error(
                    '没有 livox_ros_driver2，raw 模式不可用；改用 --mode points')
                return
            self.create_subscription(CustomMsg, self.args.lidar_topic,
                                     self.on_lidar, qos, raw=True)
            self.get_logger().info(
                f"数据源 = {self.args.lidar_topic}（CustomMsg，需 xfer_format=1）")
        else:
            self.get_logger().error(f'未知 mode: {mode}')
            return
        self.source = mode

    def choose_source(self):
        """auto：优先进程内已有的 /cloud_registered，否则退回雷达话题。"""
        if self.source is not None:
            return
        self._probe_count += 1
        types = {}
        try:
            types = dict(self.get_topic_names_and_types())
        except Exception:  # noqa: BLE001
            pass
        cloud_types = types.get(self.args.cloud_topic, [])
        lidar_types = types.get(self.args.lidar_topic, [])
        if cloud_types and self.count_publishers(self.args.cloud_topic) > 0:
            self.bind_source('cloud')
        elif lidar_types and self.count_publishers(self.args.lidar_topic) > 0:
            if any(t in PCD_TYPES for t in lidar_types):
                self.bind_source('points')
            elif any(t in CUSTOM_TYPES for t in lidar_types):
                self.bind_source('raw')
            else:
                self.get_logger().warn(
                    f"{self.args.lidar_topic} 类型 {lidar_types} 不认识", once=True)
        elif self._probe_count == 15:
            self.get_logger().error(
                f"还没找到点云源：{self.args.cloud_topic} 和 {self.args.lidar_topic} "
                f"都没有发布者。雷达驱动起来了吗？", once=True)

    # ------------------------------------------------------------ 点云回调
    def _emit_points(self, msg: PointCloud2) -> None:
        self.recv_frames += 1
        if self.args.rate_div > 1 and self.recv_frames % self.args.rate_div:
            return
        try:
            pts = cloud_to_xyz(msg)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warn(f"点云解析失败: {exc}", once=True)
            return
        if pts.size == 0:
            return
        arr = np.asarray(pts, dtype=np.float32)
        if self.args.voxel > 0:                      # 板上先抽稀，省带宽
            k = np.floor(arr / self.args.voxel).astype(np.int64)
            _, idx = np.unique(k, axis=0, return_index=True)
            arr = arr[idx]
        self.push(KIND_POINTS, np.ascontiguousarray(arr, dtype='<f4').tobytes())

    def on_cloud_pc(self, msg: PointCloud2) -> None:
        self._emit_points(msg)

    def on_lidar_pc(self, msg: PointCloud2) -> None:
        self._emit_points(msg)

    def on_lidar(self, data: bytes) -> None:
        self.recv_frames += 1
        if self.args.rate_div > 1 and self.recv_frames % self.args.rate_div:
            return
        self.push(KIND_LIDAR, data)

    # ------------------------------------------------------------ 地图/位姿/面板
    def on_map(self, msg: OccupancyGrid) -> None:
        now = time.time()
        if now - getattr(self, 'last_map_send', 0.0) < self.args.map_period:
            return
        self.last_map_send = now
        info = msg.info
        hdr = struct.pack('<HHfffI', info.width, info.height, info.resolution,
                          info.origin.position.x, info.origin.position.y,
                          int(now) & 0xFFFFFFFF)
        data = np.asarray(msg.data, dtype=np.int8).tobytes()
        self.push(KIND_MAP, hdr + data)

    def on_plan(self, msg: Path) -> None:
        if not msg.poses:
            self.path = np.zeros((0, 2), dtype=np.float32)
            return
        self.path = np.array([[p.pose.position.x, p.pose.position.y]
                              for p in msg.poses], dtype=np.float32)

    def send_nav(self) -> None:
        """位姿（map 系）+ 当前规划路径。"""
        try:
            tf = self.tf_buf.lookup_transform(self.args.map_frame,
                                              self.args.base_frame,
                                              rclpy.time.Time())
        except Exception:  # noqa: BLE001 - TF 还没建立
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        n = int(self.path.shape[0])
        payload = struct.pack('<fff', float(t.x), float(t.y), float(yaw))
        payload += struct.pack('<I', n) + self.path.tobytes()
        self.push(KIND_NAV, payload)

    def on_sectors(self, msg: Float32MultiArray) -> None:
        self.panel["sectors"] = [round(float(x), 3) for x in msg.data]

    def on_a3d_status(self, msg: String) -> None:
        self.panel["a3d_status"] = msg.data[:200]
        # 结构化取几个字段给 PC 上的"里程计 / GNSS 修正"那一行用。
        # （V3 的 status JSON 有 600+ 字符，上面留 200 给"状态串"显示就够了，
        #   要画数就得单独解析，别让 PC 去猜被截断的 JSON。）
        try:
            d = json.loads(msg.data)
        except Exception:                     # noqa: BLE001
            return
        # gnss_mode: 'delta'（位移观测）| 'abs'（绝对位置观测）——帧旋转没标定
        # 成功时节点会自动退回 abs，PC 上要能看见当前到底是哪种。
        # gnss_pos_sigma_abs: 含 GNSS 共模偏置的**绝对**位置 σ；
        # gnss_pos_sigma 只是相对最近一次锚点的 σ，增量模式下会小得多。
        self.panel["odom"] = {
            k: d.get(k) for k in ('x', 'y', 'yaw', 'state', 'dist', 'v_ratio',
                                  'gnss_d2', 'gnss_window_n', 'gnss_window_s',
                                  'odom_scale', 'gnss_accepts', 'gnss_outliers',
                                  'gnss_pos_sigma', 'gnss_mode',
                                  'gnss_pos_sigma_abs', 'gnss_anchor_age',
                                  'gnss_abs_resid')
        }

    def on_gnss_status(self, msg: String) -> None:
        self.panel["gnss_status"] = msg.data[:200]

    def on_gnss_fix(self, msg) -> None:
        if msg.status.status < 0 or (msg.latitude == 0.0 and msg.longitude == 0.0):
            return
        self.panel["gnss_fix"] = [round(msg.latitude, 7), round(msg.longitude, 7)]

    def send_panel(self) -> None:
        payload = json.dumps(self.panel, ensure_ascii=False).encode()
        self.push(KIND_PANEL, payload)

    # ------------------------------------------------------------ 队列
    def push(self, kind: int, data: bytes) -> None:
        """入队；满就丢最旧的（宁可丢帧也不阻塞 ROS 回调）。"""
        try:
            self.tx_q.put_nowait((kind, data))
        except queue.Full:
            self.dropped += 1
            try:
                self.tx_q.get_nowait()          # 丢最旧
                self.tx_q.put_nowait((kind, data))
            except (queue.Empty, queue.Full):
                pass

    # ------------------------------------------------------------ 发送线程
    def _tune(self, s: socket.socket) -> None:
        s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1 << 20)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)
        for opt, val in (('TCP_KEEPIDLE', 10), ('TCP_KEEPINTVL', 5),
                         ('TCP_KEEPCNT', 3)):
            if hasattr(socket, opt):
                try:
                    s.setsockopt(socket.IPPROTO_TCP, getattr(socket, opt), val)
                except OSError:
                    pass
        s.settimeout(10.0)      # sendall 卡死超过 10s 就当链路断了

    def _connect(self) -> bool:
        try:
            s = socket.create_connection((self.args.host, self.args.port),
                                         timeout=3)
        except OSError as exc:
            import errno
            name = errno.errorcode.get(getattr(exc, 'errno', 0), '?')
            hint = {
                errno.ECONNREFUSED: '对端没监听该端口 → PC 上 a3d_pc_win.py 没起 / 端口不对',
                errno.ETIMEDOUT: '超时 → 不在同一网段，或被 Windows 防火墙丢弃',
                errno.EHOSTUNREACH: '主机不可达 → 网段/热点问题（ip route get 查出口）',
                errno.ENETUNREACH: '网络不可达 → 板子没有到该网段的路由',
            }.get(getattr(exc, 'errno', 0), '')
            self.get_logger().error(
                f"连接 {self.args.host}:{self.args.port} 失败 [{name}] {exc}  "
                f"{hint}", throttle_duration_sec=5.0)
            try:
                sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sk.connect((self.args.host, self.args.port))
                local = sk.getsockname()[0]
                sk.close()
                self.get_logger().error(
                    f"本机出口地址 = {local}（应和 PC 同网段）", once=True)
            except OSError as e2:  # noqa: BLE001
                self.get_logger().error(f"连路由都选不出来: {e2}", once=True)
            return False
        self._tune(s)
        self.sock = s
        self.connected_at = time.time()
        self.get_logger().info(
            f"已连接 PC {self.args.host}:{self.args.port}"
            f"（数据源={self.source or '等待中'}）")
        return True

    def _drop(self, why: str) -> None:
        with self.lock:
            s, self.sock = self.sock, None
        if s is not None:
            try:
                s.close()
            except OSError:
                pass
            self.disconnects += 1
            lived = time.time() - self.connected_at if self.connected_at else 0
            self.get_logger().warn(f"断开 PC（{why}，连接存活 {lived:.1f}s），将自动重连")

    def _tx_loop(self) -> None:
        while not self.stop_evt.is_set():
            if self.sock is None and not self._connect():
                self.stop_evt.wait(2.0)
                continue
            try:
                kind, payload = self.tx_q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                with self.lock:
                    if self.sock is None:
                        break
                    self.sock.sendall(HEADER.pack(kind, len(payload)) + payload)
                self.sent_frames += 1
                self.sent_bytes += len(payload) + HEADER.size
            except socket.timeout:
                self._drop("发送超时 10s，PC 收不动/链路卡死")
                try:
                    self.tx_q.get_nowait()      # 丢掉这批积压
                except queue.Empty:
                    pass
            except OSError as exc:
                self._drop(f"发送失败 {exc}")

    # ------------------------------------------------------------ 报告
    def report(self) -> None:
        mb = self.sent_bytes / 1e6
        self.sent_bytes = 0
        link = '已连接' if self.sock else '未连接'
        src = self.source or '无'
        if self.recv_frames == 0:
            self.get_logger().warn(
                f"[{link}] 数据源={src} 但还没收到任何帧 → 检查雷达/FAST-LIO；"
                f"已发 {self.sent_frames} 帧 / {mb:.1f} MB，丢 {self.dropped}")
        else:
            self.get_logger().info(
                f"[{link}] 数据源={src} 源帧={self.recv_frames} "
                f"已发 {self.sent_frames} 帧 / {mb:.1f} MB，丢 {self.dropped}，"
                f"重连 {self.disconnects} 次")

    def destroy_node(self) -> bool:
        self.stop_evt.set()
        self._drop('节点退出')
        return super().destroy_node()


def main() -> int:
    ap = argparse.ArgumentParser(description='板子→PC 转发点云/地图/位姿/面板')
    ap.add_argument('--host', required=True, help='PC 的 IP')
    ap.add_argument('--port', type=int, default=9099)
    ap.add_argument('--mode', choices=['auto', 'cloud', 'points', 'raw'],
                    default='auto',
                    help='auto=自动选源（默认）；cloud=/cloud_registered；'
                         'points=/livox/lidar 当 PointCloud2；raw=CustomMsg')
    ap.add_argument('--cloud-topic', default='/cloud_registered')
    ap.add_argument('--map-topic', default='/map')
    ap.add_argument('--plan-topic', default='/plan')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_link')
    ap.add_argument('--map-period', type=float, default=1.0,
                    help='地图最快多久发一次（秒）')
    ap.add_argument('--voxel', type=float, default=0.10,
                    help='板上点云抽稀体素（米），0=不抽稀')
    ap.add_argument('--lidar-topic', default='/livox/lidar')
    ap.add_argument('--imu-topic', default='/livox/imu')
    ap.add_argument('--rate-div', type=int, default=1,
                    help='抽帧：1=每帧都发，2=隔帧发（带宽减半）')
    ap.add_argument('--max-queue', type=int, default=20)
    a = ap.parse_args()

    rclpy.init(args=sys.argv)
    node = BridgeTx(a)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001 - Ctrl-C/关窗都算正常退出
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 已经 shutdown 过就忽略
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
