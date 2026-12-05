"""PC 侧遥测 / 目标 的兼容层（板端 glue，不属于算法）。

背景
----
板端要跑 Host_Computer 最新整套（`fast_lio` + `a3d_e_node` + `lower_bridge`），
而 PC 侧那套（`web_ui.py` + `a3d_pc_win.py` + `livox_bridge_tx.py`）是按
`integration-final` 的话题契约写的。本节点就是这两套之间的适配器，
目标是 **PC 侧一行代码都不用改**。

做法：在 launch 里对 `a3d_e_node` 做两条 remap，把"名字让出来"：

    /a3d/status           -> /a3d/status_raw
    /a3d/motion_setpoint  -> /a3d/motion_setpoint_raw

本节点接管原名，发布/提供 PC 侧期望的全部接口：

    /a3d/status          Host 字段 + goal / x / y / yaw / goal_received
                         （web_ui 靠 goal 做「前往目标」闭环回显）
    /a3d/sectors         27 个 float = 24×h + theta + v_ratio + dist
                         （a3d_pc_win.py 的 24 相位面板要求这个布局）
    /a3d/ssmap           LIO 15 m 局部图转发（bag 地图回放 / 离线分析用）
    /odom, /odom/status  bag 话题表与「定位健康度」用
    /a3d/clear_map       Trigger 服务（LIO 下没有可清的栅格，如实回话）
    /a3d/motion_setpoint 安全门控后的转发：
                         未收到目标 / 停机闩锁 / LIO 断流 → 发零速，
                         等价于原来的 `require_goal` + `WAIT_GOAL`
"""
from __future__ import annotations

import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile,
                       ReliabilityPolicy)
from sensor_msgs.msg import NavSatFix, PointCloud2
from std_msgs.msg import Float32MultiArray, String
from std_srvs.srv import Trigger

ESTOP_FILE = '/home/cat/work_space_A3DE/.estop'


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class PcTelemetry(Node):
    def __init__(self) -> None:
        super().__init__('a3d_pc_telemetry')

        self.raw_status = {}                 # Host a3d_e_node 的 /a3d/status_raw
        self.raw_stamp = 0.0
        self.escape_status = {}              # /a3d_e/status
        self.pose = None                     # (x, y, z, yaw) from /lio/odometry
        self.pose_stamp = 0.0
        self.setpoint_raw = Twist()          # /a3d/motion_setpoint_raw
        self.setpoint_stamp = 0.0
        self.goal = None                     # 操作员下发过的目标（回显用）
        self.goal_stamp = 0.0
        self.gnss_fix = None
        self.local_map_msg = None
        self.pose_jump_m = 0.0
        self._last_pose_xy = None
        self._jump_log_t = 0.0

        self.estop_file = str(self.declare_parameter(
            'estop_file', ESTOP_FILE).value)
        self.lio_timeout = float(self.declare_parameter('lio_timeout', 1.0).value)
        self.setpoint_timeout = float(
            self.declare_parameter('setpoint_timeout', 0.5).value)
        self.publish_hz = float(self.declare_parameter('publish_hz', 10.0).value)
        self.sector_hz = float(self.declare_parameter('sector_hz', 2.0).value)
        self.require_goal = bool(
            self.declare_parameter('require_goal', True).value)
        # LIO 发散保护：局部图只有 15 m，位姿跑到 200 m 外一定是 EKF 跑飞了
        # （本机实测过一次：在 bag 的运动段初始化 LIO，位姿直接到 1.4e4 m）。
        self.max_pose_radius = float(
            self.declare_parameter('max_pose_radius', 200.0).value)
        self.pose_jump_warn = float(
            self.declare_parameter('pose_jump_warn', 2.0).value)

        self._estop_latched = False
        self._estop_checked = 0.0
        self._last_sector_t = 0.0
        self._last_odom_status_t = 0.0
        self._gate_log_t = 0.0

        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.VOLATILE,
                         history=HistoryPolicy.KEEP_LAST)
        sensor_qos = QoSProfile(depth=5,
                                reliability=ReliabilityPolicy.BEST_EFFORT,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST)

        self.create_subscription(String, '/a3d/status_raw', self.on_status, qos)
        self.create_subscription(String, '/a3d_e/status', self.on_escape, qos)
        self.create_subscription(Odometry, '/lio/odometry', self.on_lio, sensor_qos)
        self.create_subscription(PointCloud2, '/lio/local_map', self.on_local_map,
                                 sensor_qos)
        self.create_subscription(Twist, '/a3d/motion_setpoint_raw',
                                 self.on_setpoint, qos)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, qos)
        self.create_subscription(NavSatFix, '/gnss/fix', self.on_gnss, sensor_qos)

        self.status_pub = self.create_publisher(String, '/a3d/status', 10)
        self.sector_pub = self.create_publisher(Float32MultiArray, '/a3d/sectors', 5)
        self.ssmap_pub = self.create_publisher(PointCloud2, '/a3d/ssmap', 5)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 20)
        self.odom_status_pub = self.create_publisher(String, '/odom/status', 10)
        self.setpoint_pub = self.create_publisher(Twist, '/a3d/motion_setpoint', 10)

        self.create_service(Trigger, '/a3d/clear_map', self.on_clear_map)
        self.create_timer(1.0 / max(1.0, self.publish_hz), self.tick)
        self.get_logger().info(
            f'PC 遥测适配层启动：require_goal={self.require_goal} '
            f'lio_timeout={self.lio_timeout}s setpoint_timeout={self.setpoint_timeout}s')

    # ------------------------------------------------------------ callbacks
    def on_status(self, msg: String) -> None:
        try:
            self.raw_status = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        self.raw_stamp = time.monotonic()

    def on_escape(self, msg: String) -> None:
        try:
            self.escape_status = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            pass

    def on_lio(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        xy = (float(p.x), float(p.y))
        if self._last_pose_xy is not None:
            d = math.hypot(xy[0] - self._last_pose_xy[0],
                           xy[1] - self._last_pose_xy[1])
            if d > self.pose_jump_warn:
                self.pose_jump_m = d
                now = time.monotonic()
                if now - self._jump_log_t > 5.0:
                    self._jump_log_t = now
                    self.get_logger().warning(
                        f'LIO 位姿单帧跳变 {d:.2f} m（({self._last_pose_xy[0]:.1f},'
                        f'{self._last_pose_xy[1]:.1f}) → ({xy[0]:.1f},{xy[1]:.1f})）'
                        f' —— 可能是初始化没在静止状态下完成，或 EKF 发散')
        self._last_pose_xy = xy
        self.pose = (xy[0], xy[1], float(p.z),
                     yaw_of(msg.pose.pose.orientation))
        self.pose_stamp = time.monotonic()
        self.publish_odom(msg)

    def on_local_map(self, msg: PointCloud2) -> None:
        self.local_map_msg = msg

    def on_setpoint(self, msg: Twist) -> None:
        self.setpoint_raw = msg
        self.setpoint_stamp = time.monotonic()

    def on_goal(self, msg: PoseStamped) -> None:
        self.goal = (float(msg.pose.position.x), float(msg.pose.position.y))
        self.goal_stamp = time.monotonic()
        self.get_logger().info(f'收到目标 ({self.goal[0]:.2f}, {self.goal[1]:.2f}) m')

    def on_gnss(self, msg: NavSatFix) -> None:
        self.gnss_fix = msg

    def on_clear_map(self, request, response):  # noqa: ARG002
        """LIO 的 ikd-Tree 没有"清空"接口，如实告诉页面怎么做。"""
        response.success = False
        response.message = json.dumps({
            'ok': False,
            'reason': 'lio_no_grid',
            'msg': ('LIO 模式没有可清的栅格：地图在 fast_lio 的 ikd-Tree 里。'
                    '搬运后请重启 fast_lio（或整机重启），不要指望清图。'),
        }, ensure_ascii=False)
        return response

    # ------------------------------------------------------------ safety gate
    def _estop_active(self) -> bool:
        now = time.monotonic()
        if now - self._estop_checked < 0.2:
            return self._estop_latched
        self._estop_checked = now
        latched = os.path.exists(self.estop_file)
        if latched != self._estop_latched:
            self._estop_latched = latched
            if latched:
                self.get_logger().warning(
                    f'检测到停机闩锁 {self.estop_file} → 只发零速'
                    f'（PC 点「启动」或删文件才能恢复）')
            else:
                self.get_logger().info('停机闩锁已清除 → 恢复转发 A3D 指令')
        return latched

    def _blocked_reason(self) -> str:
        now = time.monotonic()
        if self.require_goal and self.goal is None:
            return 'no_goal'
        if self._estop_active():
            return 'estop'
        if now - self.pose_stamp > self.lio_timeout:
            return 'lio_timeout'
        if self.pose is not None and math.hypot(self.pose[0], self.pose[1]) \
                > self.max_pose_radius:
            return 'lio_far'
        if now - self.setpoint_stamp > self.setpoint_timeout:
            return 'setpoint_timeout'
        return ''

    def _gate_and_forward(self) -> None:
        reason = self._blocked_reason()
        if reason:
            self.setpoint_pub.publish(Twist())      # 零速
            now = time.monotonic()
            if now - self._gate_log_t > 5.0:
                self._gate_log_t = now
                self.get_logger().info(f'门控生效（{reason}）→ 发零速')
            return
        self.setpoint_pub.publish(self.setpoint_raw)

    # ------------------------------------------------------------ publishers
    def publish_odom(self, msg: Odometry) -> None:
        od = Odometry()
        od.header.stamp = msg.header.stamp
        od.header.frame_id = 'map'
        od.child_frame_id = 'base_link'
        od.pose = msg.pose
        od.twist = msg.twist
        self.odom_pub.publish(od)

    def publish_status(self) -> None:
        payload = dict(self.raw_status)
        if self.pose is not None:
            payload['x'] = round(self.pose[0], 3)
            payload['y'] = round(self.pose[1], 3)
            payload['z'] = round(self.pose[2], 3)
            payload['yaw'] = round(self.pose[3], 4)
        # goal 用"操作员下发过的那个"回显：web_ui.publish_goal 就是拿它比对的
        payload['goal'] = ([round(v, 2) for v in self.goal]
                           if self.goal is not None else None)
        payload['goal_received'] = self.goal is not None
        payload['lio_ok'] = (time.monotonic() - self.pose_stamp) < self.lio_timeout
        payload['pose_jump_m'] = round(self.pose_jump_m, 2)
        payload['gate'] = self._blocked_reason()
        if self.escape_status:
            payload['escape_mode'] = self.escape_status.get('mode')
            payload['escape_count'] = self.escape_status.get('escape_count')
        self.status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def publish_sectors(self) -> None:
        h = self.raw_status.get('h') or []
        if len(h) < 24:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self._last_sector_t < 1.0 / max(0.2, self.sector_hz):
            return
        self._last_sector_t = now
        msg = Float32MultiArray()
        # a3d_pc_win.py 要求 27 个：24 个扇区 + theta + v_ratio + dist
        msg.data = ([float(v) for v in h[:24]]
                    + [float(self.raw_status.get('theta', 0.0)),
                       float(self.raw_status.get('v_ratio', 0.0)),
                       float(self.raw_status.get('dist', 0.0))])
        self.sector_pub.publish(msg)

    def publish_odom_status(self) -> None:
        now = time.monotonic()
        if now - self._last_odom_status_t < 1.0:
            return
        self._last_odom_status_t = now
        gnss_ok = (self.gnss_fix is not None
                   and self.gnss_fix.status.status >= 0)
        payload = {
            # 前三个键沿用 a3d_odom 的 /odom/status 口径，页面/文档不用改
            'gnss': {'state': 'ok' if gnss_ok else 'none'},
            'motion': {'blocked': self._blocked_reason() == 'lio_timeout'},
            'cmd_src': 'setpoint',
            # LIO 化的新信息
            'lio': {'ok': (now - self.pose_stamp) < self.lio_timeout,
                    'age': round(now - self.pose_stamp, 2)},
            'gate': self._blocked_reason(),
            'estop': self._estop_active(),
        }
        self.odom_status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def tick(self) -> None:
        self._gate_and_forward()
        self.publish_status()
        self.publish_sectors()
        self.publish_odom_status()
        if self.local_map_msg is not None:
            self.ssmap_pub.publish(self.local_map_msg)


def main() -> None:
    rclpy.init()
    node = PcTelemetry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
