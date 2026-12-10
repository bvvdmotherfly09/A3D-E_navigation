"""PC 侧遥测 / 目标 的兼容层（板端 glue，不属于算法）。

背景
----
板端跑 **V3**（`localmap_v15` 2.5D + P0 航向 + GNSS ENU，**没有 FAST-LIO**：
V3 起已放弃 LIO），而 PC 侧那套（`web_ui.py` + `a3d_pc_win.py` +
`livox_bridge_tx.py`）是按 `integration-final` 的话题契约写的。本节点就是
这两套之间的适配器，目标是 **PC 侧一行代码都不用改**。

做法：在 launch 里对 `a3d_e_node` 做两条 remap，把"名字让出来"：

    /a3d/status           -> /a3d/status_raw
    /a3d/motion_setpoint  -> /a3d/motion_setpoint_raw

本节点接管原名，发布/提供 PC 侧期望的全部接口：

    /a3d/status          Host 字段 + goal / x / y / yaw / goal_received
                         （web_ui 靠 goal 做「前往目标」闭环回显）
    /a3d/sectors         27 个 float = 24×h + theta + v_ratio + dist
                         （a3d_pc_win.py 的 24 相位面板要求这个布局）
    /a3d/ssmap           节点内 2.5D 局部图（`/a3d/local_map`）转发
    /odom, /odom/status  **ENU 全局位姿**与「定位健康度」
    /a3d/clear_map       Trigger 服务 = "复位"：重启 a3d_e_node + a3d_odom，
                         以当前位姿为新原点，并**作废旧目标**（必须重新下发）
    /a3d/motion_setpoint 安全门控后的转发：
                         未收到目标 / 停机闩锁 / 定位断流 → 发零速，
                         等价于原来的 `require_goal` + `WAIT_GOAL`

V3 与 V2 的差别（本节点唯一需要关心的地方）
------------------------------------------
* 位姿来源：`/lio/odometry`（FAST-LIO，map 系）→ `/a3d/odometry`
  （`a3d_e_node` 在 **ENU** 系里规划后发出的位姿）。
* 局部图来源：`/lio/local_map` → `/a3d/local_map`（`SourceV15` 自己发）。
* 车体里程计：`a3d_odom` 发 `/a3d/body_odom`（odom 系 + TF `odom->base_link`），
  与这里的 `/odom`（ENU，给 PC）**不是同一个话题**，故意分开，否则两个
  发布者抢 `/odom` 且坐标系不同。
* `lio_timeout` / `lio_far` 两个门控名字沿用旧名（PC 页面按它显示），
  含义变成"定位（ENU 位姿）断流 / 飞掉"。
"""
from __future__ import annotations

import json
import math
import os
import subprocess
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
        self.pose = None                     # (x, y, z, yaw) from /a3d/odometry (ENU)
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
        # V3：定位位姿来自 a3d_e_node 的 ENU 输出（V2 是 /lio/odometry）。
        # 门控参数名 lio_timeout / lio_far 保留旧名（PC 页面按它显示），
        # 含义变成"ENU 位姿断流 / 飞掉"。
        self.odom_topic = str(self.declare_parameter(
            'odom_topic', '/a3d/odometry').value)
        self.local_map_topic = str(self.declare_parameter(
            'local_map_topic', '/a3d/local_map').value)
        self.odom_frame = str(self.declare_parameter(
            'odom_frame', 'enu').value)
        self.lio_timeout = float(self.declare_parameter('lio_timeout', 1.5).value)
        self.setpoint_timeout = float(
            self.declare_parameter('setpoint_timeout', 0.5).value)
        self.publish_hz = float(self.declare_parameter('publish_hz', 10.0).value)
        self.sector_hz = float(self.declare_parameter('sector_hz', 2.0).value)
        # 局部图重发频率：V3 的图 2 Hz 更新，遥测层原来每个 tick(10 Hz) 都
        # 原样重发一遍 2 万点，白烧串口/网络带宽。
        self.ssmap_hz = float(self.declare_parameter('ssmap_hz', 2.0).value)
        self.require_goal = bool(
            self.declare_parameter('require_goal', True).value)
        # ---- 复位（PC「清空地图」按钮）：重启重来，以当前位姿为新原点 ----
        # V3 没有 LIO/ikd-Tree，图在 a3d_e_node 进程里（SourceV15 的 LocalMap），
        # 而且 ESCAPE 状态机里还存着旧坐标系下的虚拟目标点 —— 所以重启
        # a3d_e_node 是唯一正确的"复位"；a3d_odom 一起重启，位姿归零后与
        # 新图对齐。
        # map_reset_mode: restart  = 重启 a3d_e_node + a3d_odom（推荐）
        #                 none     = 旧行为，只回一句"不能清"（不推荐）
        self.map_reset_mode = str(
            self.declare_parameter('map_reset_mode', 'restart').value).lower()
        # 注意：**不能按进程名杀**。这些节点都是 python 脚本、进程名是
        # python3。所以按"安装路径"匹配；方括号是防自杀技巧（让 pkill 的
        # pattern 不会匹配到含同名字符串的 shell）。
        self.restart_patterns = [t.strip() for t in str(self.declare_parameter(
            'restart_patterns',
            'a3d_nav/lib/a3d_nav/a3d_e_nod[e],'
            'a3d_nav/lib/a3d_nav/a3d_odo[m]').value).split(',') if t.strip()]
        self.reset_grace = float(
            self.declare_parameter('reset_grace', 12.0).value)
        # 定位断流自愈：曾经正常过、之后断流超过这么久 → 自动重启一次
        self.lio_autorestart = bool(
            self.declare_parameter('lio_autorestart', True).value)
        self.lio_restart_after = float(
            self.declare_parameter('lio_restart_after', 15.0).value)
        self.lio_restart_max = int(
            self.declare_parameter('lio_restart_max', 5).value)
        self._resetting_until = 0.0
        self._lio_ever_ok = False
        self._auto_restarts = 0
        self.reset_count = 0
        self.last_reset_reason = ''
        # 位姿发散保护：ENU 位姿离原点超过这个半径，一定是 EKF/里程计跑飞了
        # （V2 时实测过一次：在 bag 的运动段初始化 LIO，位姿直接到 1.4e4 m）。
        self.max_pose_radius = float(
            self.declare_parameter('max_pose_radius', 200.0).value)
        self.pose_jump_warn = float(
            self.declare_parameter('pose_jump_warn', 2.0).value)

        self._estop_latched = False
        self._estop_checked = 0.0
        self._last_sector_t = 0.0
        self._last_ssmap_t = 0.0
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
        self.create_subscription(Odometry, self.odom_topic, self.on_pose,
                                 sensor_qos)
        self.create_subscription(PointCloud2, self.local_map_topic,
                                 self.on_local_map, sensor_qos)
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
            f'PC 遥测适配层启动（V3：无 LIO）：require_goal={self.require_goal} '
            f'pose={self.odom_topic}[{self.odom_frame}] '
            f'map={self.local_map_topic} '
            f'pose_timeout={self.lio_timeout}s '
            f'setpoint_timeout={self.setpoint_timeout}s')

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

    def on_pose(self, msg: Odometry) -> None:
        """ENU 定位位姿（a3d_e_node 输出的 /a3d/odometry）。"""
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
                        f'定位位姿单帧跳变 {d:.2f} m（({self._last_pose_xy[0]:.1f},'
                        f'{self._last_pose_xy[1]:.1f}) → ({xy[0]:.1f},{xy[1]:.1f})）'
                        f' —— GNSS 重锚点、psi 纠偏，或 EKF 发散')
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
        """PC 的「清空地图」= 复位：重启 A3D-E（含节点内 2.5D 图）+ 里程计。

        V3 的图在 a3d_e_node 进程里（SourceV15 的 LocalMap），没有"清掉一部分"
        的接口；而且 ESCAPE 状态机里还存着旧坐标系下的虚拟目标点 —— 只清图不
        重启的话，车会朝那个已经不存在的位置冲过去（实测过）。所以复位 = 重启。
        """
        if self.map_reset_mode != 'restart':
            response.success = False
            response.message = json.dumps({
                'ok': False,
                'reason': 'reset_disabled',
                'msg': ('map_reset_mode=none：不重启节点就没法归零。'
                        'V3 的图在 a3d_e_node 进程内，请用 restart 模式。'),
            }, ensure_ascii=False)
            return response

        killed = self._request_reset('PC「清空地图」')
        # 一条都没打中 = 什么都没发生（节点是别的路径起的 / 已经挂了）。
        # 这种情况必须如实回失败，否则 PC 上显示"已复位"，操作员白等。
        hit = [k for k in killed if k.endswith(':ok') or k.endswith(':KILL')]
        if not hit:
            response.success = False
            response.message = json.dumps({
                'ok': False,
                'reason': 'no_match',
                'action': 'a3de_restart',
                'killed': killed,
                'msg': ('复位失败：pkill 没打中任何进程（'
                        + '，'.join(self.restart_patterns) + '）。'
                        'a3d_e_node / a3d_odom 是不是用别的路径起的？'
                        '看 telemetry.log；手动确认：pgrep -af a3d_e_node'),
            }, ensure_ascii=False)
            return response

        response.success = True
        response.message = json.dumps({
            'ok': True,
            'reason': '',
            'action': 'a3de_restart',
            'killed': killed,
            'hit': len(hit),
            'msg': (f'已复位：重启请求已命中 {len(hit)}/{len(self.restart_patterns)} '
                    f'个目标（A3D-E + 里程计）。约 {self.reset_grace:.0f} s 后'
                    f'地图以**当前位姿**为新原点，旧目标已作废 —— '
                    f'请等 a3d.log 出现 "A3D-E enabled" 后重新下发目标。'),
        }, ensure_ascii=False)
        return response

    # ---------------------------------------------------------------- reset
    def _request_reset(self, why: str) -> list:
        """杀掉 A3D-E + 里程计，由 run_a3de.sh 的看护循环把它们拉起来。"""
        now = time.monotonic()
        self.goal = None                     # 旧目标在新坐标系里没有意义
        self.goal_stamp = now
        self._resetting_until = now + self.reset_grace
        self.pose_jump_m = 0.0
        self._last_pose_xy = None
        self.reset_count += 1
        self.last_reset_reason = why
        killed = []
        for pat in self.restart_patterns:
            try:
                rc = subprocess.run(['pkill', '-f', pat],
                                    capture_output=True, timeout=5).returncode
            except Exception:            # noqa: BLE001
                rc = -1
            killed.append(f'{pat}:{"ok" if rc == 0 else "miss"}')
        # SIGTERM 对**冻住/死锁**的进程无效（SIGSTOP 状态下的进程要等 SIGCONT 才处理
        # 待决信号）。卡死正是要自救的典型场景，所以补一轮 SIGKILL。
        time.sleep(0.8)
        for pat in self.restart_patterns:
            try:
                rc2 = subprocess.run(['pkill', '-9', '-f', pat],
                                     capture_output=True, timeout=5).returncode
            except Exception:            # noqa: BLE001
                rc2 = -1
            if rc2 == 0:                 # 0 = 还真有幸存者，被 SIGKILL 了
                killed.append(f'{pat}:KILL')
        self.get_logger().warning(
            f'复位（{why}）：{" ".join(killed)}；{self.reset_grace:.0f} s 内只发零速，'
            f'之后需要重新下发目标')
        return killed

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
        if now < self._resetting_until:
            return 'resetting'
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
        # frame 以消息自带的为准：A3D_LOCALMAP_FRAME=odom 降级时节点发 odom 系，
        # 写死 enu 会让 /odom 的标签和数据不一致。
        od.header.frame_id = msg.header.frame_id or self.odom_frame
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
        payload['odom_frame'] = self.odom_frame
        payload['pose_jump_m'] = round(self.pose_jump_m, 2)
        payload['reset_count'] = int(self.reset_count)
        payload['resetting'] = time.monotonic() < self._resetting_until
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
            # 键名沿用 'lio'（PC 页面/文档按它取），含义是 ENU 定位新鲜度
            'lio': {'ok': (now - self.pose_stamp) < self.lio_timeout,
                    'age': round(now - self.pose_stamp, 2),
                    'topic': self.odom_topic,
                    'frame': self.odom_frame},
            'gate': self._blocked_reason(),
            'estop': self._estop_active(),
        }
        self.odom_status_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))

    def _check_pose_health(self) -> None:
        """定位曾经好过、之后长时间断流 → 自动复位一次（户外够不着板子时救命）。"""
        now = time.monotonic()
        fresh = self.pose_stamp and (now - self.pose_stamp) < self.lio_timeout
        if fresh:
            self._lio_ever_ok = True
            return
        if not (self.lio_autorestart and self._lio_ever_ok):
            return
        if now < self._resetting_until:
            return                                  # 正在复位中
        if self.pose_stamp and (now - self.pose_stamp) < self.lio_restart_after:
            return                                  # 还没到阈值
        if self._auto_restarts >= self.lio_restart_max:
            return
        self._auto_restarts += 1
        self._lio_ever_ok = False
        self._request_reset(
            f'定位断流 {(now - self.pose_stamp):.0f}s（自动 #{self._auto_restarts}）')

    def tick(self) -> None:
        self._check_pose_health()
        self._gate_and_forward()
        self.publish_status()
        self.publish_sectors()
        self.publish_odom_status()
        if self.local_map_msg is not None:
            now = self.get_clock().now().nanoseconds * 1e-9
            if now - self._last_ssmap_t >= 1.0 / max(0.2, self.ssmap_hz):
                self._last_ssmap_t = now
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
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
