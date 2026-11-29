#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""A3D 里程计：履带指令 + IMU 陀螺 + 带门控的 GNSS（简单可靠版）。

发布 ``/odom``（nav_msgs/Odometry）、TF ``odom -> base_link`` 和
``/odom/status``（JSON），供 ``a3d_node`` 与现场排查使用。

设计（对应交接书《里程计方案交接手册》A. 立即方案）
--------------------------------------------------
* **骨架**：``/a3d/motion_setpoint``（angle 模式下 A3D 唯一的速度出口）
  或 ``/cmd_vel`` 的**指令速度**做高频推算，yaw 用 IMU 陀螺 z 积分；
* **GNSS 只做带门控的慢速绝对观测**：``fix`` / ``sats`` / ``hdop`` 质量门控
  + 单帧跳变拒绝（默认 2 m），连续拒绝 → ``degraded`` 停止拉回；
* **拉回**是「误差死区 + 误差越大权重越大 + 单次限幅 0.35 m」的加权互补，
  不再是无条件 ``x += (de - x) * 0.15``（多径 3-5 m 一帧就把位姿拽走）；
* **坐标系对齐**：odom 的 +x 是起步航向，GNSS 给的是东/北；用「走出一段
  直线后的 GNSS 航迹角 - 同时刻 IMU yaw」定出固定航向偏置，再对位置做旋转。
  旧代码直接 ``x = de``，位置轴与航向轴不在同一坐标系里，是画龙的根因之一；
* **ZUPT**：静止时清速度、慢速更新陀螺零偏，静止不漂。

参数
----
    imu_topic       /livox/imu
    setpoint_topic  /a3d/motion_setpoint   # angle 模式的速度出口（P0-2 修复）
    cmd_topic       /cmd_vel               # velocity 模式 / 兼容
    wheel_topic     /a3d/odom_cmd          # 真实位移（可选）[d_m, d_theta_rad]
    gnss_topic      /gnss/fix
    gnss_status_topic /gnss/status         # JSON: fix/sats/hdop
    odom_topic      /odom
    frame_id        odom
    base_frame      base_link
    publish_rate    50.0
    status_rate     1.0
    gnss_timeout    3.0     # 多久没 fix 算丢星
    use_gnss        true
    gnss_gain       0.15    # 每次 fix 的基础拉回增益
    gnss_deadband   0.30    # 误差死区 [m]
    gnss_max_step   0.35    # 单次最大修正 [m]
    gnss_max_jump   2.0     # 单帧跳变拒绝阈值 [m]
    gnss_min_sats   8
    gnss_max_hdop   1.5
    gnss_degrade_after 5    # 连续拒绝多少帧进入 degraded
    gnss_recover_after 5    # 连续通过多少帧恢复
    align_dist      1.0     # 走出多远才定航向偏置 [m]
    cmd_timeout     0.6     # 指令断流多久算停车 [s]
    zupd             true   # 静止时更新陀螺零偏
"""

import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Quaternion, TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu, NavSatFix
from std_msgs.msg import Float64MultiArray, String
from tf2_ros import TransformBroadcaster

from .odom_gate import (FrameAligner, GateConfig, GnssGate, MotionGate,
                        MotionGateConfig, PullConfig, correct_position,
                        deadband_velocity, wrap_pi)

try:
    from sensor_msgs.msg import NavSatStatus
except ImportError:  # pragma: no cover
    NavSatStatus = None

EARTH_R = 6378137.0


def yaw_to_quat(yaw: float) -> Quaternion:
    q = Quaternion()
    q.z = math.sin(yaw * 0.5)
    q.w = math.cos(yaw * 0.5)
    return q


class A3dOdom(Node):
    def __init__(self):
        super().__init__('a3d_odom')
        p = self.declare_parameter
        self.imu_topic = p('imu_topic', '/livox/imu').value
        self.setpoint_topic = p('setpoint_topic', '/a3d/motion_setpoint').value
        self.cmd_topic = p('cmd_topic', '/cmd_vel').value
        self.wheel_topic = p('wheel_topic', '/a3d/odom_cmd').value
        self.gnss_topic = p('gnss_topic', '/gnss/fix').value
        self.gnss_status_topic = p('gnss_status_topic', '/gnss/status').value
        self.odom_topic = p('odom_topic', '/odom').value
        self.status_topic = p('status_topic', '/odom/status').value
        self.frame_id = p('frame_id', 'odom').value
        self.base_frame = p('base_frame', 'base_link').value
        self.publish_rate = float(p('publish_rate', 50.0).value)
        self.status_rate = float(p('status_rate', 1.0).value)
        self.gnss_timeout = float(p('gnss_timeout', 3.0).value)
        self.use_gnss = bool(p('use_gnss', True).value)
        self.cmd_timeout = float(p('cmd_timeout', 0.6).value)
        self.align_dist = float(p('align_dist', 1.0).value)
        self.zupd = bool(p('zupd', True).value)

        self.gate = GnssGate(GateConfig(
            min_sats=int(p('gnss_min_sats', 8).value),
            max_hdop=float(p('gnss_max_hdop', 1.5).value),
            max_jump=float(p('gnss_max_jump', 2.0).value),
            degrade_after=int(p('gnss_degrade_after', 5).value),
            recover_after=int(p('gnss_recover_after', 5).value),
            relocalize_after=int(p('gnss_relocalize_after', 10).value),
            max_age=self.gnss_timeout,   # 同一个参数，别再声明一遍
        ))
        self.pull_cfg = PullConfig(
            gain=float(p('gnss_gain', 0.15).value),
            deadband=float(p('gnss_deadband', 0.30).value),
            max_step=float(p('gnss_max_step', 0.35).value),
        )
        self.aligner = FrameAligner(align_dist=self.align_dist)
        # 指令 vs IMU 的二重确认：指令发了但 IMU 说车没动 → odom 按原地处理
        self.motion_gate = MotionGate(MotionGateConfig(
            v_cmd_min=float(p('motion_check_v_min', 0.06).value),
            w_cmd_min=float(p('motion_check_w_min', 0.10).value),
            hold=float(p('motion_check_hold', 2.0).value),
            gyro_eps=float(p('motion_check_gyro_eps', 0.02).value),
            gyro_frac=float(p('motion_check_gyro_frac', 0.20).value),
            acc_eps=float(p('motion_check_acc_eps', 0.06).value),
            jitter_eps=float(p('motion_check_jitter_eps', 0.25).value),
        ))
        # 水平加速度的「低通」与「高频抖动」两个统计量（重力分量已扣除）
        self.up_body = None            # 体坐标系里「上」的方向（静止时标定）
        self.up_sum = np.zeros(3)
        self.up_n = 0
        self.acc_lp = 0.0
        self.acc_jit = 0.0
        self.imu_gyro = 0.0
        self.verdict = None

        # ---- 状态 ---------------------------------------------------------
        self.bias_z = 0.0
        self.bias_n = 0
        self.bias_sum = 0.0
        self.yaw = 0.0
        self.x = 0.0
        self.y = 0.0
        self.v = 0.0
        self.w = 0.0
        self.last_imu_t = None
        self.last_stamp = None

        # 指令来源（angle 模式下 /a3d/motion_setpoint 是唯一出口）
        self.cmd_v = 0.0
        self.cmd_w = 0.0
        self.cmd_wall = 0.0
        self.cmd_src = 'none'
        self.last_wheel_t = 0.0

        # GNSS
        self.gnss_xy = None            # 局部 ENU
        self.gnss_t = 0.0
        self.origin = None
        self.gnss_sats = 0
        self.gnss_hdop = None
        self.gnss_fix = 0
        self.gnss_alive = False
        self.last_pull = (0.0, 0.0)
        self.n_reanchor = 0
        self.last_innov = float('nan')
        # 静止检测（ZUPT）
        self.still_since = 0.0

        self.odo_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self.status_pub = self.create_publisher(String, self.status_topic, 10)
        self.tf_bc = TransformBroadcaster(self)

        self.create_subscription(Imu, self.imu_topic, self.on_imu, 100)
        self.create_subscription(NavSatFix, self.gnss_topic, self.on_gnss, 10)
        self.create_subscription(String, self.gnss_status_topic,
                                 self.on_gnss_status, 10)
        self.create_subscription(Float64MultiArray, self.wheel_topic,
                                 self.on_wheel, 50)
        # angle 模式：A3D 只发 /a3d/motion_setpoint（旧代码漏了这条，P0-2）
        self.create_subscription(Twist, self.setpoint_topic, self.on_setpoint, 20)
        self.create_subscription(Twist, self.cmd_topic, self.on_cmd, 20)

        self.create_timer(1.0 / max(1.0, self.publish_rate), self.publish)
        self.create_timer(1.0 / max(0.2, self.status_rate), self.publish_status)

        self.get_logger().info(
            f'A3D 里程计：IMU={self.imu_topic} 速度源=[{self.setpoint_topic}, '
            f'{self.cmd_topic}] GNSS={self.gnss_topic}'
            f'(门控 sats>={self.gate.cfg.min_sats} hdop<={self.gate.cfg.max_hdop} '
            f'jump<={self.gate.cfg.max_jump}m) 对齐>{self.align_dist:.1f}m '
            f'→ {self.odom_topic} + {self.status_topic}')

    # ------------------------------------------------------------------ IMU
    def on_imu(self, msg: Imu) -> None:
        now = time.time()
        if self.last_imu_t is None:
            self.last_imu_t = now
            return
        dt = now - self.last_imu_t
        self.last_imu_t = now
        if dt <= 0 or dt > 0.2:
            return

        gz = msg.angular_velocity.z
        acc = msg.linear_acceleration
        a = np.array([acc.x, acc.y, acc.z], dtype=float)
        # ---- 重力方向标定（启动前 200 帧 ≈ 1 s，认为静止）----
        if self.bias_n < 200:
            self.bias_sum += gz
            self.bias_n += 1
            self.bias_z = self.bias_sum / self.bias_n
            if np.linalg.norm(a) > 1e-3:
                self.up_sum += a / np.linalg.norm(a)
                self.up_n += 1
                self.up_body = self.up_sum / max(self.up_n, 1)
                self.up_body /= max(np.linalg.norm(self.up_body), 1e-9)
            return

        # ---- 水平加速度：扣掉重力分量，再分「低通」与「高频抖动」-------
        # 低通大 → 车在加/减速（真在动）；抖动大 → 履带在转（可能空转打滑）；
        # 两者都小 → 履带没动，指令没被执行。
        if self.up_body is not None:
            a_h = a - float(a @ self.up_body) * self.up_body
        else:
            a_h = a.copy()
            a_h[2] -= 9.81
        mag = float(np.linalg.norm(a_h))
        alpha = 0.10                      # ~0.3 s 时间常数（200 Hz）
        prev_lp = self.acc_lp
        self.acc_lp += alpha * (mag - self.acc_lp)
        self.acc_jit += alpha * (abs(mag - prev_lp) - self.acc_jit)
        self.imu_gyro = gz - self.bias_z

        # ZUPT：静止时慢速跟踪零偏（温漂），不积分航向
        if self.zupd and self._is_still_vehicle():
            self.bias_z += 0.02 * (gz - self.bias_z)
            return

        rate = gz - self.bias_z
        self.w = rate
        self.yaw = wrap_pi(self.yaw + rate * dt)

    def _is_still_vehicle(self) -> bool:
        """指令为零且近 1 秒没有轮速增量 → 认为车静止。"""
        if abs(self.cmd_v) > 0.02 or abs(self.cmd_w) > 0.05:
            self.still_since = 0.0
            return False
        now = time.time()
        if self.still_since == 0.0:
            self.still_since = now
        return (now - self.still_since) > 1.0

    # --------------------------------------------------------------- 指令源
    def _set_cmd(self, v: float, w: float, src: str) -> None:
        self.cmd_v = float(v)
        self.cmd_w = float(w)
        self.cmd_wall = time.time()
        self.cmd_src = src
        self.v, self.w = deadband_velocity(self.cmd_v, self.cmd_w)

    def on_setpoint(self, msg: Twist) -> None:
        """angle 模式下的主速度源（A3D → lower_bridge）。"""
        self._set_cmd(msg.linear.x, msg.angular.z, 'setpoint')

    def on_cmd(self, msg: Twist) -> None:
        """velocity 模式 / 兼容旧链路；setpoint 更新鲜时不覆盖它。"""
        if self.cmd_src == 'setpoint' and (time.time() - self.cmd_wall) < 0.2:
            return
        self._set_cmd(msg.linear.x, msg.angular.z, 'cmd_vel')

    # ------------------------------------------------------------- GNSS
    def on_gnss_status(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:  # noqa: BLE001
            return
        self.gnss_sats = int(d.get('sats') or 0)
        hdop = d.get('hdop')
        self.gnss_hdop = float(hdop) if hdop is not None else None
        self.gnss_fix = int(d.get('fix') or 0)
        self.gnss_alive = bool(d.get('alive', True))

    def on_gnss(self, msg: NavSatFix) -> None:
        if not self.use_gnss:
            return
        now = time.time()
        fix_ok = True
        if NavSatStatus is not None and hasattr(msg, 'status'):
            fix_ok = msg.status.status >= NavSatStatus.STATUS_FIX
        if msg.latitude == 0.0 and msg.longitude == 0.0:
            fix_ok = False

        # 局部 ENU（相对首个有效 fix）
        if fix_ok and self.origin is None:
            self.origin = (msg.latitude, msg.longitude)
            self.get_logger().info(
                f'GNSS 原点已设定: ({msg.latitude:.7f}, {msg.longitude:.7f})')
        xy = None
        if fix_ok and self.origin is not None:
            lat0, lon0 = self.origin
            dn = (msg.latitude - lat0) * math.pi / 180.0 * EARTH_R
            de = ((msg.longitude - lon0) * math.pi / 180.0 * EARTH_R
                  * math.cos(lat0 * math.pi / 180.0))
            xy = (de, dn)
            self.gnss_xy = xy
            self.gnss_t = now

        # 推算位姿换算回 ENU，作为新息门控的基准（自愈，不会锁死）
        predicted = None
        off = self.aligner.offset
        if off is not None:
            c, s_ = math.cos(off), math.sin(off)
            predicted = (self.aligner.origin[0] + c * self.x - s_ * self.y,
                         self.aligner.origin[1] + s_ * self.x + c * self.y)
        res = self.gate.check(xy, sats=self.gnss_sats or 0,
                              hdop=self.gnss_hdop, fix_ok=fix_ok, now=now,
                              predicted=predicted)
        self.last_innov = res.innov
        if not res:
            return

        # 坐标系对齐：走出 align_dist 之后才能把 ENU 映到 odom
        aligned_now = self.aligner.update(xy, self.yaw)
        if aligned_now and self.aligner.offset is not None and self.gnss_alive:
            if not getattr(self, '_align_reported', False):
                self._align_reported = True
                self.get_logger().info(
                    f'GNSS/odom 航向偏置已定标: {math.degrees(self.aligner.offset):+.1f} deg')
        target = self.aligner.to_odom(xy)
        if target is None:
            self.last_pull = (0.0, 0.0)
            return
        if res.relocalized:
            # 搬车/换场地后的首次有效 fix：直接重锚（分步拉回要 60 s 才追上）
            self.n_reanchor += 1
            delta = (target[0] - self.x, target[1] - self.y)
            self.x, self.y = float(target[0]), float(target[1])
            self.last_pull = delta
            self.gate.last_xy = xy
            self.get_logger().warning(
                f'GNSS 重锚定 #{self.n_reanchor}：位姿跳到 ({self.x:+.2f}, '
                f'{self.y:+.2f})，本次修正 {math.hypot(*delta):.2f} m'
                f'（连续 {self.gate.cfg.relocalize_after} 帧被拒但质量合格）')
            return
        (nx, ny), delta = correct_position((self.x, self.y), target,
                                          gain_scale=res.gain_scale,
                                          cfg=self.pull_cfg)
        self.x, self.y = nx, ny
        self.last_pull = delta

    def gnss_ok(self) -> bool:
        return (self.use_gnss and self.gnss_xy is not None
                and (time.time() - self.gnss_t) < self.gnss_timeout
                and self.gate.state == 'ok')

    # ------------------------------------------------------- 履带里程计
    def on_wheel(self, msg: Float64MultiArray) -> None:
        """[d_forward(m), d_yaw(rad)] —— 底盘完成动作后的实际位移/转角。"""
        if len(msg.data) < 2:
            return
        d, dth = float(msg.data[0]), float(msg.data[1])
        now = time.time()
        dt = now - self.last_wheel_t if self.last_wheel_t else 0.0
        self.last_wheel_t = now
        mid = self.yaw + 0.5 * dth
        self.x += d * math.cos(mid)
        self.y += d * math.sin(mid)
        self.yaw = wrap_pi(self.yaw + dth)
        if dt > 1e-3:
            self.v = d / dt
        self.gate.last_xy = None      # 有真实位移后跳变门控重新起算

    # ------------------------------------------------------------- 发布
    def publish(self) -> None:
        now = self.get_clock().now()
        if self.last_stamp is not None:
            dt = (now - self.last_stamp).nanoseconds / 1e9
        else:
            dt = 0.0
        self.last_stamp = now

        # 死航推算：指令新鲜则用指令速度，断流则衰减到 0（deadman）
        fresh = (time.time() - self.cmd_wall) < self.cmd_timeout
        v = self.cmd_v if fresh else 0.0
        w_cmd = self.cmd_w if fresh else 0.0
        if not fresh:
            self.cmd_src = 'idle'
        v, _ = deadband_velocity(v, 0.0)

        # ---- 二重确认：指令要求动，但 IMU 说没动 → 位置/速度都按原地处理 ----
        self.verdict = self.motion_gate.update(
            time.time(), v_cmd=v, w_cmd=w_cmd, gyro=self.imu_gyro,
            acc_lp=self.acc_lp, acc_jitter=self.acc_jit)
        if self.verdict.blocked:
            v = 0.0
            self.w = 0.0
        self.v = v
        if 0.0 < dt < 0.2 and abs(v) > 0.0:
            mid = self.yaw
            self.x += v * math.cos(mid) * dt
            self.y += v * math.sin(mid) * dt

        od = Odometry()
        od.header.stamp = now.to_msg()
        od.header.frame_id = self.frame_id
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation = yaw_to_quat(self.yaw)
        od.twist.twist.linear.x = self.v
        od.twist.twist.angular.z = self.w

        # 协方差按「最后一次接受的 GNSS 有多老」给，别写死 0.05 装乐观
        age = self.gate.age(time.time())
        pos_var = 0.05 + 0.01 * min(age, 30.0) ** 2
        for i, var in enumerate((pos_var, pos_var, 1e3, 1e3, 1e3, 0.5)):
            od.pose.covariance[i * 7] = var
        od.twist.covariance[0] = 0.02
        od.twist.covariance[7] = 1e3
        od.twist.covariance[35] = 0.05
        self.odo_pub.publish(od)

        tf = TransformStamped()
        tf.header.stamp = od.header.stamp
        tf.header.frame_id = self.frame_id
        tf.child_frame_id = self.base_frame
        tf.transform.translation.x = self.x
        tf.transform.translation.y = self.y
        tf.transform.rotation = od.pose.pose.orientation
        self.tf_bc.sendTransform(tf)

    def publish_status(self) -> None:
        g = self.gate
        payload = {
            'x': round(self.x, 3),
            'y': round(self.y, 3),
            'yaw': round(math.degrees(self.yaw), 1),
            'v': round(self.v, 3),
            'w': round(self.w, 3),
            'cmd_src': self.cmd_src,
            'bias_z': round(self.bias_z, 5),
            # 指令 vs IMU 的二重确认：blocked=True 表示「发了速度但车没动」，
            # 这时 /odom 的位置按原地处理（累计 2 s 仍无响应即触发）
            'motion': {
                'blocked': bool(self.verdict.blocked) if self.verdict else False,
                'reason': self.verdict.reason if self.verdict else '',
                'turn_fail_s': round(self.verdict.turn_fail_s, 2) if self.verdict else 0.0,
                'lin_fail_s': round(self.verdict.lin_fail_s, 2) if self.verdict else 0.0,
                'slip_suspect': bool(self.verdict.slip_suspect) if self.verdict else False,
                'acc_lp': round(self.acc_lp, 3),
                'acc_jitter': round(self.acc_jit, 3),
                'gyro': round(self.imu_gyro, 3),
            },
            'gnss': {
                'state': g.state,
                'fix': self.gnss_fix,
                'sats': self.gnss_sats,
                'hdop': self.gnss_hdop,
                'age': None if g.age(time.time()) == float('inf')
                       else round(g.age(time.time()), 2),
                'aligned': bool(self.aligner.aligned),
                'offset_deg': (None if self.aligner.offset is None
                               else round(math.degrees(self.aligner.offset), 1)),
                'used': g.n_used,
                'rejected': g.n_rejected,
                'jumps': g.n_jump,
                'last_pull': [round(self.last_pull[0], 3),
                              round(self.last_pull[1], 3)],
                'innov': (None if self.last_innov != self.last_innov
                          else round(self.last_innov, 2)),
                'reanchors': self.n_reanchor,
            },
        }
        self.status_pub.publish(String(data=json.dumps(payload)))


def main() -> None:
    rclpy.init()
    node = A3dOdom()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception as exc:  # noqa: BLE001
        # Ctrl-C / SIGTERM 正常退出，别打 traceback（见 a3d_node.main 注释）
        if type(exc).__name__ not in ('ExternalShutdownException', 'RCLError'):
            raise
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:  # noqa: BLE001 - 已经被信号处理关过了
            pass


if __name__ == '__main__':
    main()
