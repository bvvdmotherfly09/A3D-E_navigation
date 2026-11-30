#!/usr/bin/env python3
"""在 `map` 帧发布"机器人 + 雷达 FOV"标记，供 rviz 叠加在 local-map 上看。

为什么需要这个：
    `a3d_node` 的 `/a3d/markers` 用的是 **`base_link`** 帧（点位在机器人系里算的），
    而 bag 里没有 `map → odom → base_link` 的 TF 链 —— 所以 Fixed Frame = `map` 时
    `/a3d/markers` **一个都显示不出来**。这个节点改从 `/a3d/status`（JSON，里面
    x/y/yaw 本来就是 map 系）取位姿，全部标记都直接发在 `map` 帧，**不需要任何 TF**。

发布 `/a3d/robot_view`（MarkerArray），内容：

| ns | 类型 | 含义 |
|---|---|---|
| `robot_body` | CUBE | 底盘盒子 0.28×0.19×0.12 m，青色 |
| `robot_lidar` | SPHERE | 雷达位置（195 mm 高），白色小球 |
| `a3d_fov` | TRIANGLE_LIST | **FOV 环带** r=1…6 m × 24 扇区，按 `h` 上色（绿=可通行、红=阻挡、灰=非候选）|
| `a3d_fov_ring` | LINE_STRIP | r_min / r_max 的圆环参考线 |
| `robot_heading` | ARROW | 机器人真实朝向 |
| `tfsf_h` | CUBE ×N | **TFSH 极坐标直方图**：每扇区一根径向条，长度 ∝ h_i，颜色 red→green |
| `tfsf_h_line` | LINE_STRIP | 把各扇区 h_i 端点连成曲线（看整体形状最直观）|
| `tfsf_gate` | CUBE ×N | 候选/非候选的门控指示（`candidates[i]`），候选=绿、非候选=暗红 |
| `a3d_goal_dir` | ARROW | 目标方位 `goal_bearing`（品红），和 `a3d_best` 对比就能看出"有没有往目标走" |
| `a3d_best` | ARROW | A3D 选中的方向（`best_path`）|
| `robot_label` | TEXT_VIEW_FACING | `state / dist / v_ratio` |

用法::

    python3 robot_marker.py                      # 订 /a3d/status，发 /a3d/robot_view
    python3 robot_marker.py --rate 10            # 限 10 Hz
    python3 robot_marker.py --body 0.30,0.20,0.12

也可以当作"实车实时查看"用（不用回放）。
"""
import argparse
import json
import math
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray


def hcol(hh):
    """h ∈ [0,1] → (r,g,b)：0 红、1 绿（和 /a3d/markers 的配色一致，便于对照）。"""
    hh = max(0.0, min(1.0, float(hh)))
    return (1.0 - hh, hh, 0.15)


class RobotView(Node):
    def __init__(self, args):
        super().__init__('a3d_robot_view')
        self.frame = args.frame
        self.min_period = 1.0 / max(1.0, args.rate)
        self.z = args.z
        self.body = args.body
        self.lidar_h = args.lidar_h
        self.r_min, self.r_max = args.r_min, args.r_max
        self.n_sect = args.sectors
        self.tfsh = not args.no_tfsh
        self.tfsh_w = args.tfsh_width
        self._last = 0.0
        self.pub = self.create_publisher(MarkerArray, args.out, 5)
        self.create_subscription(String, args.topic, self.on_status, 20)
        self.get_logger().info(
            f'robot_view → {args.out}  (frame={self.frame}, 订 {args.topic}, '
            f'FOV {self.r_min:g}–{self.r_max:g} m × {self.n_sect} 扇区)')

    # ------------------------------------------------------------ helpers
    def _base(self, ns, mid, mtype, stamp):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        return m

    def _arrow(self, arr, ns, mid, stamp, x, y, z, yaw, length, color):
        m = self._base(ns, mid, Marker.ARROW, stamp)
        m.points = []
        m.scale.x = 0.05           # 杆径
        m.scale.y = 0.10           # 头径
        m.scale.z = length         # 长度
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.color.r, m.color.g, m.color.b, m.color.a = color
        arr.markers.append(m)

    # ------------------------------------------------------------ callback
    def on_status(self, msg):
        now = self.get_clock().now()
        t = now.nanoseconds * 1e-9
        if t - self._last < self.min_period:
            return
        self._last = t
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        x = float(d.get('x') or 0.0)
        y = float(d.get('y') or 0.0)
        yaw = float(d.get('yaw') or 0.0)
        stamp = now.to_msg()
        arr = MarkerArray()

        # ---- 1) 底盘立方体
        m = self._base('robot_body', 0, Marker.CUBE, stamp)
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = self.body[2] * 0.5 + self.z
        m.pose.orientation.z = math.sin(yaw / 2.0)
        m.pose.orientation.w = math.cos(yaw / 2.0)
        m.scale.x, m.scale.y, m.scale.z = self.body
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 1.0, 0.75
        arr.markers.append(m)

        # ---- 2) 雷达位置球
        m = self._base('robot_lidar', 1, Marker.SPHERE, stamp)
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = self.lidar_h + self.z
        m.scale.x = m.scale.y = m.scale.z = 0.09
        m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 1.0, 0.95
        arr.markers.append(m)

        # ---- 3) FOV 环带（r_min..r_max × N 扇区），按 h 上色
        h = d.get('h') or []
        cand = d.get('candidates') or []
        if h:
            n = min(self.n_sect, len(h))
            m = self._base('a3d_fov', 2, Marker.TRIANGLE_LIST, stamp)
            m.scale.x = m.scale.y = m.scale.z = 1.0
            m.pose.orientation.z = math.sin(yaw / 2.0)
            m.pose.orientation.w = math.cos(yaw / 2.0)
            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = self.z + 0.03
            from geometry_msgs.msg import Point
            for i in range(n):
                a0 = 2.0 * math.pi * i / n
                a1 = 2.0 * math.pi * (i + 1) / n
                is_cand = bool(cand[i]) if i < len(cand) else True
                r, g, b = hcol(h[i])
                if not is_cand:                     # 非候选：压暗，别抢眼
                    r, g, b = r * 0.25 + 0.30, g * 0.25 + 0.30, b * 0.25 + 0.30
                c = (float(r), float(g), float(b), 0.20 if is_cand else 0.10)
                for (aa, rr) in ((a0, self.r_min), (a1, self.r_min), (a1, self.r_max),
                                 (a0, self.r_min), (a1, self.r_max), (a0, self.r_max)):
                    p = Point()
                    p.x = rr * math.cos(aa)
                    p.y = rr * math.sin(aa)
                    p.z = 0.0
                    m.points.append(p)
                    m.colors.append(_color(c))
            arr.markers.append(m)

            # 内外圈参考线
            for k, rr in enumerate((self.r_min, self.r_max)):
                mm = self._base('a3d_fov_ring', 10 + k, Marker.LINE_STRIP, stamp)
                mm.scale.x = 0.02
                mm.color.r, mm.color.g, mm.color.b, mm.color.a = 0.85, 0.85, 0.85, 0.5
                mm.pose.position.x = x
                mm.pose.position.y = y
                mm.pose.position.z = self.z + 0.03
                mm.pose.orientation.z = math.sin(yaw / 2.0)
                mm.pose.orientation.w = math.cos(yaw / 2.0)
                from geometry_msgs.msg import Point
                for i in range(n + 1):
                    aa = 2.0 * math.pi * i / n
                    p = Point()
                    p.x = rr * math.cos(aa)
                    p.y = rr * math.sin(aa)
                    p.z = 0.0
                    mm.points.append(p)
                arr.markers.append(mm)

        # ---- 3b) TFSH 极坐标直方图：每扇区一根径向条，长度 ∝ h_i
        # 这是 A3D 的 Terrain Free Space Histogram（a3d_core.evaluate 里的 h_i）。
        # 长度映射：h=1 → 到 r_max，h=0 → 停在 r_min，所以一眼能看出"这个方向有多通"。
        # 颜色沿用 a3d_node 的约定（r=1-h, g=h），和 /a3d/markers 能对上。
        if self.tfsh and h:
            n = min(self.n_sect, len(h))
            span = max(1e-6, self.r_max - self.r_min)
            tips = []
            for i in range(n):
                hh = max(0.0, min(1.0, float(h[i])))
                ang = yaw + 2.0 * math.pi * i / n
                L = span * hh
                tip_r = self.r_min + L
                tips.append((ang, tip_r))
                if L < 1e-3:
                    continue
                m = self._base('tfsf_h', i, Marker.CUBE, stamp)
                m.pose.position.x = x + (self.r_min + L / 2.0) * math.cos(ang)
                m.pose.position.y = y + (self.r_min + L / 2.0) * math.sin(ang)
                m.pose.position.z = self.z + 0.05
                m.pose.orientation.z = math.sin(ang / 2.0)
                m.pose.orientation.w = math.cos(ang / 2.0)
                m.scale.x = L
                m.scale.y = self.tfsh_w
                m.scale.z = 0.035
                r_, g_, b_ = hcol(hh)
                m.color.r, m.color.g, m.color.b, m.color.a = r_, g_, b_, 0.85
                arr.markers.append(m)

            # 端点连线：整体形状（凹形死路会看出"中间塌下去"）
            if len(tips) > 1:
                from geometry_msgs.msg import Point
                m = self._base('tfsf_h_line', 3, Marker.LINE_STRIP, stamp)
                m.scale.x = 0.025
                m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 1.0, 1.0, 0.9
                for (ang, rr) in tips + [tips[0]]:
                    p_ = Point()
                    p_.x = x + rr * math.cos(ang)
                    p_.y = y + rr * math.sin(ang)
                    p_.z = self.z + 0.05
                    m.points.append(p_)
                arr.markers.append(m)

            # 门控指示：候选=绿、非候选（已观测但被 flatness/min_path_cells 挡）=暗红
            for i in range(n):
                if i >= len(cand):
                    break
                ang = yaw + 2.0 * math.pi * i / n
                rr = self.r_max + 0.18
                m = self._base('tfsf_gate', i, Marker.CUBE, stamp)
                m.pose.position.x = x + rr * math.cos(ang)
                m.pose.position.y = y + rr * math.sin(ang)
                m.pose.position.z = self.z + 0.05
                m.pose.orientation.z = math.sin(ang / 2.0)
                m.pose.orientation.w = math.cos(ang / 2.0)
                m.scale.x, m.scale.y, m.scale.z = 0.14, self.tfsh_w, 0.035
                if bool(cand[i]):
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.2, 0.9
                else:
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.45, 0.1, 0.1, 0.55
                arr.markers.append(m)

        # ---- 4) 朝向 / 选中方向
        self._arrow(arr, 'robot_heading', 20, stamp, x, y, self.z + 0.06,
                    yaw, 0.55, (0.1, 1.0, 0.2, 0.95))
        gb = d.get('goal_bearing')
        if gb is not None:
            self._arrow(arr, 'a3d_goal_dir', 22, stamp, x, y, self.z + 0.06,
                        yaw + float(gb), 1.6, (1.0, 0.1, 1.0, 0.9))
        bp = d.get('best_path')
        if bp is not None and int(bp) >= 0:
            n = self.n_sect
            self._arrow(arr, 'a3d_best', 21, stamp, x, y, self.z + 0.06,
                        yaw + 2.0 * math.pi * int(bp) / n, 1.2,
                        (1.0, 0.15, 0.15, 0.95))

        # ---- 5) 文字
        m = self._base('robot_label', 30, Marker.TEXT_VIEW_FACING, stamp)
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = self.z + 0.55
        m.scale.z = 0.22
        vr = d.get('v_ratio')
        m.text = (f"{d.get('state')}  dist={d.get('dist')}"
                  + (f"  vR={float(vr):.2f}" if vr is not None else ''))
        m.color.r = m.color.g = m.color.b = 1.0
        m.color.a = 0.95
        arr.markers.append(m)

        self.pub.publish(arr)


def _color(c):
    from std_msgs.msg import ColorRGBA
    o = ColorRGBA()
    o.r, o.g, o.b, o.a = c
    return o


def main(argv=None):
    ap = argparse.ArgumentParser(description='在 map 帧发布机器人 + FOV 标记')
    ap.add_argument('--topic', default='/a3d/status')
    ap.add_argument('--out', default='/a3d/robot_view')
    ap.add_argument('--frame', default='map')
    ap.add_argument('--rate', type=float, default=15.0, help='最大发布频率 [Hz]')
    # 默认 0.0（map 原点）而不是 a3d_node 的 marker_z=-0.35：
    # 实测这几段 bag 的地面薄片在 z≈-0.06…-0.13，用 -0.35 会把整个标记埋到地面
    # 下面去（俯视/3D 都看不见）。0.0 时盒子占 0…0.12 m、FOV 环带在 0.03 m，
    # 正好浮在地面薄片之上。地形起伏大时用 --z 整体上下挪。
    ap.add_argument('--z', type=float, default=0.0, help='标记基准 z（默认 map 原点 0）')
    ap.add_argument('--body', default='0.28,0.19,0.12',
                    help='底盘尺寸 长,宽,高 [m]')
    ap.add_argument('--lidar-h', type=float, default=0.195, help='雷达安装高 [m]')
    ap.add_argument('--r-min', type=float, default=1.0)
    ap.add_argument('--r-max', type=float, default=6.0)
    ap.add_argument('--sectors', type=int, default=24)
    ap.add_argument('--no-tfsh', action='store_true', help='不画 TFSH 直方图')
    ap.add_argument('--tfsh-width', type=float, default=0.16, help='TFSH 条宽 [m]')
    a = ap.parse_args(argv)
    a.body = tuple(float(v) for v in a.body.split(','))

    rclpy.init()
    node = RobotView(a)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
