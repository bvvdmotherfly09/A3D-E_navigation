#!/usr/bin/env python3
"""在 `map` 帧发布"机器人 + 雷达 FOV + A3D 势场/TFSH"标记，供 rviz 叠在 local-map 上看。

为什么需要这个：
    `a3d_node` 的 `/a3d/markers` 用的是 **`base_link`** 帧（点位在机器人系里算的），
    而 bag 里没有 `map → odom → base_link` 的 TF 链 —— 所以 Fixed Frame = `map` 时
    `/a3d/markers` **一个都显示不出来**。这个节点改从 `/a3d/status`（JSON，里面
    x/y/yaw 本来就是 map 系）取位姿，全部标记都直接发在 `map` 帧，**不需要任何 TF**。

发布 `/a3d/robot_view`（MarkerArray）：

| ns | 类型 | 含义 |
|---|---|---|
| `robot_body` | CUBE | 底盘盒子 0.28×0.19×0.12 m，青色 |
| `robot_lidar` | SPHERE | 雷达位置（195 mm 高），白色小球 |
| `a3d_fov` | TRIANGLE_LIST | **FOV 环带** r=1…6 m × 24 扇区，按 `h` 上色，半透明 |
| `a3d_fov_ring` | LINE_STRIP | r_min / r_max 的圆环参考线 |
| **`tfsf_h`** | CUBE × N | **TFSH 极坐标直方图**：每扇区一根径向条，**长度 ∝ h_i** |
| `tfsf_h_line` | LINE_STRIP | 把各扇区 h_i 端点连成曲线（看整体形状）|
| `tfsf_gate` | CUBE × 24 | 硬门控 `candidates[i]`：真=绿、假=暗红 |
| `robot_heading` | ARROW | 机器人真实朝向（绿）|
| `a3d_best` | ARROW | A3D 选中的方向 `best_path`（红）|
| `a3d_goal_dir` | ARROW | 目标方位 `goal_bearing`（品红）|
| `robot_label` | TEXT | `state / dist / v_ratio` |
| `robot_trail` | LINE_STRIP | 走过的轨迹（永久保留，便于回放时看整段路径）|

**只显示"当下这一帧"**，每帧都会：

  1. 把本帧没再发的 `(ns, id)` 显式发 `Marker.DELETE` —— 典型就是 `h` 掉到 0 的
     TFSH 条、`best_path` 变成 -1 时的红色箭头（现场看到的"前几帧残留"就是它）；
  2. 给每个 marker 设 0.5 s `lifetime`，节点停更或挂掉也不会留幽灵。

用法::

    python3 robot_marker.py                      # 订 /a3d/status，发 /a3d/robot_view
    python3 robot_marker.py --rate 10            # 限 10 Hz
    python3 robot_marker.py --no-tfsh            # 不画 TFSH 直方图
    python3 robot_marker.py --tfsh-width 0.2     # 调条宽
    python3 robot_marker.py --body 0.30,0.20,0.12
"""
import argparse
import json
import math
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

LIFETIME_NS = 500_000_000       # 0.5 s
MARKER_Z = 0.0                  # 标记基准 z（map 原点）


def hcol(hh):
    """h ∈ [0,1] → (r,g,b)：0 红、1 绿（和 a3d_node 的 /a3d/markers 一致）。"""
    hh = max(0.0, min(1.0, float(hh)))
    return (1.0 - hh, hh, 0.15)


def _color(c):
    from std_msgs.msg import ColorRGBA
    o = ColorRGBA()
    o.r, o.g, o.b, o.a = c
    return o


def _point(x, y, z):
    from geometry_msgs.msg import Point
    p = Point()
    p.x, p.y, p.z = float(x), float(y), float(z)
    return p


def _yaw_q(m, yaw):
    m.pose.orientation.z = math.sin(yaw / 2.0)
    m.pose.orientation.w = math.cos(yaw / 2.0)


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
        self.trail_on = not args.no_trail
        self.trail_max = int(args.trail_max)
        self._trail = []
        self._last = 0.0
        self._prev_keys = set()
        self._cur_keys = set()
        self.pub = self.create_publisher(MarkerArray, args.out, 5)
        self.create_subscription(String, args.topic, self.on_status, 20)
        self.get_logger().info(
            f'robot_view → {args.out}  (frame={self.frame}, 订 {args.topic}, '
            f'FOV {self.r_min:g}–{self.r_max:g} m × {self.n_sect} 扇区, '
            f'TFSH={"on" if self.tfsh else "off"})')

    # ------------------------------------------------------------ helpers
    def _base(self, ns, mid, mtype, stamp):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = int(mid)
        m.type = mtype
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        # rviz 的 marker 默认永久保留；给个略长于发布周期的寿命，
        # 万一某个 id 这一帧没更新（或节点挂了）它会自己消失，不留幽灵。
        m.lifetime.sec = 0
        m.lifetime.nanosec = LIFETIME_NS
        return m

    def _add(self, arr, m):
        """加入本帧并记下 (ns,id)，供末尾做"消失即删"。"""
        arr.markers.append(m)
        self._cur_keys.add((m.ns, m.id))
        return m

    def _delete(self, arr, ns, mid, stamp):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = stamp
        m.ns = ns
        m.id = int(mid)
        m.action = Marker.DELETE
        m.lifetime.sec = 0
        m.lifetime.nanosec = 0
        return self._add(arr, m)

    def _arrow(self, arr, ns, mid, stamp, x, y, z, yaw, length, color):
        m = self._base(ns, mid, Marker.ARROW, stamp)
        m.scale.x = 0.05           # 杆径
        m.scale.y = 0.10           # 头径
        m.scale.z = length
        m.pose.position.x = x
        m.pose.position.y = y
        m.pose.position.z = z
        _yaw_q(m, yaw)
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return self._add(arr, m)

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
        self._cur_keys = set()
        h = [float(v) for v in (d.get('h') or [])]
        cand = d.get('candidates') or []
        n = min(self.n_sect, len(h)) if h else self.n_sect
        z0 = self.z

        # ---- 1) 底盘立方体 / 雷达球
        m = self._base('robot_body', 0, Marker.CUBE, stamp)
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.position.z = self.body[2] * 0.5 + z0
        _yaw_q(m, yaw)
        m.scale.x, m.scale.y, m.scale.z = self.body
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 0.9, 1.0, 0.75
        self._add(arr, m)

        m = self._base('robot_lidar', 1, Marker.SPHERE, stamp)
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.position.z = self.lidar_h + z0
        m.scale.x = m.scale.y = m.scale.z = 0.09
        m.color.r = m.color.g = m.color.b = 1.0
        m.color.a = 0.95
        self._add(arr, m)

        # ---- 2) FOV 环带（r_min..r_max × N 扇区），按 h 上色
        if h:
            m = self._base('a3d_fov', 2, Marker.TRIANGLE_LIST, stamp)
            m.scale.x = m.scale.y = m.scale.z = 1.0
            m.pose.position.x, m.pose.position.y = x, y
            m.pose.position.z = z0 + 0.03
            _yaw_q(m, yaw)
            for i in range(n):
                a0 = 2.0 * math.pi * i / n
                a1 = 2.0 * math.pi * (i + 1) / n
                is_cand = bool(cand[i]) if i < len(cand) else True
                r_, g_, b_ = hcol(h[i])
                if not is_cand:
                    r_, g_, b_ = r_ * 0.25 + 0.30, g_ * 0.25 + 0.30, b_ * 0.25 + 0.30
                c = (float(r_), float(g_), float(b_), 0.20 if is_cand else 0.10)
                for (aa, rr) in ((a0, self.r_min), (a1, self.r_min), (a1, self.r_max),
                                 (a0, self.r_min), (a1, self.r_max), (a0, self.r_max)):
                    m.points.append(_point(rr * math.cos(aa), rr * math.sin(aa), 0.0))
                    m.colors.append(_color(c))
            self._add(arr, m)

            for k, rr in enumerate((self.r_min, self.r_max)):
                mm = self._base('a3d_fov_ring', 10 + k, Marker.LINE_STRIP, stamp)
                mm.scale.x = 0.02
                mm.color.r = mm.color.g = mm.color.b = 0.85
                mm.color.a = 0.5
                mm.pose.position.x, mm.pose.position.y = x, y
                mm.pose.position.z = z0 + 0.03
                _yaw_q(mm, yaw)
                for i in range(n + 1):
                    aa = 2.0 * math.pi * i / n
                    mm.points.append(_point(rr * math.cos(aa), rr * math.sin(aa), 0.0))
                self._add(arr, mm)

        # ---- 3) TFSH 极坐标直方图：每扇区一根径向条，长度 ∝ h_i
        # h=1 → 到 r_max；h=0 → 不发条，并显式 DELETE 掉上一帧那根（否则会残留）
        if self.tfsh and h:
            span = max(1e-6, self.r_max - self.r_min)
            tips = []
            for i in range(n):
                hh = max(0.0, min(1.0, h[i]))
                ang = yaw + 2.0 * math.pi * i / n
                L = span * hh
                tips.append((ang, self.r_min + L))
                if L < 1e-3:
                    self._delete(arr, 'tfsf_h', i, stamp)
                    continue
                m = self._base('tfsf_h', i, Marker.CUBE, stamp)
                m.pose.position.x = x + (self.r_min + L / 2.0) * math.cos(ang)
                m.pose.position.y = y + (self.r_min + L / 2.0) * math.sin(ang)
                m.pose.position.z = z0 + 0.05
                _yaw_q(m, ang)
                m.scale.x = L
                m.scale.y = self.tfsh_w
                m.scale.z = 0.035
                r_, g_, b_ = hcol(hh)
                m.color.r, m.color.g, m.color.b, m.color.a = r_, g_, b_, 0.85
                self._add(arr, m)

            if len(tips) > 1:
                m = self._base('tfsf_h_line', 3, Marker.LINE_STRIP, stamp)
                m.scale.x = 0.025
                m.color.r = m.color.g = m.color.b = 1.0
                m.color.a = 0.9
                for (ang, rr) in tips + [tips[0]]:
                    m.points.append(_point(x + rr * math.cos(ang),
                                           y + rr * math.sin(ang), z0 + 0.05))
                self._add(arr, m)

            for i in range(min(n, len(cand))):
                ang = yaw + 2.0 * math.pi * i / n
                rr = self.r_max + 0.18
                m = self._base('tfsf_gate', i, Marker.CUBE, stamp)
                m.pose.position.x = x + rr * math.cos(ang)
                m.pose.position.y = y + rr * math.sin(ang)
                m.pose.position.z = z0 + 0.05
                _yaw_q(m, ang)
                m.scale.x, m.scale.y, m.scale.z = 0.14, self.tfsh_w, 0.035
                if bool(cand[i]):
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.2, 0.9
                else:
                    m.color.r, m.color.g, m.color.b, m.color.a = 0.45, 0.1, 0.1, 0.55
                self._add(arr, m)

        # ---- 4) 朝向 / 选中方向 / 目标方位
        self._arrow(arr, 'robot_heading', 20, stamp, x, y, z0 + 0.06, yaw,
                    0.55, (0.1, 1.0, 0.2, 0.95))
        gb = d.get('goal_bearing')
        if gb is not None:
            self._arrow(arr, 'a3d_goal_dir', 22, stamp, x, y, z0 + 0.06,
                        yaw + float(gb), 1.6, (1.0, 0.1, 1.0, 0.9))
        bp = d.get('best_path')
        if bp is not None and int(bp) >= 0:
            self._arrow(arr, 'a3d_best', 21, stamp, x, y, z0 + 0.06,
                        yaw + 2.0 * math.pi * int(bp) / max(1, self.n_sect),
                        1.2, (1.0, 0.15, 0.15, 0.95))

        # ---- 4b) 目标点本身（论文图里要能一眼看到"要去哪"）
        gl = d.get('goal')
        if isinstance(gl, (list, tuple)) and len(gl) >= 2:
            m = self._base('a3d_goal_pos', 24, Marker.SPHERE, stamp)
            m.pose.position.x = float(gl[0])
            m.pose.position.y = float(gl[1])
            m.pose.position.z = z0 + 0.20
            m.scale.x = m.scale.y = m.scale.z = 0.45
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.78, 0.15, 0.95
            self._add(arr, m)
            m = self._base('a3d_goal_pos', 25, Marker.TEXT_VIEW_FACING, stamp)
            m.pose.position.x = float(gl[0])
            m.pose.position.y = float(gl[1])
            m.pose.position.z = z0 + 0.95
            m.scale.z = 0.42
            m.text = 'GOAL'
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.78, 0.15, 0.95
            self._add(arr, m)

        # ---- 5) 文字
        m = self._base('robot_label', 30, Marker.TEXT_VIEW_FACING, stamp)
        m.pose.position.x, m.pose.position.y = x, y
        m.pose.position.z = z0 + 0.55
        m.scale.z = 0.22
        vr = d.get('v_ratio')
        m.text = (f"{d.get('state')}  dist={d.get('dist')}"
                  + (f"  vR={float(vr):.2f}" if vr is not None else ''))
        m.color.r = m.color.g = m.color.b = 1.0
        m.color.a = 0.95
        self._add(arr, m)

        # ---- 6) 走过的轨迹（只在回放/实时都保留，life=0 表示永久）
        if self.trail_on:
            if (not self._trail) or math.hypot(x - self._trail[-1][0],
                                               y - self._trail[-1][1]) > 0.02:
                self._trail.append((x, y))
                if len(self._trail) > self.trail_max:
                    del self._trail[:len(self._trail) - self.trail_max]
            if len(self._trail) > 1:
                m = self._base('robot_trail', 40, Marker.LINE_STRIP, stamp)
                m.lifetime.sec = 0
                m.lifetime.nanosec = 0
                m.scale.x = 0.05
                m.color.r, m.color.g, m.color.b, m.color.a = 0.25, 0.75, 1.0, 0.85
                for (tx, ty) in self._trail:
                    m.points.append(_point(tx, ty, z0 + 0.02))
                self._add(arr, m)

        # ---- 7) 本帧没再发的 (ns,id) 一律显式删除，彻底避免残留
        # （典型：h 掉到 0 的 TFSH 条、best_path 变成 -1 时的红色箭头）
        for (ns, mid) in sorted(self._prev_keys - self._cur_keys):
            self._delete(arr, ns, mid, stamp)
        self._prev_keys = set(self._cur_keys)

        self.pub.publish(arr)


def main(argv=None):
    ap = argparse.ArgumentParser(description='在 map 帧发布机器人 + FOV + TFSH 标记')
    ap.add_argument('--topic', default='/a3d/status')
    ap.add_argument('--out', default='/a3d/robot_view')
    ap.add_argument('--frame', default='map')
    ap.add_argument('--rate', type=float, default=15.0, help='最大发布频率 [Hz]')
    # 默认 0.0（map 原点）而不是 a3d_node 的 marker_z=-0.35：实测这几段 bag 的地面
    # 薄片在 z≈-0.06…-0.15，用 -0.35 会把整个标记埋到地面下面去。
    ap.add_argument('--z', type=float, default=MARKER_Z, help='标记基准 z（默认 0）')
    ap.add_argument('--body', default='0.28,0.19,0.12', help='底盘尺寸 长,宽,高 [m]')
    ap.add_argument('--lidar-h', type=float, default=0.195, help='雷达安装高 [m]')
    ap.add_argument('--r-min', type=float, default=1.0)
    ap.add_argument('--r-max', type=float, default=6.0)
    ap.add_argument('--sectors', type=int, default=24)
    ap.add_argument('--no-tfsh', action='store_true', help='不画 TFSH 直方图')
    ap.add_argument('--tfsh-width', type=float, default=0.16, help='TFSH 条宽 [m]')
    ap.add_argument('--no-trail', action='store_true', help='不画走过的轨迹')
    ap.add_argument('--trail-max', type=int, default=5000, help='轨迹最多保留点数')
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
