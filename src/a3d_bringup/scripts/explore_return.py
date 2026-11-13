#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""前沿(frontier)自主探索 + 探索完成后返回原点。

依赖已有的 nav2（提供 NavigateToPose 动作）和 slam_toolbox（提供 /map）。

    ros2 run a3d_bringup explore_return.py                 # 开始探索
    ros2 run a3d_bringup explore_return.py --dry-run       # 只打印目标点，不发导航
    ros2 run a3d_bringup explore_return.py --home-x 0 --home-y 0

策略：在 /map 上找"已知空闲且邻接未知"的格子 → 聚类 → 挑最大的一块作为目标
→ 交给 Nav2 规划执行 → 成功就继续找下一块；连续 finish_timeout 秒找不到新前沿，
就导航回原点(默认 0,0) 视为探索完成。
"""

import argparse
import math
import sys
from collections import deque

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener

try:
    from nav2_msgs.action import NavigateToPose
except ImportError:  # 没有 nav2_msgs 时也能跑 --dry-run
    NavigateToPose = None


FREE_MAX = 50      # OccupancyGrid: 0~49 空闲，>=50 占据，-1 未知


class Explorer(Node):
    def __init__(self, args):
        super().__init__('explore_return')
        self.args = args
        self.map = None
        self.robot = None                 # (x, y) in map
        self.last_frontier_at = 0.0
        self.blacklist = set()
        self.goals_sent = 0
        self.busy = False
        self.finished = False
        self.mode = 'wait_map'

        self.create_subscription(OccupancyGrid, '/map', self.on_map, 1)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.client = None
        if not args.dry_run:
            if NavigateToPose is None:
                raise SystemExit('缺少 nav2_msgs，请先安装 ros-humble-navigation2')
            self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        self.create_timer(1.0, self.tick)
        self.get_logger().info(
            f"探索节点启动（dry_run={args.dry_run} 原点=({args.home_x},{args.home_y})）")

    # ------------------------------------------------------------ 输入
    def on_map(self, msg: OccupancyGrid) -> None:
        self.map = msg

    def update_pose(self) -> None:
        try:
            tf = self.tf_buffer.lookup_transform(
                'map', 'base_link', rclpy.time.Time())
            t = tf.transform.translation
            self.robot = (t.x, t.y)
        except Exception:  # noqa: BLE001 - TF 还没建立
            self.robot = None

    # ------------------------------------------------------------ 前沿检测
    def frontiers(self):
        """返回 [(size, cx, cy)]，按大小降序。"""
        m = self.map
        w, h, data = m.info.width, m.info.height, m.data
        res, ori = m.info.resolution, m.info.origin

        def idx(x, y):
            return y * w + x

        def is_free(i):
            return 0 <= data[i] < FREE_MAX

        def is_unknown(i):
            return data[i] < 0

        # 粗筛：每 2 格采一次，降低 CPU
        seeds = []
        step = 2
        for y in range(1, h - 1, step):
            for x in range(1, w - 1, step):
                i = idx(x, y)
                if not is_free(i):
                    continue
                if (is_unknown(idx(x + 1, y)) or is_unknown(idx(x - 1, y))
                        or is_unknown(idx(x, y + 1)) or is_unknown(idx(x, y - 1))):
                    seeds.append((x, y))

        # 用 BFS 把相邻的前沿聚成簇
        seen = set()
        clusters = []
        for sx, sy in seeds:
            if (sx, sy) in seen:
                continue
            q = deque([(sx, sy)])
            seen.add((sx, sy))
            pts = []
            while q:
                x, y = q.popleft()
                pts.append((x, y))
                for dx, dy in ((2, 0), (-2, 0), (0, 2), (0, -2)):
                    nx, ny = x + dx, y + dy
                    if not (1 <= nx < w - 1 and 1 <= ny < h - 1):
                        continue
                    if (nx, ny) in seen or not is_free(idx(nx, ny)):
                        continue
                    i = idx(nx, ny)
                    if (is_unknown(idx(nx + 1, ny)) or is_unknown(idx(nx - 1, ny))
                            or is_unknown(idx(nx, ny + 1)) or is_unknown(idx(nx, ny - 1))):
                        seen.add((nx, ny))
                        q.append((nx, ny))
            if len(pts) >= self.args.min_cluster:
                cx = sum(p[0] for p in pts) / len(pts)
                cy = sum(p[1] for p in pts) / len(pts)
                wx = ori.position.x + (cx + 0.5) * res
                wy = ori.position.y + (cy + 0.5) * res
                clusters.append((len(pts), wx, wy))

        clusters.sort(key=lambda c: -c[0])
        return clusters

    def pick_goal(self):
        """选一个够远、没被拉黑的前沿。"""
        if self.map is None or self.robot is None:
            return None
        rx, ry = self.robot
        for size, wx, wy in self.frontiers():
            d = math.hypot(wx - rx, wy - ry)
            if d < self.args.min_goal_dist or d > self.args.max_goal_dist:
                continue
            if (round(wx, 1), round(wy, 1)) in self.blacklist:
                continue
            self.get_logger().info(f"前沿簇 {size} 点 → 目标 ({wx:.2f}, {wy:.2f}) 距离 {d:.2f} m")
            return wx, wy
        return None

    # ------------------------------------------------------------ 导航
    def send_goal(self, x, y, label='frontier'):
        self.busy = True
        self.goals_sent += 1
        if self.args.dry_run:
            self.get_logger().info(f"[dry-run] 目标 {label} ({x:.2f}, {y:.2f})")
            self.busy = False
            self.last_frontier_at = self.get_clock().now().nanoseconds / 1e9
            return
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = float(x)
        pose.pose.position.y = float(y)
        pose.pose.orientation.w = 1.0
        goal.pose = pose
        self.client.wait_for_server(timeout_sec=5.0)
        self.get_logger().info(f"发送目标 {label} → ({x:.2f}, {y:.2f})")
        fut = self.client.send_goal_async(goal)
        fut.add_done_callback(lambda f: self.on_goal_response(f, x, y, label))

    def on_goal_response(self, future, x, y, label='frontier'):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn(f"目标被拒绝 ({x:.2f}, {y:.2f})，拉黑")
            self.blacklist.add((round(x, 1), round(y, 1)))
            self.busy = False
            return
        handle.get_result_async().add_done_callback(
            lambda f: self.on_goal_result(f, x, y, label))

    def on_goal_result(self, future, x, y, label='frontier'):
        status = future.result().status
        now = self.get_clock().now().nanoseconds / 1e9
        if status == 4:  # SUCCEEDED
            self.get_logger().info(f"到达 {label} ({x:.2f}, {y:.2f})")
            self.last_frontier_at = now
            if label == 'home':
                self.mode = 'returned'
                self.finished = True
                self.get_logger().info("✔ 已返回原点，探索完成（Ctrl-C 退出）")
        else:
            self.get_logger().warn(f"{label} ({x:.2f}, {y:.2f}) 失败 status={status}")
            self.blacklist.add((round(x, 1), round(y, 1)))
            if label == 'home':
                self.mode = 'returned'
                self.finished = True
                self.get_logger().warn("回原点失败，停止（请人工接管）")
        self.busy = False

    # ------------------------------------------------------------ 主循环
    def tick(self) -> None:
        if self.finished:
            return
        now = self.get_clock().now().nanoseconds / 1e9
        self.update_pose()

        if self.map is None:
            return
        if self.robot is None:
            self.get_logger().debug('等待 map→base_link 的 TF')
            return

        if self.last_frontier_at == 0.0:
            self.last_frontier_at = now

        if self.busy:
            return

        # 第一帧有地图和位姿后进入探索状态
        if self.mode == 'wait_map':
            self.mode = 'exploring'
            self.last_frontier_at = now
            self.get_logger().info("定位就绪，开始前沿探索")
            return

        if self.mode == 'exploring':
            goal = self.pick_goal()
            if goal is not None:
                self.last_frontier_at = now
                self.send_goal(*goal)
                return
            idle = now - self.last_frontier_at
            if idle < self.args.finish_timeout:
                return
            self.get_logger().info(f"连续 {idle:.0f}s 没有新前沿，开始返回原点")
            self.mode = 'returning'
            self.send_goal(self.args.home_x, self.args.home_y, label='home')
            return

    def destroy_node(self) -> bool:
        return super().destroy_node()


def main() -> int:
    ap = argparse.ArgumentParser(description='前沿探索 + 返回原点')
    ap.add_argument('--dry-run', action='store_true', help='只算目标不发导航')
    ap.add_argument('--min-cluster', type=int, default=8, help='前沿簇最小格数')
    ap.add_argument('--min-goal-dist', type=float, default=0.8, help='忽略太近的前沿')
    ap.add_argument('--max-goal-dist', type=float, default=8.0, help='忽略太远的前沿')
    ap.add_argument('--finish-timeout', type=float, default=20.0,
                    help='多久没有新前沿就认为探索完成')
    ap.add_argument('--home-x', type=float, default=0.0)
    ap.add_argument('--home-y', type=float, default=0.0)
    args, _ = ap.parse_known_args()

    rclpy.init(args=sys.argv)
    node = Explorer(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
