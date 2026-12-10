#!/usr/bin/env python3
"""web_ui 的 ROS「兜底」小工具：在**独立进程**里做一次 ROS 操作，结果打成 JSON。

为什么需要它
------------
rclpy 默认在 `rclpy.init()` 时装自己的信号处理器（`SignalHandlerOptions.ALL`，
SIGINT + SIGTERM）。后果是这条链上的坑：

    pkill(SIGTERM) web_ui.py
      → 进程**不退出**（SIGTERM 被 rclpy 收走），只是 `rcl_shutdown` 了上下文
      → `lidar_watch` 里的 spin 抛 ExternalShutdownException → finally 里
        `node.destroy_node()` + `rclpy.shutdown()`
      → HTTP 页面还活着（serve_forever 在另一个线程），任务启停（纯子进程 +
        闩锁文件）也还能用 —— **但进程内所有 client/publisher 都变成**
        `cannot use Destroyable because destruction was requested`
      → 「清空地图」「前往目标」永远失败，而且下次启动 web_ui 抢不到 8080

这个脚本用 subprocess 起一个**干净的** ROS 进程，不等不靠死上下文，专门给
web_ui 兜底。慢一点（2–4 s），但一定走得通。

用法
----
  a3d_ros_cli.py service /a3d/clear_map std_srvs/srv/Trigger [--timeout 8]
  a3d_ros_cli.py goal X Y [--frame map] [--repeat 5]
  a3d_ros_cli.py topics

stdout 永远是一行 JSON：
  service: {"ok": true, "success": true, "message": "...", "service": "/a3d/clear_map"}
  goal   : {"ok": true, "published": 5, "x": 1.0, "y": 2.0}
  topics : {"ok": true, "topics": ["/a3d/status", ...]}
失败：   {"ok": false, "reason": "service_unavailable|timeout|ros_error", "error": "..."}
"""
from __future__ import annotations

import argparse
import json
import sys
import time


def _emit(d: dict) -> int:
    print(json.dumps(d, ensure_ascii=False), flush=True)
    return 0


def _fail(reason: str, error: str) -> int:
    return _emit({"ok": False, "reason": reason, "error": error})


def main() -> int:
    ap = argparse.ArgumentParser(description="web_ui 的 ROS 兜底工具（一次调用一个进程）")
    sub = ap.add_subparsers(dest="cmd", required=True)

    s = sub.add_parser("service", help="调一次服务，打印 success/message")
    s.add_argument("name")
    s.add_argument("type")
    s.add_argument("--timeout", type=float, default=8.0)

    g = sub.add_parser("goal", help="发一次 /goal_pose")
    g.add_argument("x", type=float)
    g.add_argument("y", type=float)
    g.add_argument("--topic", default="/goal_pose")
    g.add_argument("--frame", default="map")
    g.add_argument("--repeat", type=int, default=5)

    sub.add_parser("topics", help="列话题名")

    a = ap.parse_args()

    try:
        import rclpy
        from rosidl_runtime_py.utilities import get_service  # 服务用这个，
        # 不能用 get_message：它会报 "Expected the full name of a message"
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy)
    except Exception as exc:  # noqa: BLE001
        return _fail("ros_unavailable", f"{type(exc).__name__}: {exc}")

    try:
        rclpy.init(args=None)
    except Exception as exc:  # noqa: BLE001
        return _fail("ros_init_failed", f"{type(exc).__name__}: {exc}")

    node = rclpy.create_node("a3d_ros_cli")
    try:
        if a.cmd == "topics":
            return _emit({"ok": True, "topics": sorted(t for t, _ in
                                                       node.get_topic_names_and_types())})

        if a.cmd == "goal":
            from geometry_msgs.msg import PoseStamped

            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            pub = node.create_publisher(PoseStamped, a.topic, qos)
            msg = PoseStamped()
            msg.header.frame_id = a.frame
            msg.header.stamp = node.get_clock().now().to_msg()
            msg.pose.position.x = float(a.x)
            msg.pose.position.y = float(a.y)
            msg.pose.orientation.w = 1.0
            for _ in range(max(1, a.repeat)):     # 连发几次，绕开发现竞态
                pub.publish(msg)
                time.sleep(0.1)
            return _emit({"ok": True, "published": max(1, a.repeat),
                          "x": a.x, "y": a.y, "topic": a.topic, "frame": a.frame})

        # ---- service ----
        try:
            srv_type = get_service(a.type)
        except Exception as exc:  # noqa: BLE001
            return _fail("bad_type", f"{a.type}: {exc}")
        cli = node.create_client(srv_type, a.name)
        # 等目标出现（内部会自己 spin）
        if not cli.wait_for_service(timeout_sec=min(a.timeout, 5.0)):
            return _fail("service_unavailable",
                         f"{a.name} 在 {min(a.timeout, 5.0):.1f}s 内没出现"
                         f"（A3D-E 起来了吗？ros2 service list | grep {a.name}）")
        fut = cli.call_async(srv_type.Request())
        # 必须 spin_until_future_complete：只 sleep 不 spin 的话 future 永远
        # 不会完成（第一版就是这么写错的，超时 8 s 后报"没响应"）。
        rclpy.spin_until_future_complete(node, fut, timeout_sec=a.timeout)
        if not fut.done():
            return _fail("timeout", f"{a.name} 在 {a.timeout:.1f}s 内没响应")
        try:
            res = fut.result()
        except Exception as exc:  # noqa: BLE001 - 服务端抛异常会到这里
            return _fail("service_error", f"{type(exc).__name__}: {exc}")
        return _emit({"ok": True, "service": a.name,
                      "success": bool(getattr(res, "success", False)),
                      "message": str(getattr(res, "message", ""))})
    except Exception as exc:  # noqa: BLE001
        return _fail("ros_error", f"{type(exc).__name__}: {exc}")
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass


if __name__ == "__main__":
    sys.exit(main())
