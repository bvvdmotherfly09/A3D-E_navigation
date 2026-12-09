#!/usr/bin/env python3
"""LIO supervisor: reset FAST-LIO + A3D-E when the LIO keeps degrading.

The production board does the same thing from ``tools/run_a3de.sh``: kill
``fastlio_mapping`` and ``a3d_e_node``; a watchdog restarts them, so the map is
re-anchored at the robot's current pose and A3D-E drops its stale virtual
points.  This node is the simulation equivalent.

Trigger (conservative):
  * ``/gnss/align.health`` is ``DEGRADED``/``REANCHOR`` and
  * a recent physical-speed reject is present (``speed_reject`` or
    ``speed_rejects`` > 0), i.e. the LIO translation is physically impossible,
  * continuously for ``degraded_time`` seconds,
  * with a ``cooldown`` between resets and at most ``max_resets``.

The launch files start ``fast_lio`` and ``a3d_e_node`` with ``respawn=True``;
the enu bridge and surface builder subscribe to ``/lio/reset`` and re-anchor
their frame / drop the stale M2.
"""
from __future__ import annotations

import json
import os
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String


class LioSupervisor(Node):
    def __init__(self) -> None:
        super().__init__('lio_supervisor')

        self.enabled = bool(self.declare_parameter('enabled', True).value)
        self.health_topic = str(self.declare_parameter(
            'health_topic', '/gnss/align').value)
        self.reset_topic = str(self.declare_parameter(
            'reset_topic', '/lio/reset').value)
        self.degraded_time = float(self.declare_parameter(
            'degraded_time', 2.0).value)
        self.cooldown = float(self.declare_parameter(
            'cooldown', 20.0).value)
        self.max_resets = int(self.declare_parameter(
            'max_resets', 4).value)
        self.health_timeout = float(self.declare_parameter(
            'health_timeout', 3.0).value)
        self.lio_pattern = str(self.declare_parameter(
            'lio_pattern', 'fastlio_mapping').value)
        self.a3d_pattern = str(self.declare_parameter(
            'a3d_pattern', 'a3d_e_node').value)

        self.health = 'INIT'
        self.speed_rejects = 0
        self.speed_reject = False
        self.health_wall = 0.0
        self.bad_since = None
        self.last_reset = -1e9
        self.resets = 0

        self.create_subscription(String, self.health_topic,
                                 self.on_health, 10)
        self.reset_pub = self.create_publisher(Bool, self.reset_topic, 10)
        self.create_timer(0.5, self.tick)
        self.get_logger().info(
            f'LIO supervisor: trigger {self.degraded_time:.1f}s DEGRADED+'
            f'speed_reject, cooldown {self.cooldown:.0f}s, '
            f'max_resets={self.max_resets}')

    # ------------------------------------------------------------------ input
    def on_health(self, msg: String) -> None:
        try:
            d = json.loads(msg.data)
        except Exception:
            return
        self.health = str(d.get('health', 'INIT'))
        self.speed_reject = bool(d.get('speed_reject', False))
        self.speed_rejects = int(d.get('speed_rejects', 0))
        self.health_wall = time.monotonic()

    # ------------------------------------------------------------------ reset
    def _kill(self, pattern: str) -> None:
        """Kill processes matching ``pattern``, never self/parent.

        The supervisor's own command line contains the parameter values
        ``a3d_e_node`` / ``fastlio_mapping``, so a bare ``pkill -f`` would
        kill the supervisor too (observed as a reset loop).  Resolve PIDs
        with pgrep and filter our own PID and the launch parent.
        """
        try:
            out = subprocess.check_output(
                ['pgrep', '-f', pattern], text=True, timeout=2.0)
        except Exception:
            return
        skip = {os.getpid(), os.getppid()}
        pids = []
        for token in out.split():
            try:
                pid = int(token)
            except ValueError:
                continue
            if pid not in skip:
                pids.append(pid)
        for sig in (signal.SIGTERM, signal.SIGKILL):
            for pid in pids:
                try:
                    os.kill(pid, sig)
                except Exception:
                    pass
            if sig == signal.SIGTERM:
                time.sleep(0.7)

    def reset(self) -> None:
        self.resets += 1
        self.last_reset = time.monotonic()
        self.bad_since = None
        self.get_logger().warning(
            f'LIO RESET #{self.resets}: health={self.health} '
            f'speed_rejects={self.speed_rejects}; resetting LIO + A3D')
        # Tell enu_bridge / surface_builder before the processes go away.
        for _ in range(4):
            self.reset_pub.publish(Bool(data=True))
            time.sleep(0.05)
        if self.a3d_pattern:
            self._kill(self.a3d_pattern)
        if self.lio_pattern:
            self._kill(self.lio_pattern)

    # ------------------------------------------------------------------- tick
    def tick(self) -> None:
        if not self.enabled:
            return
        now = time.monotonic()
        if self.health_wall <= 0.0 or now - self.health_wall > self.health_timeout:
            self.bad_since = None
            return
        bad = (self.health in ('DEGRADED', 'REANCHOR')
               and (self.speed_reject or self.speed_rejects > 0))
        if not bad:
            self.bad_since = None
            return
        if self.bad_since is None:
            self.bad_since = now
            return
        if now - self.bad_since < self.degraded_time:
            return
        if now - self.last_reset < self.cooldown:
            return
        if self.resets >= self.max_resets:
            self.get_logger().error(
                f'LIO RESET budget exhausted ({self.max_resets}); '
                f'health={self.health}')
            self.bad_since = None
            return
        self.reset()


def main(args=None) -> None:
    from rclpy import init, shutdown, spin
    init(args=args)
    node = LioSupervisor()
    try:
        spin(node)
    finally:
        node.destroy_node()
        shutdown()


if __name__ == '__main__':
    main()
