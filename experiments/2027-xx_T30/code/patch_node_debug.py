#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Add env-gated motion debug logging to a3d_node.py (A3D_DEBUG_MOTION=1).

Idempotent; keeps a .bak_debug copy for revert. Only prints, never changes logic.
"""
import os
import shutil

SRC = '/home/Villiers/a3d_ws/src/a3d_nav/a3d_nav/a3d_node.py'
BAK = SRC + '.bak_debug'
MARK = '# A3D_DEBUG_MOTION'

if not os.path.exists(BAK):
    shutil.copy2(SRC, BAK)
    print('backup ->', BAK)

txt = open(SRC, encoding='utf-8').read()
if MARK in txt:
    print('already patched')
    raise SystemExit(0)

# 1) _publish_motion: log the command actually sent
anchor1 = '''        # The setpoint is also the input of the inter-anchor dead reckoning.
        self._last_cmd_v = float(cmd.linear.x)'''
patch1 = '''        if os.environ.get('A3D_DEBUG_MOTION'):  # A3D_DEBUG_MOTION
            self.get_logger().info(
                f'DBG pub v={cmd.linear.x:.3f} w={cmd.angular.z:.3f} state={self.state}')
        # The setpoint is also the input of the inter-anchor dead reckoning.
        self._last_cmd_v = float(cmd.linear.x)'''
assert anchor1 in txt
txt = txt.replace(anchor1, patch1, 1)

# 2) _drive: log gate values before branching
anchor2 = '''    def _drive(self, result, dist: float) -> None:
        cmd = Twist()
        if dist <= self.goal_tol:'''
patch2 = '''    def _drive(self, result, dist: float) -> None:
        cmd = Twist()
        if os.environ.get('A3D_DEBUG_MOTION'):  # A3D_DEBUG_MOTION
            self.get_logger().info(
                f'DBG drive dist={dist:.2f} vr={result.v_ratio:.3f} theta={result.theta:.2f} '
                f'deadlock={self.deadlock_v:.3f} vmax={self.v_max:.2f} vmin={self.v_min:.2f} '
                f'tip={self.turn_in_place:.2f} lookahead={self.lookahead:.2f}')
        if dist <= self.goal_tol:'''
assert anchor2 in txt
txt = txt.replace(anchor2, patch2, 1)

# 3) control loop: log state machine each frame
anchor3 = '''        result = self.evaluate_planning(pts_eval, bearing)
        self.last_result = result'''
patch3 = '''        result = self.evaluate_planning(pts_eval, bearing)
        self.last_result = result
        if os.environ.get('A3D_DEBUG_MOTION'):  # A3D_DEBUG_MOTION
            self.get_logger().info(
                f'DBG frame={self.frames} state={self.state} scan={getattr(self.scan, "active", None)} '
                f'scan_done={self.scan_done} spin_done={self.spin_done} '
                f'vr={result.v_ratio:.3f} theta={result.theta:.2f} bearing={bearing:.2f}')'''
assert anchor3 in txt
txt = txt.replace(anchor3, patch3, 1)

open(SRC, 'w', encoding='utf-8').write(txt)
print('patched', SRC)
