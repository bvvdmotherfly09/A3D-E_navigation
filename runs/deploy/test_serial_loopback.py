#!/usr/bin/env python3
"""Serial-transport loopback test for ``lower_bridge`` (no hardware).

Creates a pseudo-terminal pair, runs the *installed* bridge against the slave
end with ``transport:=serial``, and plays the STM32 side on the master end:

  * it never sends an unsolicited READY (models "the board booted before the
    bridge opened the port"), so the bridge must elicit STATUS with ``?``;
  * it answers ``?`` with ``STATUS ... ready=1``;
  * it logs every ``V,<l>,<r>`` / ``S`` line and checks the rps conversion and
    the setpoint-timeout stop.

Run:  python3 runs/deploy/test_serial_loopback.py
Exit: 0 = all checks passed.
"""
from __future__ import annotations

import math
import os
import pty
import select
import subprocess
import sys
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
DOMAIN = '77'
WHEEL_R = 0.025
GAUGE = 0.15

master, slave = pty.openpty()
slave_name = os.ttyname(slave)
lines: list[tuple[float, str]] = []
stop = threading.Event()


def board() -> None:
    """Fake STM32: answer '?' and 'V', never send READY unprompted."""
    buf = b''
    while not stop.is_set():
        r, _, _ = select.select([master], [], [], 0.1)
        if not r:
            continue
        try:
            data = os.read(master, 4096)
        except OSError:
            return
        buf += data
        while b'\n' in buf:
            raw, buf = buf.split(b'\n', 1)
            line = raw.decode(errors='ignore').strip()
            if not line:
                continue
            lines.append((time.monotonic(), line))
            if line.startswith('?'):
                os.write(master, b'STATUS state=idle yaw=0.0 ready=1 yawv=1 '
                                b'age=0.10 dirv=1\n')
            elif line.startswith('V,'):
                os.write(master, b'OK V\n')
            elif line.startswith('S'):
                os.write(master, b'OK STOP\n')


threading.Thread(target=board, daemon=True).start()

env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
cmd = (
    'source /opt/ros/lyrical/setup.bash && '
    f'source {ROOT}/install/setup.bash && '
    f'exec {ROOT}/install/a3d_nav/lib/a3d_nav/lower_bridge '
    '--ros-args -p transport:=serial '
    f'-p port:={slave_name} -p baud:=115200 '
    '-p control_mode:=direct -p use_sim_time:=false'
)
log = open('/tmp/a3de_serial_bridge.log', 'w')
proc = subprocess.Popen(['bash', '-c', cmd], env=env, stdout=log,
                        stderr=subprocess.STDOUT)

os.environ['ROS_DOMAIN_ID'] = DOMAIN
rclpy.init()
node = Node('serial_loopback_driver')
pub = node.create_publisher(Twist, '/a3d/motion_setpoint', 10)

t0 = time.monotonic()
moved = False
setpoint = Twist()
setpoint.linear.x = 0.2
setpoint.angular.z = 0.1
while time.monotonic() - t0 < 9.0:
    ph = time.monotonic() - t0
    if 1.0 <= ph < 5.0:
        pub.publish(setpoint)
    elif ph >= 5.0:
        pub.publish(Twist())
    rclpy.spin_once(node, timeout_sec=0.01)

print('--- board log ---')
for t, ln in lines:
    print(f'{t - t0:6.2f}s  {ln}')
print('-----------------')
stop.set()
proc.terminate()
try:
    proc.wait(timeout=3)
except subprocess.TimeoutExpired:
    proc.kill()
log.close()

# ------------------------------------------------------------------ analyse
vs = [(t, ln) for t, ln in lines if ln.startswith('V,')]
ss = [(t, ln) for t, ln in lines if ln.startswith('S')]
qs = [ln for _, ln in lines if ln.startswith('?')]

ok = True


def check(name: str, cond: bool, detail: str) -> None:
    global ok
    print(f'[{"PASS" if cond else "FAIL"}] {name:22s} {detail}')
    ok = ok and cond


check('status_poll', len(qs) >= 1, f'{len(qs)} "?" while waiting for READY')
check('ready_via_status', len(vs) >= 5, f'{len(vs)} V lines after STATUS')
if vs:
    dt = vs[-1][0] - vs[0][0]
    check('v_rate', dt > 0 and len(vs) / dt > 1.0,
          f'{len(vs)} lines in {dt:.1f}s (>=1/s heartbeat)')
    parts = vs[0][1].split(',')
    try:
        sl, sr = float(parts[1]), float(parts[2])
        vl = 0.2 - 0.5 * 0.1 * GAUGE
        vr = 0.2 + 0.5 * 0.1 * GAUGE
        el = vl / (2 * math.pi * WHEEL_R)
        er = vr / (2 * math.pi * WHEEL_R)
        check('rps_math', abs(sl - el) < 0.02 and abs(sr - er) < 0.02,
              f'V,{sl:.3f},{sr:.3f} expected {el:.3f},{er:.3f}')
    except (IndexError, ValueError):
        check('rps_math', False, f'bad line {vs[0][1]!r}')
else:
    check('v_rate', False, 'no V lines')
    check('rps_math', False, 'no V lines')

if ss:
    check('stop_on_timeout', ss[0][0] - (t0 + 5.0) < 1.5,
          f'S {ss[0][0] - (t0 + 5.0):.2f}s after the setpoint stopped')
else:
    check('stop_on_timeout', False, 'no S after setpoint timeout')

node.destroy_node()
rclpy.shutdown()
os.close(master)
os.close(slave)
print('RESULT:', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
