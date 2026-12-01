#!/usr/bin/env python3
"""Sample per-process CPU / RSS from /proc at 2 Hz.  No ROS, no dependencies."""
import os
import re
import time
import sys

INTERVAL = 0.5
OUT = sys.argv[1]

ROLES = [
    ('fastlio',   r'fastlio_mapping'),
    ('a3d_e',     r'a3d_e_node'),
    ('a3d',       r'/a3d_node'),
    ('bridge',    r'lower_bridge'),
    ('emulator',  r'lower_emulator'),
    ('gz_bridge', r'parameter_bridge'),
    ('rsp',       r'robot_state_publisher'),
    ('static_tf', r'static_transform_publisher'),
    ('livox',     r'livox_clean'),
    ('odom_tf',   r'odom_tf\.py'),
    ('launch',    r'ros2 launch'),
    ('gz',        r'gz sim|gz-sim|gz_sim|ign gazebo'),
]


def role_of(cmd):
    for name, pat in ROLES:
        if re.search(pat, cmd):
            return name
    return None


def read_proc(pid):
    try:
        with open(f'/proc/{pid}/stat', 'rb') as f:
            data = f.read().decode('utf-8', 'ignore')
        rest = data[data.rindex(')') + 2:].split()
        ticks = int(rest[11]) + int(rest[12])
        threads = int(rest[17])
        with open(f'/proc/{pid}/status', 'rb') as f:
            st = f.read().decode('utf-8', 'ignore')
        rss = 0
        for line in st.splitlines():
            if line.startswith('VmRSS:'):
                rss = int(line.split()[1])
                break
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'ignore')
        return ticks, rss, threads, cmd
    except Exception:
        return None


def meminfo():
    d = {}
    with open('/proc/meminfo') as f:
        for line in f:
            k, v = line.split(':', 1)
            d[k] = int(v.split()[0])
    return d['MemAvailable'], d['SwapFree']


f = open(OUT, 'w')
f.write('t,pid,role,cpu_pct,rss_mb,threads,avail_mb,swap_free_mb\n')
prev = {}
t0 = time.monotonic()
last = t0

while True:
    now = time.monotonic()
    if now - last < INTERVAL:
        time.sleep(INTERVAL - (now - last))
        continue
    now = time.monotonic()
    dt = now - last
    last = now
    cur = {}
    for pid in os.listdir('/proc'):
        if not pid.isdigit():
            continue
        got = read_proc(pid)
        if got is None:
            continue
        role = role_of(got[3])
        if role is None:
            continue
        cur[int(pid)] = (got[0], got[1], got[2], role)
    avail, swapfree = meminfo()
    for pid, (ticks, rss, threads, role) in cur.items():
        old = prev.get(pid)
        cpu = 0.0 if old is None else (ticks - old) / 100.0 / dt * 100.0
        f.write(f'{now - t0:.2f},{pid},{role},{cpu:.2f},{rss / 1024.0:.1f},'
                f'{threads},{avail / 1024.0:.0f},{swapfree / 1024.0:.0f}\n')
    f.flush()
    prev = {p: v[0] for p, v in cur.items()}
