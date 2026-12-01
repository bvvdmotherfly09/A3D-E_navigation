#!/usr/bin/env python3
"""One-shot memory snapshot (RSS / PSS / peak) for the A3DE stack."""
import os
import re
import sys

OUT = sys.argv[1]

ROLES = [
    ('fastlio',   r'fastlio_mapping'),
    ('a3d_e',     r'a3d_e_node'),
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


d = {}
for pid in os.listdir('/proc'):
    if not pid.isdigit():
        continue
    try:
        cmd = open(f'/proc/{pid}/cmdline', 'rb').read().replace(b'\0', b' ').decode('utf-8', 'ignore')
        role = role_of(cmd)
        if role is None:
            continue
        status = open(f'/proc/{pid}/status', 'rb').read().decode('utf-8', 'ignore')
        vals = {}
        for line in status.splitlines():
            for k in ('VmRSS', 'VmHWM', 'VmPeak', 'Threads'):
                if line.startswith(k + ':'):
                    vals[k] = int(line.split()[1])
        pss = 0
        try:
            for line in open(f'/proc/{pid}/smaps_rollup'):
                if line.startswith('Pss:'):
                    pss = int(line.split()[1])
                    break
        except Exception:
            pass
        d.setdefault(role, dict(n=0, rss=0, pss=0, hwm=0, peak=0, thr=0))
        e = d[role]
        e['n'] += 1
        e['rss'] += vals.get('VmRSS', 0)
        e['pss'] += pss
        e['hwm'] = max(e['hwm'], vals.get('VmHWM', 0))
        e['peak'] = max(e['peak'], vals.get('VmPeak', 0))
        e['thr'] += vals.get('Threads', 0)
    except Exception:
        pass

with open(OUT, 'w') as f:
    f.write('role,n,rss_mb,pss_mb,hwm_mb,peak_mb,threads\n')
    for role in sorted(d):
        e = d[role]
        f.write(f"{role},{e['n']},{e['rss']/1024:.1f},{e['pss']/1024:.1f},"
                f"{e['hwm']/1024:.1f},{e['peak']/1024:.1f},{e['thr']}\n")
print(open(OUT).read())
