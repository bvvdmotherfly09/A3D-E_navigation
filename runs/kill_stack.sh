#!/usr/bin/env bash
# Kill leftover A3DE nodes that belong to the *same* ROS domain and Gazebo
# partition as this shell.  Parallel ablation workers use different
# ROS_DOMAIN_ID / GZ_PARTITION, so they are left alone.
#
# Usage:  ROS_DOMAIN_ID=10 GZ_PARTITION=a3de_0 ./runs/kill_stack.sh
set +u

python3 - <<'PY'
import glob
import os
import signal

want_domain = os.environ.get("ROS_DOMAIN_ID", "")
want_part = os.environ.get("GZ_PARTITION", "")
keys = (
    "install/a3d_nav/lib",
    "install/fast_lio/lib",
    "install/ugv_gazebo/lib",
    "install/livox_mid360_sim/lib",
    "ros_gz_bridge/parameter_bridge",
    "gz-sim-main",
)
me, pp = os.getpid(), os.getppid()
killed = []
for path in glob.glob("/proc/[0-9]*/cmdline"):
    try:
        pid = int(path.split("/")[2])
        if pid in (me, pp):
            continue
        cmd = open(path, "rb").read().replace(b"\0", b" ").decode("utf-8", "ignore")
        if not any(k in cmd for k in keys):
            continue
        env = open(f"/proc/{pid}/environ", "rb").read().split(b"\0")
        env = dict(item.split(b"=", 1) for item in env if b"=" in item)
        dom = env.get(b"ROS_DOMAIN_ID", b"").decode()
        part = env.get(b"GZ_PARTITION", b"").decode()
        if want_domain and dom and dom != want_domain:
            continue
        if want_part and part and part != want_part:
            continue
        os.kill(pid, signal.SIGKILL)
        killed.append(pid)
    except Exception:
        pass
print(f"kill_stack: {len(killed)} process(es) on domain={want_domain or '*'} "
      f"partition={want_part or '*'}")
PY
