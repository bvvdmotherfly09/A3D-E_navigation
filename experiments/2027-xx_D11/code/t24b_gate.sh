#!/bin/bash
# T-24b generic world qualification gate (Q1-Q4, Q6 instrumented).
# Usage: t24b_gate.sh <label> <world_topic> <src_sdf> <outdir> <spawn_x> <spawn_y> <spawn_z> <spawn_yaw>
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u
LABEL="$1"; WORLD="$2"; SRC="$3"; OUT="$4"
SX="$5"; SY="$6"; SZ="$7"; SYAW="$8"
mkdir -p "$OUT"
CFG=/mnt/d/Dev/Projects/A3D-E/_cache

python3 "$CFG/t24b_patch_world.py" "$SRC" "$OUT/world.sdf" > "$OUT/patch.log" 2>&1

ros2 launch ugv_gazebo sim.launch.py headless:=true world:="$OUT/world.sdf" \
  spawn_x:=$SX spawn_y:=$SY spawn_z:=$SZ spawn_yaw:=$SYAW rviz:=false > "$OUT/sim.log" 2>&1 &
SIMPID=$!
cleanup() {
  pkill -INT -f "ign gazebo" 2>/dev/null || true
  kill -INT "$SIMPID" 2>/dev/null || true
  sleep 2
  pkill -9 -f "ign gazebo" 2>/dev/null || true
}
trap cleanup EXIT

echo "[$LABEL] waiting 75 s for world load ..."
sleep 75

echo "== probe (lidar/odom/attitude/zero-cmd) =="
timeout 60 python3 "$CFG/t24a_probe.py" > "$OUT/probe.txt" 2>&1 || true
cat "$OUT/probe.txt"

echo "== world pose (drift) =="
timeout 60 python3 "$CFG/t24b_worldpose.py" "$WORLD" "$OUT/worldpose.json" > "$OUT/worldpose.txt" 2>&1 || true
cat "$OUT/worldpose.txt"

echo "== RTF (60 s) =="
echo "note: RTF read from stats below; wall-clock ratio computed separately"
timeout 12 ign topic -e -t "/world/$WORLD/stats" 2>/dev/null | head -c 3000 > "$OUT/stats.txt" || true
head -c 1200 "$OUT/stats.txt"
echo

echo "== sim errors =="
grep -nE "ERROR|Exception|Aborted|Unable to|Segmentation" "$OUT/sim.log" | head -15 || true
echo "== sim tail =="
tail -12 "$OUT/sim.log"
echo "[$LABEL] DONE"
