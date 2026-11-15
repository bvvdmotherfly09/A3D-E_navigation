#!/bin/bash
# E2 four-group ablation on a3d_trap.sdf with the current code:
#   1) A3D baseline
#   2) A3D + greedy virtual target (sector-only, rear_point=false)
#   3) A3D + random escape      (sector-only, rear_point=false)
#   4) A3D-E (rear_point=true, SA, V1.2 chain + D4/reset fix)
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"
BASE="$ROOT/docs/thesis/ablation/data/selector_trap_v2"
CFG="$ROOT/install/a3d_nav/share/a3d_nav/config/a3d_e_params.yaml"
mkdir -p "$BASE"
COMMON=(headless:=true rviz:=false world:=a3d_trap.sdf goal_x:=22 goal_y:=0
        v_max:=0.28 spawn_z:=2.4 drive_mode:=angle control_mode:=direct
        startup_spin:=false startup_spin_deg:=0.0
        odom_topic:=/odom_true use_odom_twist:=false)

echo "[1/4] A3D"
timeout --signal=INT 300 ros2 launch a3d_nav a3d_demo.launch.py "${COMMON[@]}" \
  debug_dir:="$BASE/a3d/debug" dump_every:=200 dump_max:=12 \
  log_csv:="$BASE/a3d.csv" > "$BASE/a3d.log" 2>&1
pkill -x gz 2>/dev/null; sleep 2

for sel in greedy random; do
  echo "[$sel] sector escape"
  sed -i "s/^    escape_selector: .*/    escape_selector: $sel/" "$CFG"
  sed -i "s/^    rear_point: .*/    rear_point: false/" "$CFG"
  timeout --signal=INT 420 ros2 launch a3d_nav a3d_e_demo.launch.py "${COMMON[@]}" \
    debug_dir:="$BASE/$sel/debug" dump_every:=200 dump_max:=12 \
    log_csv:="$BASE/$sel.csv" > "$BASE/$sel.log" 2>&1
  pkill -x gz 2>/dev/null; sleep 2
done

echo "[4/4] A3D-E full"
sed -i "s/^    escape_selector: .*/    escape_selector: sa/" "$CFG"
sed -i "s/^    rear_point: .*/    rear_point: true/" "$CFG"
timeout --signal=INT 620 ros2 launch a3d_nav a3d_e_demo.launch.py "${COMMON[@]}" \
  debug_dir:="$BASE/a3de/debug" dump_every:=200 dump_max:=12 \
  log_csv:="$BASE/a3de.csv" escape_csv:="$BASE/a3de.escape.csv" > "$BASE/a3de.log" 2>&1
pkill -x gz 2>/dev/null; sleep 2
echo DONE
