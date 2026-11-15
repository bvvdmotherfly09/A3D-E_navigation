#!/bin/bash
# E2 groups 2-4: greedy / random / sa (rear_point=false) on a3d_trap.
# escape_selector is written into the installed a3d_e_params.yaml because the
# node-specific section takes precedence over the launch parameter dict.
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"
BASE="$ROOT/docs/thesis/ablation/data/selector_trap"
CFG="$ROOT/install/a3d_nav/share/a3d_nav/config/a3d_e_params.yaml"
COMMON=(headless:=true rviz:=false world:=a3d_trap.sdf goal_x:=22 goal_y:=0
        v_max:=0.28 spawn_z:=2.4 drive_mode:=angle control_mode:=direct
        startup_spin:=false startup_spin_deg:=0.0
        odom_topic:=/odom_true use_odom_twist:=false)
for sel in greedy random sa; do
  echo "[selector] $sel"
  sed -i "s/^    escape_selector: .*/    escape_selector: $sel/" "$CFG"
  sed -i "s/^    rear_point: .*/    rear_point: false/" "$CFG"
  timeout --signal=INT 420 ros2 launch a3d_nav a3d_e_demo.launch.py "${COMMON[@]}" \
    debug_dir:="$BASE/$sel/debug" dump_every:=200 dump_max:=12 \
    log_csv:="$BASE/$sel.csv" escape_csv:="$BASE/$sel.escape.csv" > "$BASE/$sel.log" 2>&1
  pkill -x gz 2>/dev/null; sleep 2
done
echo DONE
