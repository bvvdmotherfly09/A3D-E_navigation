#!/bin/bash
# After the D4 progress gate: retest slalom_28 A3D-E (regression check) and
# run valley_32 A3D / A3D-E.
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"
BASE="$ROOT/docs/thesis/ablation/data/e2"

run_one() {
  local algo=$1 id=$2 world=$3 gx=$4 gy=$5 spawn=$6 wall=$7
  local dir="$BASE/$id"; mkdir -p "$dir"
  echo "[$id/$algo] wall=${wall}s"
  if [ "$algo" = "a3d" ]; then
    timeout --signal=INT "$wall" ros2 launch a3d_nav a3d_demo.launch.py \
      headless:=true rviz:=false world:="$world" goal_x:="$gx" goal_y:="$gy" \
      v_max:=0.28 spawn_z:="$spawn" drive_mode:=angle control_mode:=direct \
      startup_spin:=false startup_spin_deg:=0.0 \
      odom_topic:=/odom_true use_odom_twist:=false \
      debug_dir:="$dir/a3d/debug" dump_every:=200 dump_max:=12 \
      log_csv:="$dir/a3d.csv" > "$dir/a3d.log" 2>&1
  else
    timeout --signal=INT "$wall" ros2 launch a3d_nav a3d_e_demo.launch.py \
      headless:=true rviz:=false world:="$world" goal_x:="$gx" goal_y:="$gy" \
      v_max:=0.28 spawn_z:="$spawn" drive_mode:=angle control_mode:=direct \
      startup_spin:=false startup_spin_deg:=0.0 \
      odom_topic:=/odom_true use_odom_twist:=false \
      debug_dir:="$dir/a3de/debug" dump_every:=200 dump_max:=12 \
      log_csv:="$dir/a3de.csv" escape_csv:="$dir/a3de.escape.csv" > "$dir/a3de.log" 2>&1
  fi
  pkill -x gz 2>/dev/null; sleep 2
}

run_one a3de slalom_28 a3d_slalom.sdf 28 0 0.65 560
run_one a3d  valley_32 a3d_valley.sdf 32 0 0.65 440
run_one a3de valley_32 a3d_valley.sdf 32 0 0.65 560
echo DONE
