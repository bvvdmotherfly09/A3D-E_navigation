#!/bin/bash
# E2 remaining trap types: concave_32, slalom_28, occlusion_22.
# Each: A3D baseline vs A3D-E V1.2 (rear_point=true, side/tangential/goal-free).
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"
BASE="$ROOT/docs/thesis/ablation/data/e2"
mkdir -p "$BASE"

run_one() {
  local algo=$1 id=$2 world=$3 gx=$4 gy=$5 spawn=$6 wall=$7
  local dir="$BASE/$id"
  mkdir -p "$dir"
  echo "[$id/$algo] world=$world goal=($gx,$gy) spawn=$spawn wall=${wall}s"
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

run_one a3de concave_32 a3d_concave.sdf  32 0 2.75 900
run_one a3d  concave_32 a3d_concave.sdf  32 0 2.75 360
run_one a3de slalom_28  a3d_slalom.sdf   28 0 0.65 560
run_one a3d  slalom_28  a3d_slalom.sdf   28 0 0.65 420
run_one a3de occlusion_22 a3d_occlusion.sdf 22 0 0.6 560
run_one a3d  occlusion_22 a3d_occlusion.sdf 22 0 0.6 420
echo DONE
