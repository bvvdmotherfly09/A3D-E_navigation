#!/bin/bash
# Valley fix (360 deg startup spin to build the map before driving) + ESCAPE
# 2 m / 300-frame progress gate; rerun valley (A3D + A3D-E) and concave_26
# (A3D-E; A3D baseline already 14.45 m FAILED).
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"
BASE="$ROOT/docs/thesis/ablation/data"

run_one() {
  local algo=$1 dir=$2 world=$3 gx=$4 gy=$5 spawn=$6 spin=$7 wall=$8
  mkdir -p "$dir"
  echo "[$algo] $world goal=($gx,$gy) spin=$spin wall=$wall"
  local launcher="a3d_demo.launch.py"
  [ "$algo" = "a3de" ] && launcher="a3d_e_demo.launch.py"
  timeout --signal=INT "$wall" ros2 launch a3d_nav "$launcher" \
    headless:=true rviz:=false world:="$world" goal_x:="$gx" goal_y:="$gy" \
    v_max:=0.28 spawn_z:="$spawn" drive_mode:=angle control_mode:=direct \
    startup_spin:="$spin" startup_spin_deg:=$([ "$spin" = true ] && echo 360 || echo 0) \
    odom_topic:=/odom_true use_odom_twist:=false \
    debug_dir:="$dir/$algo/debug" dump_every:=200 dump_max:=16 \
    log_csv:="$dir/$algo.csv" escape_csv:="$dir/$algo.escape.csv" > "$dir/$algo.log" 2>&1
  pkill -x gz 2>/dev/null; sleep 2
}

run_one a3d  "$BASE/e2/valley_32" a3d_valley.sdf 32 0 0.65 true 720
run_one a3de "$BASE/e2/valley_32" a3d_valley.sdf 32 0 0.65 true 720
run_one a3de "$BASE/concave_26_progress2" a3d_concave.sdf 26 0 2.75 false 900
echo DONE
