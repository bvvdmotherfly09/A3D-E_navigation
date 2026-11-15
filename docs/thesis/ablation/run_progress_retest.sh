#!/bin/bash
# Progress-checkpoint gate validation: slalom (no false escape), valley
# (start stuck -> escape), concave_26 and trap (success preserved).
set +u
ROOT="$(cd "$(dirname "$0")/../../.." && pwd)"
cd "$ROOT"
source /opt/ros/lyrical/setup.bash
source install/setup.bash
export HOME="$ROOT/.probe_home"
export ROS_HOME="$HOME/ros"
mkdir -p "$HOME" "$ROS_HOME"

run_a3de() {
  local dir=$1 world=$2 gx=$3 gy=$4 spawn=$5 wall=$6
  mkdir -p "$dir"
  echo "[a3de] $world goal=($gx,$gy) spawn=$spawn wall=$wall"
  timeout --signal=INT "$wall" ros2 launch a3d_nav a3d_e_demo.launch.py \
    headless:=true rviz:=false world:="$world" goal_x:="$gx" goal_y:="$gy" \
    v_max:=0.28 spawn_z:="$spawn" drive_mode:=angle control_mode:=direct \
    startup_spin:=false startup_spin_deg:=0.0 \
    odom_topic:=/odom_true use_odom_twist:=false \
    debug_dir:="$dir/debug" dump_every:=200 dump_max:=16 \
    log_csv:="$dir/a3de.csv" escape_csv:="$dir/a3de.escape.csv" > "$dir/a3de.log" 2>&1
  pkill -x gz 2>/dev/null; sleep 2
}

run_a3de "$ROOT/docs/thesis/ablation/data/e2/slalom_28"  a3d_slalom.sdf  28 0 0.65 560
run_a3de "$ROOT/docs/thesis/ablation/data/e2/valley_32"  a3d_valley.sdf  32 0 0.65 560
run_a3de "$ROOT/docs/thesis/ablation/data/concave_26_progress" a3d_concave.sdf 26 0 2.75 900
run_a3de "$ROOT/docs/thesis/ablation/data/trap_progress" a3d_trap.sdf 22 0 2.4 560
echo DONE
