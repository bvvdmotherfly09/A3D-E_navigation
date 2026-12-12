#!/usr/bin/env bash
# Diagnose Rubicon motion: spawn, then dump /odom and model pose twice, then command cmd_vel.
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u
OUT=/tmp/diag_rubicon
rm -rf "$OUT"; mkdir -p "$OUT"
export IGN_PARTITION="diag_rubicon"
export ROS_DOMAIN_ID=77
WORLD_RAW="$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/rubicon.sdf"
python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_rubicon_world.py "$WORLD_RAW" "$OUT/world.sdf" >/dev/null
ros2 launch ugv_gazebo sim.launch.py headless:=true world:="$OUT/world.sdf" \
  spawn_x:=-5.2 spawn_y:=0.4 spawn_z:=3.85 spawn_yaw:=-2.738 rviz:=false > "$OUT/sim.log" 2>&1 &
SIMPID=$!
cleanup() {
  pkill -INT -f "ign gazebo" 2>/dev/null || true
  kill -INT "$SIMPID" 2>/dev/null || true
  sleep 2
  pkill -9 -f "ign gazebo" 2>/dev/null || true
}
trap cleanup EXIT
sleep 22
echo "=== odom t1 ==="
timeout 6 ros2 topic echo /odom --once 2>&1 | grep -A4 "position:" | head -8
echo "=== model pose ==="
timeout 6 ign model -m ugv --pose 2>&1 | head -4
echo "=== publish cmd_vel 0.2 m/s for 3 s ==="
timeout 4 ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1 &
sleep 4
echo "=== odom t2 ==="
timeout 6 ros2 topic echo /odom --once 2>&1 | grep -A4 "position:" | head -8
echo "=== model pose t2 ==="
timeout 6 ign model -m ugv --pose 2>&1 | head -4
echo "=== topics ==="
ros2 topic list 2>/dev/null | head -20
