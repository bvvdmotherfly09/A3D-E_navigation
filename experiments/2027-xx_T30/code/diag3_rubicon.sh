#!/usr/bin/env bash
# Check whether angular velocity actually rotates the UGV in the Rubicon world.
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u
OUT=/tmp/diag3_rubicon
rm -rf "$OUT"; mkdir -p "$OUT"
export IGN_PARTITION="diag3_rubicon"
export ROS_DOMAIN_ID=79
WORLD_RAW="$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/rubicon.sdf"
python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_rubicon_world.py "$WORLD_RAW" "$OUT/world.sdf" 0 >/dev/null
ros2 launch ugv_gazebo sim.launch.py headless:=true world:="$OUT/world.sdf" \
  spawn_x:=-5.2 spawn_y:=0.4 spawn_z:=3.85 spawn_yaw:=0.0 rviz:=false > "$OUT/sim.log" 2>&1 &
SIMPID=$!
cleanup() {
  pkill -INT -f "ign gazebo" 2>/dev/null || true
  kill -INT "$SIMPID" 2>/dev/null || true
  sleep 2
  pkill -9 -f "ign gazebo" 2>/dev/null || true
}
trap cleanup EXIT
sleep 22
echo "=== pose before ==="
timeout 6 ign model -m ugv --pose 2>&1 | tail -12
echo "=== publish angular z=0.6 for 3 s ==="
timeout 1 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{angular: {z: 0.6}}" > /dev/null 2>&1 || true
sleep 2
echo "=== pose after ==="
timeout 6 ign model -m ugv --pose 2>&1 | tail -12
echo "=== odom after ==="
timeout 6 ros2 topic echo /odom --once 2>&1 | grep -A5 "orientation:" | head -8
