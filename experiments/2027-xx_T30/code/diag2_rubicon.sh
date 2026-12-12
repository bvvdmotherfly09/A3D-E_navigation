#!/usr/bin/env bash
# Diagnose Rubicon TF/odom chain: does odom->base_link exist and track motion?
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u
OUT=/tmp/diag2_rubicon
rm -rf "$OUT"; mkdir -p "$OUT"
export IGN_PARTITION="diag2_rubicon"
export ROS_DOMAIN_ID=78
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
echo "=== tf frames ==="
timeout 8 ros2 topic echo /tf --once > "$OUT/tf1.txt" 2>&1
head -c 600 "$OUT/tf1.txt"
echo
echo "=== tf2 odom->base_link ==="
timeout 10 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | head -12
echo "=== odom ==="
timeout 6 ros2 topic echo /odom --once 2>&1 | grep -A3 "position:" | head -5
echo "=== node-free: publish cmd_vel 3 s ==="
timeout 1 ros2 topic pub -r 20 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}}" > /dev/null 2>&1 || true
echo "=== odom after move ==="
timeout 6 ros2 topic echo /odom --once 2>&1 | grep -A3 "position:" | head -5
echo "=== tf_static head ==="
timeout 5 ros2 topic echo /tf_static --once 2>&1 | grep -E "frame_id|child_frame" | head -12
