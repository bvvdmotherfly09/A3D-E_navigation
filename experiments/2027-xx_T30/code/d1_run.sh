#!/usr/bin/env bash
# One D1 run: world arm pair seed outdir
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u
W="$1"; ARM="$2"; PAIR="$3"; SEED="$4"; OUT="$5"
export IGN_PARTITION="d1_${W}_${ARM}_${PAIR}_${SEED}"
if [ "$ARM" = "M" ]; then A=1; else A=2; fi
export ROS_DOMAIN_ID=$(( ( ${#W} * 31 + PAIR * 7 + SEED * 3 + A ) % 200 + 1 ))
CFG="$HOME/a3d_ws/install/a3d_nav/share/a3d_nav/config"
mkdir -p "$OUT"
python3 - "$W" "$PAIR" "$SEED" > "$OUT/pose.txt" <<'EOF'
import json, sys, math
w, pi, seed = sys.argv[1], int(sys.argv[2]), int(sys.argv[3])
d = json.load(open('/mnt/d/Dev/Projects/A3D-E/_cache/d1_pairs.json'))
p = d[w + '.sdf']['pairs'][pi-1]
sx, sy = p['start']; gx, gy = p['goal']
gyaw = math.atan2(gy-sy, gx-sx)
offs = [(0,0,0), (0.25,0,0)]
dx, dy, dyaw = offs[seed-1]
wx = sx + math.cos(gyaw)*dx - math.sin(gyaw)*dy
wy = sy + math.sin(gyaw)*dx + math.cos(gyaw)*dy
# goal in odom frame: odom origin is the spawn point
gxo = gx - sx
gyo = gy - sy
z0 = float(p.get('start_z_hf', p.get('start_z', 0.0)))
spawn_z = (z0 + 0.35) if (w + '.sdf') == 'rubicon.sdf' else 0.10
print(f'{wx} {wy} 1.57079632679 {gxo} {gyo} {spawn_z} {z0}')
EOF
read -r SX SY SYAW GX GY SPAWNZ GROUNDZ < "$OUT/pose.txt"

if [ "$W" = "rubicon" ]; then
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_rubicon_world.py "$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" "$OUT/world.sdf" 0 >/dev/null
else
  python3 /mnt/d/Dev/Projects/A3D-E/_cache/patch_dune_world.py "$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" "$OUT/world.sdf" >/dev/null
fi

ros2 launch ugv_gazebo sim.launch.py headless:=true world:="$OUT/world.sdf" \
  spawn_x:=$SX spawn_y:=$SY spawn_z:=$SPAWNZ spawn_yaw:=$SYAW rviz:=false > "$OUT/sim.log" 2>&1 &
SIMPID=$!
NODEPID=""; RELAYPID=""
cleanup() {
  [ -n "$NODEPID" ] && kill -INT "$NODEPID" 2>/dev/null || true
  [ -n "$RELAYPID" ] && kill -INT "$RELAYPID" 2>/dev/null || true
  [ -n "${SURFPID:-}" ] && kill -INT "$SURFPID" 2>/dev/null || true
  pkill -INT -f "ign gazebo" 2>/dev/null || true
  kill -INT "$SIMPID" 2>/dev/null || true
  sleep 2
  pkill -9 -f "ign gazebo" 2>/dev/null || true
}
trap cleanup EXIT
sleep 20
ARGS=(--ros-args --params-file "$CFG/a3d_params.yaml"
  -p use_sim_time:=true -p source:=localmap_v15 -p drive_mode:=velocity
  -p map_frame:=odom -p localmap_frame:=odom
  -p goal_x:=$GX -p goal_y:=$GY -p v_max:=0.28 -p control_rate_hz:=16.0
  -p goal_tolerance:=0.5 -p startup_spin:=true -p startup_spin_timeout:=25.0 -p escape_enabled:=false -p failure_watchdog:=false)
python3 /mnt/d/Dev/Projects/A3D-E/_cache/transform_cloud2.py > "$OUT/relay.log" 2>&1 &
RELAYPID=$!
SURFPID=""
if [ "$ARM" = "M" ]; then
  ARGS+=(-p map_enabled:=true -p use_map_for_a3d:=true -p map_res:=0.08)
else
  ARGS+=(-p map_enabled:=false -p use_map_for_a3d:=false
         -p local_map_topic:=/livox/lidar/points_odom)
fi

ros2 run a3d_nav a3d_node "${ARGS[@]}" > "$OUT/node.log" 2>&1 &
NODEPID=$!
sleep 120
echo "== $W $ARM P$PAIR S$SEED =="
grep -E '^\[INFO\].*a3d_node' "$OUT/node.log" | tail -3 || true
