#!/bin/bash
# T-24 one-round runner (pilot / batch): world method pair seed outdir [duration]
#   world   : maze | rubicon | fortress
#   method  : a3d_e | a3d | apf | dwb | mppi
#   duration: wall seconds for the driving phase (default 180)
set +u
source /opt/ros/humble/setup.bash
source "$HOME/a3d_ws/install/setup.bash"
set -u

W="$1"; METHOD="$2"; PAIR="$3"; SEED="$4"; OUT="$5"; DUR="${6:-180}"
CFG=/mnt/d/Dev/Projects/A3D-E/_cache
CFGDIR="$HOME/a3d_ws/install/a3d_nav/share/a3d_nav/config"
mkdir -p "$OUT"
export IGN_PARTITION="t24_${W}_${METHOD}_${PAIR}_${SEED}"
# ROS_DOMAIN_ID: per-slot override for parallel execution (avoids cross-talk between
# concurrently running cells whose formula ids collide); falls back to the frozen
# per-cell formula when run sequentially.
export ROS_DOMAIN_ID="${T24_DOMAIN_ID:-$(( ( ${#W}*37 + ${#METHOD}*11 + PAIR*7 + SEED*3 ) % 200 + 1 ))}"

python3 - "$W" "$PAIR" "$SEED" "$OUT" "$METHOD" > "$OUT/pose.txt" <<'EOF'
import json, math, os, sys
world, pair, seed, out, method = sys.argv[1], int(sys.argv[2]), int(sys.argv[3]), sys.argv[4], sys.argv[5]
repo = '/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/pairs'
pairs_path = os.path.join(repo, '%s_pairs.json' % world)
data = json.load(open(pairs_path))['pairs']
p = data[pair - 1]
z0 = float(p.get('start_z', 0.0))
if world == 'maze':
    z0 = 0.0  # maze spawn convention (D1/T-23)
sx, sy = p['start']; gx, gy = p['goal']
spawn_yaw = math.atan2(gy - sy, gx - sx)
# seed offsets: frozen per (world, pair, seed) table from the clearance check
# (Rubicon P2/s3 needs the tier-1 fallback -0.20 m/-6 deg); nominal fallback below
offsets_path = '/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/seeds/seed_offsets.json'
try:
    entry = json.load(open(offsets_path))[world][str(pair)][str(seed)]
    dx = float(entry['dx_m'])
    dyaw = math.radians(float(entry['dyaw_deg']))
except Exception:
    nominal = {1: (0.0, 0.0), 2: (0.30, math.radians(10.0)), 3: (-0.30, math.radians(-10.0))}
    dx, dyaw = nominal[seed]
dy = 0.0
wx = sx + math.cos(spawn_yaw) * dx - math.sin(spawn_yaw) * dy
wy = sy + math.sin(spawn_yaw) * dx + math.cos(spawn_yaw) * dy
yaw = spawn_yaw + dyaw
# goal expressed in the spawn (odom) frame
c, s = math.cos(-spawn_yaw), math.sin(-spawn_yaw)
gxr = c * (gx - sx) - s * (gy - sy)
gyr = s * (gx - sx) + c * (gy - sy)
spawn_z = z0 + 0.40
print('%.6f %.6f %.6f %.6f %.6f %.6f' % (wx, wy, yaw, gxr, gyr, spawn_z))
EOF
read -r SX SY SYAW GX GY SPAWNZ < "$OUT/pose.txt"
echo "pose: sx=$SX sy=$SY yaw=$SYAW gx=$GX gy=$GY z=$SPAWNZ" > "$OUT/summary.txt"

case "$W" in
  maze|rubicon) SRC_WORLD="$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" ;;
  fortress) SRC_WORLD="/mnt/d/Dev/Projects/A3D-E/experiments/2027-xx_D11/worlds/fortress_terrain.sdf" ;;
  *) SRC_WORLD="$HOME/RoboTerrain/ros2_ws/src/roverrobotics_ros2/roverrobotics_gazebo/worlds/${W}.sdf" ;;
esac
python3 "$CFG/t24b_patch_world.py" "$SRC_WORLD" "$OUT/world.sdf" > "$OUT/patch.log" 2>&1

run_start=$(date +%s.%N)
# Own session/process group per cell so cleanup never touches a sibling cell's
# simulation under parallel execution (global pkill was unsafe: it killed the
# other in-flight cell's sim, which produced low-RTF/partial cells).
setsid bash -c "exec ros2 launch ugv_gazebo sim.launch.py headless:=true world:=$OUT/world.sdf spawn_x:=$SX spawn_y:=$SY spawn_z:=$SPAWNZ spawn_yaw:=$SYAW rviz:=false" > "$OUT/sim.log" 2>&1 &
SIMPID=$!
# Wait until the simulation + bridge are actually ready (parallel starts can take
# longer than a fixed 20 s under CPU contention; a fixed sleep produced cells with
# an empty recorder when the world had not finished loading). One blocking wait
# (max 90 s) instead of a tight poll loop - the loop itself competed for CPU.
READY=""
if timeout 90 ros2 topic echo /clock --once > /dev/null 2>&1; then
  READY=1
else
  echo "SIM_NOT_READY" > "$OUT/sim_not_ready.flag"
  sleep 20
fi
python3 "$CFG/odom_relay.py" --ros-args -p spawn_x:=$SX -p spawn_y:=$SY -p spawn_yaw:=$SYAW > "$OUT/odom_relay.log" 2>&1 &
ODOMRELAYPID=$!
python3 "$CFG/transform_cloud2.py" > "$OUT/relay.log" 2>&1 &
CLOUDRELAYPID=$!
NODEPID=""; NAV2PID=""; GOALPID=""; RECPID=""; CONTPID=""
cleanup() {
  # per-cell process groups (sim, nav2) + individually owned helpers
  for group in "$SIMPID" "$NAV2PID"; do
    [ -n "$group" ] && kill -INT -- -"$group" 2>/dev/null || true
  done
  for pid in "$NODEPID" "$GOALPID" "$RECPID" "$CONTPID" "$CLOUDRELAYPID" "$ODOMRELAYPID"; do
    [ -n "$pid" ] && kill -INT "$pid" 2>/dev/null || true
  done
  sleep 3
  for group in "$SIMPID" "$NAV2PID"; do
    [ -n "$group" ] && kill -9 -- -"$group" 2>/dev/null || true
  done
  for pid in "$NODEPID" "$GOALPID" "$RECPID" "$CONTPID" "$CLOUDRELAYPID" "$ODOMRELAYPID"; do
    [ -n "$pid" ] && kill -9 "$pid" 2>/dev/null || true
  done
  sleep 1
  if [ -n "$SIMPID" ] && kill -0 "$SIMPID" 2>/dev/null; then
    echo "ENV_LEAK $(date -Iseconds)" > "$OUT/leak.flag"
  fi
}
trap cleanup EXIT
sleep 8

case "$W" in
  maze) WORLD=maze ;;
  rubicon) WORLD=challenge ;;
  fortress) WORLD=fortress_terrain ;;
  *) WORLD="$W" ;;
esac
python3 "$CFG/t24_recorder.py" "$OUT/run.csv" > "$OUT/recorder.log" 2>&1 &
RECPID=$!
timeout $((DUR + 20)) ign topic -e -t "/world/$WORLD/contacts" > "$OUT/contacts.txt" 2>&1 &
CONTPID=$!

case "$METHOD" in
  a3d_e|a3d)
    if [ "$METHOD" = "a3d_e" ]; then EXE=a3d_e_node; MAP=1; else EXE=a3d_node; MAP=0; fi
    ARGS=(--ros-args --params-file "$CFGDIR/a3d_params.yaml"
      -p use_sim_time:=true -p source:=localmap_v15 -p drive_mode:=velocity
      -p map_frame:=odom -p localmap_frame:=odom -p odom_topic:=/odom_rel -p use_odom_twist:=false
      -p goal_x:=$GX -p goal_y:=$GY -p v_max:=0.28 -p control_rate_hz:=16.0
      -p goal_tolerance:=0.4 -p startup_spin:=false -p escape_enabled:=$( [ "$METHOD" = "a3d_e" ] && echo true || echo false ) \
      -p failure_watchdog:=false)
    if [ "$MAP" = "1" ]; then
      ARGS+=(-p map_enabled:=true -p use_map_for_a3d:=true -p map_res:=0.08)
    else
      ARGS+=(-p map_enabled:=false -p use_map_for_a3d:=false -p local_map_topic:=/livox/lidar/points_odom)
    fi
    ros2 run a3d_nav "$EXE" "${ARGS[@]}" > "$OUT/node.log" 2>&1 &
    NODEPID=$!
    ;;
  apf)
    ros2 run a3d_nav apf_node --ros-args \
      -p goal_x:=$GX -p goal_y:=$GY -p v_max:=0.28 -p control_rate_hz:=16.0 \
      -p goal_tolerance:=0.4 -p odom_topic:=/odom_rel -p cloud_topic:=/livox/lidar/points_odom \
      > "$OUT/node.log" 2>&1 &
    NODEPID=$!
    ;;
  dwb|mppi)
    if [ "$METHOD" = "dwb" ]; then PARAMS=$CFG/nav2_dwb_params.yaml; else PARAMS=$CFG/nav2_mppi_params.yaml; fi
    if [ ! -f "$PARAMS" ]; then echo "missing $PARAMS" > "$OUT/node.log"; exit 3; fi
    setsid bash -c "exec ros2 launch nav2_bringup navigation_launch.py params_file:=$PARAMS use_sim_time:=true" > "$OUT/nav2.log" 2>&1 &
    NAV2PID=$!
    sleep 25
    ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
      "{pose: {header: {frame_id: odom}, pose: {position: {x: $GX, y: $GY, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}}" \
      > "$OUT/goal.log" 2>&1 &
    GOALPID=$!
    ;;
  *) echo "unknown method $METHOD" > "$OUT/node.log"; exit 2 ;;
esac

sleep "$DUR"
WALL=$(python3 -c "import time;print(round(time.time()-$run_start,1))")

TRUE=$(timeout 10 python3 "$CFG/read_odom_true.py" 2>/dev/null || true)
echo "TRUE_RAW=$TRUE" > "$OUT/true_raw.txt"
python3 - "$TRUE" "$SX" "$SY" "$SYAW" "$GX" "$GY" "$OUT" "$WALL" "$METHOD" "$W" "$PAIR" "$SEED" "$DUR" <<'EOF'
import csv, json, math, os, re, sys
raw, sx, sy, syaw, gx, gy, out, wall, method, world, pair, seed, dur = sys.argv[1:14]
sx, sy, syaw, gx, gy = float(sx), float(sy), float(syaw), float(gx), float(gy)
wall = float(wall); pair = int(pair); seed = int(seed); dur = float(dur)
c, s = math.cos(-syaw), math.sin(-syaw)
dist = None
if raw.strip():
    tx, ty = [float(v) for v in raw.split()]
    rx, ry = c * (tx - sx) - s * (ty - sy), s * (tx - sx) + c * (ty - sy)
    dist = math.hypot(gx - rx, gy - ry)

rows = []
run_csv = os.path.join(out, 'run.csv')
if os.path.isfile(run_csv):
    with open(run_csv, newline='', encoding='utf-8') as handle:
        rows = list(csv.DictReader(handle))
sim_duration = 0.0
rtf = None
stopped = None
if len(rows) >= 2:
    try:
        sim_t0, sim_t1 = float(rows[0]['sim_t']), float(rows[-1]['sim_t'])
        w_t0, w_t1 = float(rows[0]['wall_t']), float(rows[-1]['wall_t'])
        sim_duration = round(sim_t1 - sim_t0, 2)
        if w_t1 > w_t0:
            rtf = round(sim_duration / (w_t1 - w_t0), 3)
        speeds = []
        for a, b in zip(rows[:-10], rows[1:]):
            dt = float(b['sim_t']) - float(a['sim_t'])
            if dt <= 0:
                continue
            dx = float(b['x']) - float(a['x']); dy = float(b['y']) - float(a['y'])
            speeds.append(math.hypot(dx, dy) / dt)
        if speeds:
            tail = speeds[-10:]
            stopped = bool(sum(tail) / len(tail) < 0.05)
            last = rows[-1]
            rx = c * (float(last['x']) - sx) - s * (float(last['y']) - sy)
            ry = s * (float(last['x']) - sx) + c * (float(last['y']) - sy)
            if dist is None:
                dist = math.hypot(gx - rx, gy - ry)
    except (KeyError, ValueError):
        pass

contacts = 0
contact_times = []
collision_proxy = False
collision_rows = 0
min_range_min = None
if rows:
    try:
        values = [float(row['min_range_fwd']) for row in rows]
        min_range_min = round(min(v for v in values if v >= 0), 3) if any(v >= 0 for v in values) else None
        speeds = []
        for a, b in zip(rows[:-1], rows[1:]):
            dt = float(b['sim_t']) - float(a['sim_t'])
            if dt <= 0:
                speeds.append(0.0)
                continue
            dx = float(b['x']) - float(a['x']); dy = float(b['y']) - float(a['y'])
            speeds.append(math.hypot(dx, dy) / dt)
        speeds.append(speeds[-1] if speeds else 0.0)
        hit_run = 0
        for row, speed in zip(rows, speeds):
            try:
                v_cmd = float(row['v_cmd'])
                rng = float(row['min_range_all'])
            except (KeyError, ValueError):
                continue
            # blocked-by-obstacle: commanding motion but not advancing while an
            # obstacle sits inside the bumper band (self-returns already masked)
            if v_cmd > 0.15 and speed < 0.03 and 0.10 <= rng < 0.60:
                hit_run += 1
                collision_rows = max(collision_rows, hit_run)
                if hit_run >= 10:
                    collision_proxy = True
            else:
                hit_run = 0
    except (KeyError, ValueError):
        pass
contacts_path = os.path.join(out, 'contacts.txt')
if os.path.isfile(contacts_path):
    with open(contacts_path, encoding='utf-8', errors='ignore') as handle:
        text = handle.read()
    contacts = text.count('contact {')
    contact_times = [int(v) for v in re.findall(r'time \{\s*sec:\s*(\d+)', text)]

first_event = None
node_log = os.path.join(out, 'node.log')
if os.path.isfile(node_log):
    with open(node_log, encoding='utf-8', errors='ignore') as handle:
        for line in handle:
            for tag in ('STALLED', 'TIMEOUT', 'NAVIGATION FAILED', 'ARRIVED', 'SUCCEEDED'):
                if tag in line:
                    match = re.search(r'#(\d+)', line)
                    first_event = {'tag': tag, 'line_frame': int(match.group(1)) if match else None}
                    break
            if first_event:
                break

with open(os.path.join(out, 'events.csv'), 'w', newline='', encoding='utf-8') as handle:
    writer = csv.writer(handle)
    writer.writerow(['event', 'sim_time_s', 'detail'])
    for value in contact_times[:200]:
        writer.writerow(['CONTACT', value, ''])
    if first_event:
        writer.writerow([first_event['tag'], '', 'line_frame=%s' % first_event['line_frame']])

success = bool(dist is not None and dist <= 0.5 and (stopped is not False))
import os as _os
leak = _os.path.isfile(_os.path.join(out, 'leak.flag'))
summary = {'world': world, 'method': method, 'pair': pair, 'seed': seed,
           'goal_tolerance_m': 0.40, 'order_index': _os.environ.get('T24_ORDER'),
           'env_leak': leak,
           'duration_s': dur, 'wall_s': wall,
           'final_dist_truth': None if dist is None else round(dist, 3),
           'success_truth': success, 'stopped': stopped, 'sim_duration_s': sim_duration,
           'rtf': rtf, 'contacts': contacts, 'collision_proxy': collision_proxy,
           'collision_proxy_rows': collision_rows, 'min_range_min': min_range_min,
           'first_event': first_event, 'recorder_rows': len(rows)}
json.dump(summary, open(out + '/summary.json', 'w'), ensure_ascii=False, indent=2)
print(json.dumps(summary, ensure_ascii=False))
EOF
echo "== node log tail =="
tail -5 "$OUT/node.log" 2>/dev/null || true
echo "== DONE $W $METHOD P$PAIR S$SEED =="
