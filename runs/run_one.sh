#!/usr/bin/env bash
# One ablation run: minimal-change launch of the existing nodes.
#
#   ./runs/run_one.sh <map> <arm> <wall_s> [tag] [seed] [spawn_z] [goal_x] [goal_y]
#     map : valley | concave | slalom | trap
#     arm : a3d (baseline, a3d_demo.launch.py) | a3de (a3d_e_demo.launch.py)
#     tag : output-dir suffix ("" -> runs/<map>/<arm>, else runs/<map>/<arm>_<tag>)
#
# Evaluation-side settings, identical for both arms:
#   pose + map from FAST-LIO (/lio/odometry, /lio/local_map)
#   startup_spin=false     startup_spin_deg=0     (no 360 deg seed spin)
#   drive_mode=angle       control_mode=direct    (V,<l>,<r> 30 Hz)
#   debug_dir=<out>/debug  dump_every=250         (mid-run snapshots)
set -uo pipefail

MAP=${1:?map}
ARM=${2:?arm}
WALL=${3:-600}
TAG=${4:-}
SEED=${5:-7}
SPAWN_OVERRIDE=${6:-}
GOAL_X_OVERRIDE=${7:-}
GOAL_Y_OVERRIDE=${8:-}

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT_BASE="${OUT_BASE:-${ROOT}/runs}"
if [[ -n "${TAG}" ]]; then
  OUT="${OUT_BASE}/${MAP}/${ARM}_${TAG}"
else
  OUT="${OUT_BASE}/${MAP}/${ARM}"
fi
mkdir -p "${OUT}" "${ROOT}/.run_home"

# spawn_z=auto lets sim.launch.py read the world's heightmap and release the
# model 0.20 m above the ideal contact height (see sim.launch.py).  An explicit
# 6th argument still overrides it.
case "${MAP}" in
  valley)  WORLD=a3d_valley.sdf   GOAL=32 ;;
  concave) WORLD=a3d_concave.sdf  GOAL=26 ;;
  slalom)  WORLD=a3d_slalom.sdf   GOAL=28 ;;
  trap)    WORLD=a3d_trap.sdf     GOAL=22 ;;
  obst_*)  WORLD="${MAP}.sdf"     GOAL=12 ;;
  *)       WORLD="${MAP}.sdf"     GOAL=12 ;;
esac
SPAWN=auto
GOAL_Y=0
[[ -n "${GOAL_X_OVERRIDE}" ]] && GOAL="${GOAL_X_OVERRIDE}"
[[ -n "${GOAL_Y_OVERRIDE}" ]] && GOAL_Y="${GOAL_Y_OVERRIDE}"
[[ -n "${SPAWN_OVERRIDE}" ]] && SPAWN="${SPAWN_OVERRIDE}"

case "${ARM}" in
  a3d)  LAUNCH=a3d_demo.launch.py   ;;
  a3de) LAUNCH=a3d_e_demo.launch.py ;;
  *) echo "unknown arm ${ARM}" >&2; exit 2 ;;
esac

# Two ablation workers run in parallel: isolate them with INSTANCE
# (0/1 -> different HOME, ROS_DOMAIN_ID and Gazebo partition).
INSTANCE="${INSTANCE:-0}"
export HOME="${ROOT}/.run_home_${INSTANCE}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-$((10 + INSTANCE))}"
export GZ_PARTITION="${GZ_PARTITION:-a3de_${INSTANCE}}"
export ROS_LOG_DIR="${OUT}/ros_log"
export MPLCONFIGDIR="${HOME}/.mplconfig"
mkdir -p "${ROS_LOG_DIR}"

# ROS setup scripts are not `set -u` safe.
set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
# shellcheck disable=SC1091
source "${ROOT}/install/setup.bash"
set -u
export RCUTILS_LOGGING_BUFFERED_STREAM=0

# Kill leftovers from an interrupted run on THIS domain/partition (other
# workers use different ROS_DOMAIN_ID / GZ_PARTITION and are left alone), then
# a stale instance of this world.
"${ROOT}/runs/kill_stack.sh" >/dev/null 2>&1
pkill -f "gz sim.*${WORLD}" >/dev/null 2>&1
rm -rf "${OUT:?}/run.csv" "${OUT:?}/escape.csv" "${OUT:?}/debug" "${OUT:?}/figs" "${OUT:?}/ros_log" "${OUT:?}/truth.csv"
mkdir -p "${ROS_LOG_DIR}"

ARGS=(
  "world:=${WORLD}" "goal_x:=${GOAL}" "goal_y:=${GOAL_Y}" "spawn_z:=${SPAWN}" "v_max:=0.28"
  "headless:=true" "rviz:=false"
  "drive_mode:=angle" "control_mode:=direct"
  "startup_spin:=false" "startup_spin_deg:=0.0"
  "pose_predict:=${POSE_PREDICT:-true}" "pose_update_hz:=${POSE_UPDATE_HZ:-0.0}"
  "control_rate_hz:=${CONTROL_HZ:-16.0}"
  "scan_enabled:=${SCAN_ENABLED:-false}" "scan_rate:=${SCAN_RATE:-0.6}"
  "scan_timeout:=${SCAN_TIMEOUT:-45.0}"
  "predict_v_scale:=${PREDICT_V_SCALE:-1.0}"
  "predict_w_scale:=${PREDICT_W_SCALE:-1.0}"
  "sim_speed_scale:=${SIM_SPEED_SCALE:-1.0}"
  "sim_yaw_scale:=${SIM_YAW_SCALE:-1.0}"
  "sim_cmd_delay:=${SIM_CMD_DELAY:-0.0}"
  "sim_v_deadband:=${SIM_V_DEADBAND:-0.0}"
  "sim_w_deadband:=${SIM_W_DEADBAND:-0.0}"
  "log_csv:=${OUT}/run.csv"
  "enu_log_csv:=${OUT}/enu.csv"
  "debug_dir:=${OUT}/debug" "dump_every:=${DUMP_EVERY:-250}" "dump_max:=40"
  "lio_reset_enable:=${LIO_RESET_ENABLE:-true}"
)
if [[ -n "${SURFACE_DUMP_DIR:-}" ]]; then
  ARGS+=("surface_dump_dir:=${SURFACE_DUMP_DIR}"
         "surface_dump_every:=${SURFACE_DUMP_EVERY:-50}"
         "surface_dump_max:=${SURFACE_DUMP_MAX:-30}")
fi
if [[ "${ARM}" == a3de ]]; then
  ARGS+=("escape_selector:=sa" "escape_csv:=${OUT}/escape.csv"
         "sa_seed:=${SEED}" "phase_stop_deg:=${PHASE_STOP:-20.0}"
         "force_side:=${FORCE_SIDE:-0}"
         "force_vp_x:=${FORCE_VP_X:-0.0}" "force_vp_y:=${FORCE_VP_Y:-0.0}")
  if [[ -n "${FORCE_VP:-}" ]]; then
    ARGS+=("force_vp:=${FORCE_VP}")
  fi
fi

echo "=== ${MAP}/${ARM}${TAG:+_$TAG}  world=${WORLD} goal=${GOAL} spawn_z=${SPAWN} seed=${SEED} wall<=${WALL}s"
echo "=== started $(date -Is)"
START=$(date +%s)

# Own process group so a single kill takes down launch + gz + nodes.
setsid ros2 launch a3d_nav "${LAUNCH}" "${ARGS[@]}" \
  > "${OUT}/console.log" 2>&1 &
LPID=$!

TRUTH_LOG="${TRUTH_LOG:-}"
TPID=""
if [[ -n "${TRUTH_LOG}" ]]; then
  rm -f "${TRUTH_LOG}"
  python3 "${ROOT}/runs/truth_log.py" "${TRUTH_LOG}" \
    > "${OUT}/truth_log.log" 2>&1 &
  TPID=$!
fi

# Orchestration-only watchdog (not part of the protocol, recorded in meta.txt):
#   * stop once the algorithm declares a terminal state (ARRIVED / FAILED /
#     escape mode ABORT) -- the nodes keep logging long after that;
#   * stop if the robot travelled < 0.3 m in 180 s (dead from the start).
STOP_REASON="wall_timeout"
while kill -0 "${LPID}" 2>/dev/null; do
  sleep 5
  NOW=$(date +%s)
  ELAPSED=$(( NOW - START ))
  if (( ELAPSED >= WALL )); then
    STOP_REASON="wall_timeout"
    break
  fi
  if (( ELAPSED >= 180 )) && [[ -f "${OUT}/run.csv" ]]; then
    MOVED=$(python3 "${ROOT}/runs/moved.py" "${OUT}/run.csv" 2>/dev/null || echo 0)
    if python3 -c "import sys; sys.exit(0 if float('${MOVED:-0}') < 0.3 else 1)"; then
      STOP_REASON="no_motion_${ELAPSED}s"
      break
    fi
  fi
  if (( ELAPSED >= 20 )) && [[ -f "${OUT}/run.csv" ]]; then
    TERM=$(python3 "${ROOT}/runs/laststate.py" "${OUT}" 2>/dev/null || echo "|")
    ST=${TERM%%|*}
    MD=${TERM##*|}
    if [[ "${ST}" == "ARRIVED" || "${ST}" == "FAILED" || "${MD}" == "ABORT" ]]; then
      STOP_REASON="terminal_${ST:-${MD}}"
      break
    fi
  fi
done

if kill -0 "${LPID}" 2>/dev/null; then
  kill -INT -- "-${LPID}" 2>/dev/null
  for _ in $(seq 1 25); do
    kill -0 "${LPID}" 2>/dev/null || break
    sleep 1
  done
  kill -9 -- "-${LPID}" 2>/dev/null
fi
wait "${LPID}" 2>/dev/null
RC=$?
if [[ -n "${TPID}" ]]; then
  kill -INT "${TPID}" 2>/dev/null
  sleep 1
  kill -9 "${TPID}" 2>/dev/null
fi

END=$(date +%s)
# Only this run's own processes: the process group was killed above, and a
# blanket pkill would take the parallel worker's Gazebo down with it.
pkill -f "gz sim.*${WORLD}" >/dev/null 2>&1
sleep 3

{
  echo "map=${MAP}"
  echo "arm=${ARM}"
  echo "tag=${TAG}"
  echo "seed=${SEED}"
  echo "world=${WORLD}"
  echo "goal_x=${GOAL}"
  echo "goal_y=${GOAL_Y}"
  echo "spawn_z=${SPAWN}"
  echo "wall_timeout_s=${WALL}"
  echo "stop_reason=${STOP_REASON}"
  echo "launch_rc=${RC}"
  echo "wall_start=$(date -Is -d @${START})"
  echo "wall_end=$(date -Is -d @${END})"
  echo "wall_elapsed_s=$((END - START))"
  echo "path_so_far_m=$(python3 "${ROOT}/runs/moved.py" "${OUT}/run.csv" 2>/dev/null || echo 0)"
  echo "csv_rows=$(( $(wc -l < "${OUT}/run.csv" 2>/dev/null || echo 0) ))"
  echo "snapshots=$(( $(ls "${OUT}/debug"/snapshot_*.pkl 2>/dev/null | wc -l) ))"
  if [[ -n "${TRUTH_LOG}" && -f "${TRUTH_LOG}" ]]; then
    echo "truth_rows=$(( $(wc -l < "${TRUTH_LOG}") ))"
  fi
  if [[ -f "${OUT}/escape.csv" ]]; then
    echo "escape_rows=$(wc -l < "${OUT}/escape.csv")"
  else
    echo "escape_rows=0"
  fi
} > "${OUT}/meta.txt"

echo "=== finished rc=${RC} stop=${STOP_REASON} elapsed=$((END - START))s rows=$(grep -c . "${OUT}/run.csv" 2>/dev/null || echo 0)"
