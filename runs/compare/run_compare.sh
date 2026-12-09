#!/usr/bin/env bash
# One unified comparison run: same A3D/A3D-E, source selected by arg.
#
#   ./runs/compare/run_compare.sh <v15|v2> <world> <wall_s> [tag] [seed] [spawn_z] [goal_x] [goal_y]
#
# Common conditions: GNSS 1 m (URDF), goal_tolerance 1 m, v_max 0.28,
# control 16 Hz, scan off, goal_router off, LIO reset off, truth only logged.
set -uo pipefail

SRC=${1:?source v15|v2}
MAP=${2:?world}
WALL=${3:-900}
TAG=${4:-}
SEED=${5:-7}
SPAWN_OVERRIDE=${6:-}
GOAL_X_OVERRIDE=${7:-}
GOAL_Y_OVERRIDE=${8:-}

case "${SRC}" in
  v15|localmap_v15) SOURCE=localmap_v15 ;;
  v2|fastlio_m2)    SOURCE=fastlio_m2 ;;
  *) echo "unknown source ${SRC}" >&2; exit 2 ;;
esac

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT_BASE="${OUT_BASE:-${ROOT}/runs/compare}"
NAME="${SRC}${TAG:+_${TAG}}"
OUT="${OUT_BASE}/${MAP}/${NAME}"
mkdir -p "${OUT}" "${ROOT}/.run_home_compare"

case "${MAP}" in
  concave)        WORLD=a3d_concave.sdf   GOAL=26.0 ;;
  obst_field)     WORLD=obst_field.sdf    GOAL=14.0 ;;
  obst_slalom3)   WORLD=obst_slalom3.sdf  GOAL=16.0 ;;
  a3d_course)     WORLD=a3d_course.sdf    GOAL=22.0 ;;
  trap)           WORLD=a3d_trap.sdf      GOAL=22.0 ;;
  *)              WORLD="${MAP}.sdf"      GOAL=12.0 ;;
esac
SPAWN=auto
GOAL_Y=0.0
[[ -n "${GOAL_X_OVERRIDE}" ]] && GOAL="${GOAL_X_OVERRIDE}"
[[ -n "${GOAL_Y_OVERRIDE}" ]] && GOAL_Y="${GOAL_Y_OVERRIDE}"
[[ -n "${SPAWN_OVERRIDE}" ]] && SPAWN="${SPAWN_OVERRIDE}"

export HOME="${ROOT}/.run_home_compare"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-22}"
export GZ_PARTITION="${GZ_PARTITION:-compare_2}"
export ROS_LOG_DIR="${OUT}/ros_log"
export MPLCONFIGDIR="${HOME}/.mplconfig"
mkdir -p "${ROS_LOG_DIR}"

set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
# shellcheck disable=SC1091
source "${ROOT}/install/setup.bash"
set -u
export RCUTILS_LOGGING_BUFFERED_STREAM=0

"${ROOT}/runs/kill_stack.sh" >/dev/null 2>&1
pkill -f "gz sim.*${WORLD}" >/dev/null 2>&1
rm -rf "${OUT:?}/run.csv" "${OUT:?}/escape.csv" "${OUT:?}/enu.csv" \
       "${OUT:?}/truth.csv" "${OUT:?}/debug" "${OUT:?}/ros_log"
mkdir -p "${ROS_LOG_DIR}"

ARGS=(
  "source:=${SOURCE}"
  "world:=${WORLD}" "goal_x:=${GOAL}" "goal_y:=${GOAL_Y}"
  "spawn_z:=${SPAWN}" "v_max:=0.28"
  "headless:=true" "rviz:=false"
  "log_csv:=${OUT}/run.csv"
  "enu_log_csv:=${OUT}/enu.csv"
  "escape_csv:=${OUT}/escape.csv"
  "debug_dir:=${OUT}/debug"
  "sa_seed:=${SEED}" "phase_stop_deg:=30.0"
)
if [[ "${SOURCE}" == "localmap_v15" ]]; then
  ARGS+=("icp_mode:=${ICP_MODE:-none}")
  ARGS+=("yaw_source:=${YAW_SOURCE:-imu}")
  ARGS+=("localmap_frame:=${LOCALMAP_FRAME:-odom}")
fi
if [[ -n "${SURFACE_DUMP_DIR:-}" ]]; then
  ARGS+=("surface_dump_dir:=${SURFACE_DUMP_DIR}")
fi

echo "=== ${SOURCE}/${MAP}${TAG:+_$TAG} world=${WORLD} goal=(${GOAL},${GOAL_Y}) seed=${SEED} wall<=${WALL}s icp=${ICP_MODE:-none} yaw=${YAW_SOURCE:-imu} frame=${LOCALMAP_FRAME:-odom}"
echo "=== started $(date -Is)"
START=$(date +%s)

setsid ros2 launch a3d_nav a3d_compare.launch.py "${ARGS[@]}" \
  > "${OUT}/console.log" 2>&1 &
LPID=$!

TRUTH_LOG="${TRUTH_LOG:-${OUT}/truth.csv}"
python3 "${ROOT}/runs/truth_log.py" "${TRUTH_LOG}" \
  > "${OUT}/truth_log.log" 2>&1 &
TPID=$!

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
pkill -f "gz sim.*${WORLD}" >/dev/null 2>&1
sleep 3

{
  echo "source=${SOURCE}"
  echo "map=${MAP}"
  echo "tag=${TAG}"
  echo "seed=${SEED}"
  echo "icp_mode=${ICP_MODE:-none}"
  echo "yaw_source=${YAW_SOURCE:-imu}"
  echo "localmap_frame=${LOCALMAP_FRAME:-odom}"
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
  echo "truth_rows=$(( $(wc -l < "${TRUTH_LOG}" 2>/dev/null || echo 0) ))"
  echo "escape_rows=$(( $(wc -l < "${OUT}/escape.csv" 2>/dev/null || echo 0) ))"
} > "${OUT}/meta.txt"

echo "=== finished rc=${RC} stop=${STOP_REASON} elapsed=$((END - START))s"
