#!/usr/bin/env bash
# One instrumented run:  runs/perf/run_profile.sh <scenario> <wall_s> [--with-clouds] [lio_cfg]
#   scenario: field | course
set -u
SCEN=${1:?scenario}
RUN=${2:-120}
CLOUDS=${3:-}
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${HERE}/../.." && pwd)"
OUT=${PERF_OUT:-/tmp/perf}/${SCEN}
LIOCFG=${4:-${OUT}/lio_prof.yaml}
rm -rf "${OUT}"; mkdir -p "${OUT}/ros_log"

export HOME="${ROOT}/.run_home_0"
export ROS_DOMAIN_ID=10
export GZ_PARTITION=a3de_0
export ROS_LOG_DIR="${OUT}/ros_log"
export RCUTILS_LOGGING_BUFFERED_STREAM=0
export MPLCONFIGDIR="${HOME}/.mplconfig"

set +u
source /opt/ros/lyrical/setup.bash
source "${ROOT}/install/setup.bash"
set -u

"${ROOT}/runs/kill_stack.sh" >/dev/null 2>&1
sleep 1

BASE=${SCEN%%_*}
case "${BASE}" in
  field)  WORLD=obst_field.sdf;  GOAL_X=14; GOAL_Y=0  ;;
  course) WORLD=a3d_course.sdf;  GOAL_X=22; GOAL_Y=0  ;;
  *) echo "unknown scenario"; exit 2 ;;
esac

# profile config = the shipped one + per-frame LIO timers, nothing else
sed 's/runtime_pos_log_enable: false/runtime_pos_log_enable: true/' \
  "${ROOT}/src/fast_lio/config/lio_sim.yaml" > "${LIOCFG}"

python3 "${HERE}/proc_sampler.py" "${OUT}/proc.csv" & SPID=$!
python3 "${HERE}/topic_probe.py" "${OUT}/topics.csv" ${CLOUDS} & TPID=$!

setsid ros2 launch a3d_nav a3d_e_demo.launch.py \
  world:=${WORLD} goal_x:=${GOAL_X} goal_y:=${GOAL_Y} spawn_z:=auto \
  v_max:=0.28 headless:=true rviz:=false \
  drive_mode:=angle control_mode:=direct \
  startup_spin:=false startup_spin_deg:=0.0 \
  lio_config:=${LIOCFG} \
  log_csv:="${OUT}/run.csv" escape_csv:="${OUT}/escape.csv" \
  dump_every:=250 dump_max:=0 \
  escape_selector:=sa sa_seed:=7 phase_stop_deg:=30.0 \
  > "${OUT}/console.log" 2>&1 &
LPID=$!

echo "=== ${SCEN}: launch pgid=${LPID}, running ${RUN}s"
sleep $((RUN-6))
python3 "${HERE}/snapshot.py" "${OUT}/mem_snapshot.csv" >> "${OUT}/console.log" 2>&1
sleep 6

PGID=$(ps -o pgid= -p "${LPID}" 2>/dev/null | tr -d ' ')
if [ -z "${PGID}" ]; then PGID=${LPID}; fi
kill -INT -- "-${PGID}" 2>/dev/null
sleep 6
kill -TERM -- "-${PGID}" 2>/dev/null
sleep 3
kill -KILL -- "-${PGID}" 2>/dev/null
kill -KILL "${SPID}" "${TPID}" 2>/dev/null
wait "${LPID}" 2>/dev/null
pkill -KILL -f "[g]z-sim-main" 2>/dev/null
sleep 2
echo "=== done: $(ls -la "${OUT}" | wc -l) files"
