#!/usr/bin/env bash
# Steering-gain calibration: sim only (no A3D node) + the lower emulator.
#   ./runs/calib.sh [world]        default world: a3d_course.sdf
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORLD=${1:-a3d_course.sdf}
OUT="${ROOT}/runs/calib"
mkdir -p "${OUT}" "${ROOT}/.run_home"

export HOME="${ROOT}/.run_home"
export ROS_LOG_DIR="${OUT}/ros_log"
mkdir -p "${ROS_LOG_DIR}"

set +u
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
# shellcheck disable=SC1091
source "${ROOT}/install/setup.bash"
set -u

pkill -f "gz-sim-main" >/dev/null 2>&1
sleep 1

ros2 launch ugv_gazebo sim.launch.py headless:=true world:="${WORLD}" spawn_z:=auto \
  > "${OUT}/sim.log" 2>&1 &
LP=$!

echo "waiting for the simulator..."
sleep 26
EP=0
if [[ "${EMULATOR:-1}" == "1" ]]; then
  ros2 run a3d_nav lower_emulator > "${OUT}/emulator.log" 2>&1 &
  EP=$!
  sleep 4
fi

MODES=${MODES:-cmd_vel,lower20,lower5}
NAME=${OUT_NAME:-result}
python3 "${ROOT}/runs/calib_steer.py" --modes "${MODES}" \
  > "${OUT}/${NAME}.md" 2> "${OUT}/calib.err"
RC=$?

[[ "${EP}" != "0" ]] && { kill -INT "${EP}" 2>/dev/null; sleep 1; kill -9 "${EP}" 2>/dev/null; }
kill -INT -- "-${LP}" 2>/dev/null; sleep 3
pkill -f "gz-sim-main" >/dev/null 2>&1; sleep 2; pkill -9 -f "gz-sim-main" >/dev/null 2>&1

echo "rc=${RC}"
cat "${OUT}/${NAME}.md"
[ -s "${OUT}/calib.err" ] && { echo '--- stderr:'; tail -5 "${OUT}/calib.err"; }
