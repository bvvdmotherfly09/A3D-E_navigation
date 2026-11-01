#!/usr/bin/env bash
# Portable build entry point for Ubuntu x86_64 and arm64 (RK3588, Jetson, ...).
#
#   ./build.sh                       # all packages, Release, up to 4 jobs
#   JOBS=2 ./build.sh                # memory-constrained board
#   ./build.sh --packages-select a3d_nav
#   BUILD_TYPE=Debug ./build.sh      # override the CMake build type
#   SYMLINK_INSTALL=0 ./build.sh     # relocatable install tree (for packing)
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${ROOT_DIR}"

# ---------------------------------------------------------------- ROS distro
if [[ -z "${ROS_DISTRO:-}" ]]; then
  for candidate in lyrical jazzy humble; do
    if [[ -f "/opt/ros/${candidate}/setup.bash" ]]; then
      ROS_DISTRO="${candidate}"
      break
    fi
  done
fi
if [[ -z "${ROS_DISTRO:-}" || ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "ERROR: no ROS 2 installation found under /opt/ros." >&2
  echo "       source a ROS 2 environment or set ROS_DISTRO." >&2
  exit 1
fi
# ROS setup scripts are not `set -u` safe
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

# ---------------------------------------------------------------- preflight
ARCH="$(uname -m)"
case "${ARCH}" in
  aarch64|arm64|x86_64|amd64) ;;
  *) echo "WARNING: untested architecture '${ARCH}'." >&2 ;;
esac

required=(ros_gz_sim ros_gz_bridge xacro robot_state_publisher rclpy sensor_msgs)
missing=()
for pkg in "${required[@]}"; do
  if ! ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
    missing+=("${pkg}")
  fi
done
if ((${#missing[@]})); then
  echo "ERROR: missing ROS packages: ${missing[*]}" >&2
  echo "Install the simulation dependencies first, e.g.:" >&2
  echo "  sudo apt install ros-${ROS_DISTRO}-ros-gz ros-${ROS_DISTRO}-xacro \\" >&2
  echo "                   ros-${ROS_DISTRO}-robot-state-publisher" >&2
  exit 1
fi

# ---------------------------------------------------------------- job count
NPROC="$(nproc)"
if [[ -z "${JOBS:-}" ]]; then
  JOBS="${NPROC}"
  if ((JOBS > 4)); then
    JOBS=4          # Gazebo/ROS headers are the memory peak; 4 is safe on 4 GB
  fi
fi
echo "ROS ${ROS_DISTRO} | ${ARCH} | ${NPROC} cores | ${JOBS} build jobs"

# ---------------------------------------------------------------- colcon
export COLCON_DEFAULTS_FILE="${ROOT_DIR}/colcon_defaults.yaml"

# Symlinked installs are convenient while developing, but point back to the
# source tree.  Use SYMLINK_INSTALL=0 for a relocatable install tree.
COLCON_ARGS=(--parallel-workers "${JOBS}" --event-handlers console_cohesion+)
if [[ "${SYMLINK_INSTALL:-1}" == "1" ]]; then
  COLCON_ARGS+=(--symlink-install)
fi
if [[ -n "${BUILD_TYPE:-}" ]]; then
  COLCON_ARGS+=(--cmake-args "-DCMAKE_BUILD_TYPE=${BUILD_TYPE}")
fi

colcon build "${COLCON_ARGS[@]}" "$@"

echo
echo "Build finished. Source the workspace with:"
echo "  source ${ROOT_DIR}/install/setup.bash"
