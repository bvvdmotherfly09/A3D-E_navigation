#!/usr/bin/env bash
# Print a preflight report for a new Ubuntu / ARM board.
set -u

echo "================ environment ================"
echo "arch      : $(uname -m)"
if command -v lsb_release >/dev/null 2>&1; then
  echo "os        : $(lsb_release -ds)"
else
  grep -E '^(PRETTY_NAME|VERSION_ID)=' /etc/os-release 2>/dev/null
fi
echo "kernel    : $(uname -r)"
echo "cores     : $(nproc)"
free -h | head -2

if [[ -z "${ROS_DISTRO:-}" ]]; then
  for candidate in lyrical jazzy humble; do
    if [[ -f "/opt/ros/${candidate}/setup.bash" ]]; then
      ROS_DISTRO="${candidate}"
      break
    fi
  done
fi
if [[ -z "${ROS_DISTRO:-}" || ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "ROS       : NOT FOUND (source /opt/ros/<distro>/setup.bash)"
  exit 1
fi
# ROS setup scripts are not `set -u` safe
set +u
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u
echo "ROS       : ${ROS_DISTRO}"

echo "================ packages ==================="
missing=0
for pkg in ros_gz_sim ros_gz_bridge xacro robot_state_publisher rclpy \
           sensor_msgs nav_msgs tf2_ros ament_cmake_python; do
  if ros2 pkg prefix "${pkg}" >/dev/null 2>&1; then
    echo "OK        : ${pkg}"
  else
    echo "MISSING   : ${pkg}"
    missing=1
  fi
done

echo "================ gazebo ====================="
if command -v gz >/dev/null 2>&1; then
  gz sim --version 2>&1 | head -2
else
  echo "gz        : NOT FOUND"
  missing=1
fi

echo "================ python ====================="
python3 - <<'PY'
import sys
print('python    :', sys.version.split()[0])
for mod in ('numpy', 'matplotlib', 'rclpy'):
    try:
        m = __import__(mod)
        print(f'{mod:<9} : {getattr(m, "__version__", "ok")}')
    except Exception as exc:  # noqa: BLE001
        print(f'{mod:<9} : MISSING ({exc})')
PY

echo "============================================="
if ((missing)); then
  echo "Some dependencies are missing; see docs/ARM_DEPLOY.md." >&2
  exit 1
fi
echo "Environment looks ready. Run ./build.sh"
