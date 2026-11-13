#!/usr/bin/env bash
# PC 端一键编译：最小 livox 消息包 + FAST-LIO
#   用法： bash pc_setup.sh
# 需要：Ubuntu 22.04 + ROS 2 Humble（已 source /opt/ros/humble/setup.bash 的依赖）
set -e
cd "$(dirname "$0")"

if [ -z "$ROS_DISTRO" ]; then
  echo "请先 source /opt/ros/humble/setup.bash" >&2
  exit 1
fi

echo "== 检查依赖包 =="
miss=0
for p in ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-ros; do
  dpkg -l "$p" >/dev/null 2>&1 || { echo "缺少 $p（sudo apt install $p）"; miss=1; }
done
[ $miss -eq 0 ] || { echo "先补装依赖再跑本脚本" >&2; exit 1; }

echo "== 编译（约 3~5 分钟）=="
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
echo
echo "== 完成 =="
echo "以后每次开终端先执行：  source $(pwd)/install/setup.bash"
