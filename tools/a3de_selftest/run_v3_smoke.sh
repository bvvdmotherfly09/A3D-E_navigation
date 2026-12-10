#!/usr/bin/env bash
# 离线冒烟：用真实 bag（/livox/lidar + /livox/imu）喂 V3 的 SourceV15，
# 验证 localmap_v15 能在真实数据上出位姿、出 2.5D 图、出状态。
#
#   localmap_frame=odom（不需要 GNSS）：这条腿等价于 V1.5，用来证明
#   "无 LIO 也能跑"。ENU 那条腿要真 GNSS，只能上车验。
#
#   ./run_v3_smoke.sh [bag_dir]
set +u
SELF="$(cd "$(dirname "$0")" && pwd)"
# 默认用**最新**的那段 bag。以前这里写死了一个具体包名 —— 包被清掉以后
# 脚本照样"跑完"，只是探针全是 0（ros2 bag play 在 play.log 里报 path not
# exists，而脚本根本没看它）。假绿比红更坑，所以这里显式检查。
if [ $# -ge 1 ]; then
  BAG="$1"
else
  BAG="$(ls -d "$HOME"/work_space_A3DE/bags/*/ 2>/dev/null | sort | tail -1)"
  BAG="${BAG%/}"
fi
if [ ! -d "$BAG/bag" ]; then
  echo "✘ 找不到 bag：'$BAG'（要 <bag>/bag/metadata.yaml）" >&2
  echo "  可用：$(ls -d "$HOME"/work_space_A3DE/bags/*/ 2>/dev/null | xargs -n1 basename | tr '\n' ' ')" >&2
  echo "  用法：./run_v3_smoke.sh [bag_dir]" >&2
  exit 3
fi
ETC=/tmp/a3de_v3_smoke; rm -rf $ETC; mkdir -p $ETC

source /home/cat/work_space_A3DE/env_a3de.sh >/dev/null 2>&1
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$ETC/roslog ROS_HOME=$ETC/roshome
mkdir -p $ROS_LOG_DIR $ROS_HOME

SHARE="$(ros2 pkg prefix a3d_nav)/share/a3d_nav"
IO="$(ros2 pkg prefix a3d_board_io)/share/a3d_board_io/config"
echo "a3d_nav=$SHARE"

PR=""
# `ros2 run` 只是个壳：kill 它带不走真正的节点（本仓库踩过这个坑），
# 所以按安装路径 pkill，方括号用来防止匹配到本脚本自己。
cleanup() {
  for p in $A3 $OD $TF $PR; do kill $p 2>/dev/null; done
  sleep 1
  pkill -f "a3d_nav/lib/a3d_nav/a3d_e_nod[e]" 2>/dev/null
  pkill -f "a3d_nav/lib/a3d_nav/a3d_odo[m]" 2>/dev/null
  pkill -f "static_transform_publishe[r]" 2>/dev/null
  for p in $A3 $OD $TF $PR; do kill -9 $p 2>/dev/null; done
}
trap cleanup EXIT INT TERM

ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.195 --roll 0 --pitch 0.0872665 --yaw 0 \
  --frame-id base_link --child-frame-id livox_frame > $ETC/tf.log 2>&1 &
TF=$!
ros2 run a3d_nav a3d_odom --ros-args \
  -p use_wheel:=false -p odom_topic:=/a3d/body_odom \
  -p publish_tf:=true > $ETC/odom.log 2>&1 &
OD=$!
sleep 2

ros2 run a3d_nav a3d_e_node --ros-args \
  --params-file "$SHARE/config/a3d_params.yaml" \
  --params-file "$SHARE/config/a3d_e_params.yaml" \
  --params-file "$IO/a3d_robot_overlay.yaml" \
  -p source:=localmap_v15 -p localmap_frame:=odom -p map_frame:=odom \
  -p goal_x:=40.0 -p goal_y:=0.0 \
  -p scan_enabled:=false -p escape_enabled:=true \
  -p log_csv:=$ETC/run.csv -p escape_csv:=$ETC/escape.csv \
  > $ETC/a3d.log 2>&1 &
A3=$!
sleep 5

# 探针必须先起：回放只有 4.3 s，跑完再订阅就什么都收不到
python3 "$SELF/probe_v3_smoke.py" 24 > $ETC/probe.txt 2>&1 &
PR=$!

sleep 2
echo "== 回放 $BAG =="
timeout 90 ros2 bag play "$BAG/bag" --topics /livox/lidar /livox/imu \
  --rate 1.0 > $ETC/play.log 2>&1
sleep 3
wait $PR
echo "== 探针结果 =="
cat $ETC/probe.txt

echo "== a3d.log 关键行 =="
grep -E "A3D ready|A3D-E enabled|SourceV15|Traceback|rror" $ETC/a3d.log | head -10
echo "== 日志在 $ETC =="
