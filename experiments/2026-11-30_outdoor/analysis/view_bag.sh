#!/usr/bin/env bash
# 回放 bag + 打开 rviz2 看 local-map（两者自动配对，Ctrl-C 一起停）
#
#   ./view_bag.sh ~/work_space_A3DE/bags/a3d_20261130_144004/bag
#   ./view_bag.sh <bag目录> --rate 0.5          # 半速，方便看
#   ./view_bag.sh <bag目录> --no-rviz           # 只回放，自己开 rviz
#   ./view_bag.sh <bag目录> --3d               # 3D 视角（左键拖拽旋转）
#   ./view_bag.sh <bag目录> --cfg my.rviz
#
# 注意：不要在同一个终端里把 `ros2 bag play` 和 `rviz2` 两条命令直接贴在一起 ——
# bag play 会占住前台，等它结束才轮到 rviz2，那时已经没数据源了（2026-11-30 踩过）。
set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
CFG="$HERE/localmap.rviz"
RATE=1.0
VIEW3D=0
NO_RVIZ=0
BAG=""

while [ $# -gt 0 ]; do
  case "$1" in
    --rate)    RATE="$2"; shift ;;
    --cfg)     CFG="$2"; shift ;;
    --no-rviz) NO_RVIZ=1 ;;
    --3d|--3D) VIEW3D=1 ;;
    -h|--help) sed -n '2,13p' "$0"; exit 0 ;;
    *)         BAG="$1" ;;
  esac
  shift
done

[ "$VIEW3D" = 1 ] && CFG="$HERE/localmap3d.rviz"

if [ -z "$BAG" ]; then
  echo "用法: $0 <bag目录或 bag_0.db3> [--rate R] [--3d] [--cfg FILE] [--no-rviz]" >&2
  echo "可用 bag:" >&2
  ls -1d "$HOME"/work_space_A3DE/bags/*/ 2>/dev/null | sed 's/^/  /' >&2
  exit 2
fi
# 允许直接给 .../bag/bag_0.db3
case "$BAG" in
  */bag_0.db3) BAG="$(dirname "$BAG")" ;;
esac
if [ ! -d "$BAG" ]; then
  echo "✘ 目录不存在: $BAG" >&2; exit 2
fi
# 允许给 .../<bag名>（不带 /bag）
if [ ! -f "$BAG/metadata.yaml" ] && [ -f "$BAG/bag/metadata.yaml" ]; then
  BAG="$BAG/bag"
fi
if [ ! -f "$BAG/metadata.yaml" ]; then
  echo "✘ $BAG 下没有 metadata.yaml（不是 rosbag2 目录？）" >&2; exit 2
fi

# ROS 的 setup.bash 里有未定义变量（AMENT_TRACE_SETUP_FILES 等），
# 必须在 set +u 下 source，否则 `set -u` 会直接把它打断（2026-11-30 踩过）。
set +u
ENV="$HOME/work_space_A3DE/env_ros.sh"
if [ -r "$ENV" ]; then
  # shellcheck disable=SC1090
  source "$ENV"
else
  echo "✘ 找不到 $ENV" >&2; exit 2
fi
export ROS_LOCALHOST_ONLY=1
set -u

# 重复发布者检查：a3d_node / lower_bridge 在跑的话，/a3d/ssmap 会同时有实时和回放两个源
if pgrep -f "a3d_nav/lib/a3d_nav/a3d_node" >/dev/null 2>&1; then
  echo "⚠ 检测到 a3d_node 还在跑 —— 回放会叠加到实时 /a3d/ssmap 上。"
  echo "  建议先 ./run_a3d.sh --stop"
fi

echo "回放: $BAG   rate=$RATE"
# --clock：回放的 /tf 带的是录制时的 header 时间戳，不给 /clock 的话 rviz 会把它
# 全部当成"过去的数据"丢掉（日志里成片 TF_OLD_DATA），所有依赖 TF 的显示都会空。
ros2 bag play --loop --rate "$RATE" --clock 100 "$BAG" >/tmp/bagplay.log 2>&1 &
PLAYER=$!
cleanup() {
  kill "$PLAYER" 2>/dev/null
  wait "$PLAYER" 2>/dev/null
  echo "已停止回放"
}
trap cleanup EXIT INT TERM

# 等第一帧 /a3d/ssmap 出来再开 rviz，省得开出来是空的
# 给回放一点时间把第一批 /a3d/ssmap 发出来（2 Hz，2 s 足够）。
# 这里不做 `ros2 topic echo --once` 探测：每次都新起一个节点，发现延迟经常超时，
# 反而会误判成"没数据"。
sleep 2
if ! kill -0 "$PLAYER" 2>/dev/null; then
  echo "✘ 回放进程已经退出，看 /tmp/bagplay.log：" >&2
  tail -5 /tmp/bagplay.log >&2
  exit 2
fi

# 机器人 + FOV 标记（map 系）。a3d_node 的 /a3d/markers 是 base_link 系，
# 回放时没有 map->odom TF 会整个看不见，所以这里单独起一个节点补上。
MARKER_PID=""
if [ -r "$HERE/robot_marker.py" ]; then
  python3 "$HERE/robot_marker.py" >/tmp/robot_marker.log 2>&1 &
  MARKER_PID=$!
  echo "✔ 机器人/FOV 标记已启动 → /a3d/robot_view（pid $MARKER_PID）"
else
  echo "⚠ 找不到 robot_marker.py，跳过机器人标记"
fi
cleanup_all() {
  [ -n "${MARKER_PID:-}" ] && kill "$MARKER_PID" 2>/dev/null
  cleanup
}

if [ $NO_RVIZ -eq 1 ]; then
  echo "（--no-rviz）回放中，Ctrl-C 结束。可另开终端：rviz2 -d $CFG"
  wait "$PLAYER"
  exit 0
fi

if [ ! -r "$CFG" ]; then
  echo "✘ 找不到 rviz 配置: $CFG" >&2; exit 2
fi
trap cleanup_all EXIT INT TERM
echo "打开 rviz2（Ctrl-C 一起停）"
# 注意顺序：-d 必须在 --ros-args 之前，否则 rclcpp 会把 "-d <cfg>" 当成 ROS 参数
# 直接抛 UnknownROSArgsError 崩掉（2026-11-30 踩过）。
QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}" \
  rviz2 -d "$CFG" --ros-args -p use_sim_time:=true
