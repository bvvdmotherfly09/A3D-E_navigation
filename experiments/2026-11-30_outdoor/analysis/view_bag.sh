#!/usr/bin/env bash
# 回放 bag + 打开 rviz2 看 local-map + TFSH + 机器人位置（两者自动配对，Ctrl-C 一起停）
#
#   ./view_bag.sh ~/work_space_A3DE/bags/a3d_20261209_162605/bag
#   ./view_bag.sh <bag目录> --rate 0.5          # 半速，方便看
#   ./view_bag.sh <bag目录> --no-rviz           # 只回放，自己开 rviz
#   ./view_bag.sh <bag目录> --3d               # 3D 视角（左键拖拽旋转）
#   ./view_bag.sh <bag目录> --cfg my.rviz
#
#   --frame enu | map | odom   固定帧（默认自动探测：读 /a3d/status 的 odom_frame）
#   --cloud /a3d/local_map     点云话题（默认自动：有 local_map 就用它，否则 ssmap）
#   --r-min 0.6 --r-max 6.0    FOV/TFSH 半径（跟 a3d_params.yaml 的 r_min/r_max 一致）
#   --force                    已经有回放在跑时也强行再开一个（会双 /clock，rviz 会乱）
#   --stop                     停掉正在看的回放（切换 bag 前先跑这条）
#
# 注意：不要在同一个终端里把 `ros2 bag play` 和 `rviz2` 两条命令直接贴在一起 ——
# bag play 会占住前台，等它结束才轮到 rviz2，那时已经没数据源了（2026-11-30 踩过）。
set -u

HERE="$(cd "$(dirname "$0")" && pwd)"
CFG="$HERE/localmap.rviz"
RATE=1.0
VIEW3D=0
NO_RVIZ=0
FORCE=0
STOP=0
BAG=""
FRAME=""          # 空 = 自动探测
CLOUD=""          # 空 = 自动探测
R_MIN=0.6         # a3d_params.yaml: r_min=0.6, r_max=6.0, n_sectors=24
R_MAX=6.0

while [ $# -gt 0 ]; do
  case "$1" in
    --rate)    RATE="$2"; shift ;;
    --cfg)     CFG="$2"; shift ;;
    --frame)   FRAME="$2"; shift ;;     # 固定帧（V2=map，V3=enu/odom）
    --cloud)   CLOUD="$2"; shift ;;     # /a3d/local_map（V3）或 /a3d/ssmap
    --r-min)   R_MIN="$2"; shift ;;
    --r-max)   R_MAX="$2"; shift ;;
    --no-rviz) NO_RVIZ=1 ;;
    --force)   FORCE=1 ;;               # 允许同时开第二个回放（会双 /clock，慎用）
    --stop)    STOP=1 ;;                # 停掉正在看的回放（bag play + rviz + 标记）
    --3d|--3D) VIEW3D=1 ;;
    --2d|--2D) VIEW3D=0 ;;              # 显式俯视（默认就是 2D，方便脚本传参）
    -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
    *)         BAG="$1" ;;
  esac
  shift
done

[ "$VIEW3D" = 1 ] && CFG="$HERE/localmap3d.rviz"

# --stop：换包看的时候用，一条命令收掉上一次的 bag play / rviz / 标记节点
if [ "$STOP" = 1 ]; then
  found=0
  for pat in 'ros2 bag pla[y]' 'robot_marker[.]py' 'rviz2 -[d] '; do
    for pid in $(pgrep -f "$pat"); do
      kill "$pid" 2>/dev/null && { echo "已停止 $pid  ($(tr '\0' ' ' < "/proc/$pid/cmdline" 2>/dev/null | cut -c1-90))"; found=1; }
    done
  done
  [ "$found" = 0 ] && echo "没有正在跑的回放"
  exit 0
fi

if [ -z "$BAG" ]; then
  echo "用法: $0 <bag目录或 bag_0.db3> [--rate R] [--3d] [--cfg FILE] [--no-rviz] [--frame F] [--cloud T]" >&2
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

# ---- 自动探测：固定帧 + 点云话题 -------------------------------------------
# V2 bag: Fixed Frame = `map`，点云 `/a3d/ssmap`，/a3d/status 里 x/y/yaw 就在 map 系。
# V3 bag: Fixed Frame = `enu`（有 GNSS 时的 localmap/map 帧，也可能是 `odom`），
#         点云有 `/a3d/local_map`（a3d_e 自己发的，2 Hz）和 `/a3d/ssmap`（pc_telemetry
#         转发给 PC 的同一份，点数略多）。`/a3d/status` 里新增 `odom_frame` 字段。
# 帧取错的表现：rviz 里点云和标记全空 + 一堆 "No transform from [X] to frame [Y]"。
if [ -z "$FRAME" ] || [ -z "$CLOUD" ]; then
  DET="$(python3 - "$BAG" <<'PY' 2>/dev/null
import json, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag = sys.argv[1]
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'),
       rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
cloud = '/a3d/local_map' if '/a3d/local_map' in types else '/a3d/ssmap'
frame = ''
n = 0
while r.has_next() and not frame and n < 2000:
    tp, data, t = r.read_next(); n += 1
    if tp == '/a3d/status':
        try:
            d = json.loads(deserialize_message(data, get_message(types[tp])).data)
            frame = d.get('odom_frame') or ''
        except Exception:
            pass
    elif tp == cloud and not frame:
        m = deserialize_message(data, get_message(types[tp]))
        frame = m.header.frame_id or ''
if not frame:
    # 兜底：静态 TF 里的父帧 / 老版本 bag
    r.seek(0)
    while r.has_next():
        tp, data, t = r.read_next()
        if tp in ('/tf_static', '/tf'):
            m = deserialize_message(data, get_message(types[tp]))
            if m.transforms:
                frame = m.transforms[0].header.frame_id
                break
print(f"{frame or 'map'} {cloud}")
PY
)"
  case "$DET" in
    *' '*) [ -z "$FRAME" ] && FRAME="${DET%% *}"
           [ -z "$CLOUD" ] && CLOUD="${DET##* }" ;;
    *)     : ;;
  esac
fi
[ -z "$FRAME" ] && FRAME=map
[ -z "$CLOUD" ] && CLOUD=/a3d/ssmap
echo "固定帧=$FRAME   点云=$CLOUD   FOV=${R_MIN}–${R_MAX} m"

# rviz 配置是按 V2（map 帧 / /a3d/ssmap）写的，这里替换成探测到的值再喂给 rviz，
# 配置模板本身不改 —— 同一份 cfg 能同时服务 V2 和 V3 的包。
CFG_OUT="$(mktemp -t view_bag_XXXXXX).rviz"
sed -e "s|^    Fixed Frame: .*|    Fixed Frame: $FRAME|" \
    -e "s|Value: /a3d/ssmap$|Value: $CLOUD|" \
    "$CFG" > "$CFG_OUT"
if ! grep -q "Fixed Frame: $FRAME" "$CFG_OUT"; then
  echo "✘ 生成 rviz 配置失败（$CFG 里没找到 'Fixed Frame:'）" >&2; exit 2
fi

# 重复发布者检查：a3d_node / lower_bridge 在跑的话，/a3d/ssmap 会同时有实时和回放两个源
if pgrep -f "a3d_nav/lib/a3d_nav/a3d_no[d]e" >/dev/null 2>&1; then
  echo "⚠ 检测到 a3d_node 还在跑 —— 回放会叠加到实时 /a3d/ssmap 上。"
  echo "  建议先 ./run_a3de.sh --stop"
fi

# 同一时刻只能有一个回放：两个 ros2 bag play 会各发一份 /clock，
# rviz 就会不停报 "Detected jump back in time. Resetting RViz."（2026-12-09 踩过，
# 连着开两个回放窗口后第一个 rviz 直接被时间跳变冲掉）。
OTHER_PLAY="$(pgrep -f 'ros2 bag pla[y]' | head -1)"
if [ -n "${OTHER_PLAY:-}" ] && [ "${FORCE:-0}" != 1 ]; then
  echo "✘ 已经有回放在跑（pid $OTHER_PLAY）：两个 /clock 会让 rviz 不停重置。" >&2
  echo "  先停掉它，或者 FORCE=1 $0 ... 强行再开一个（只在确定要对比时用）。" >&2
  echo "  正在跑的命令：$(tr '\0' ' ' < "/proc/$OTHER_PLAY/cmdline" 2>/dev/null)" >&2
  exit 3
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

# 机器人 + FOV + TFSH 标记。a3d_node 的 /a3d/markers 是 base_link 系，
# 回放时没有 enu->odom（V2 是 map->odom）TF 会整个看不见，所以这里单独起一个节点，
# 直接按 /a3d/status 里 x/y/yaw 在**固定帧**下发（不需要任何 TF 链）。
MARKER_PID=""
if [ -r "$HERE/robot_marker.py" ]; then
  python3 "$HERE/robot_marker.py" --frame "$FRAME" \
          --r-min "$R_MIN" --r-max "$R_MAX" >/tmp/robot_marker.log 2>&1 &
  MARKER_PID=$!
  echo "✔ 机器人/FOV/TFSH 标记已启动 → /a3d/robot_view（frame=$FRAME, pid $MARKER_PID）"
else
  echo "⚠ 找不到 robot_marker.py，跳过机器人标记"
fi
cleanup_all() {
  [ -n "${MARKER_PID:-}" ] && kill "$MARKER_PID" 2>/dev/null
  rm -f "$CFG_OUT" 2>/dev/null
  cleanup
}
trap cleanup_all EXIT INT TERM
if [ $NO_RVIZ -eq 1 ]; then
  echo "（--no-rviz）回放中，Ctrl-C 结束。可另开终端：rviz2 -d $CFG_OUT"
  wait "$PLAYER"
  exit 0
fi

if [ ! -r "$CFG_OUT" ]; then
  echo "✘ 找不到 rviz 配置: $CFG_OUT" >&2; exit 2
fi
echo "打开 rviz2（Ctrl-C 一起停）"
# 注意顺序：-d 必须在 --ros-args 之前，否则 rclcpp 会把 "-d <cfg>" 当成 ROS 参数
# 直接抛 UnknownROSArgsError 崩掉（2026-11-30 踩过）。
QT_QPA_PLATFORM="${QT_QPA_PLATFORM:-xcb}" \
  rviz2 -d "$CFG_OUT" --ros-args -p use_sim_time:=true
