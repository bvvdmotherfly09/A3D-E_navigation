#!/usr/bin/env bash
# 选一段 rosbag 回放：点云 + TFSH/FOV + 机器人位置（rviz2，可 3D 拖拽）
#
#   ./scripts/view_bag.sh                 # 菜单选包，默认 3D（左键拖拽旋转）
#   ./scripts/view_bag.sh 2               # 直接选列表里的第 2 号
#   ./scripts/view_bag.sh 20261209_162605 # 直接按名字/片段匹配
#   ./scripts/view_bag.sh --2d            # 俯视（TopDownOrtho）
#   ./scripts/view_bag.sh --rate 0.5      # 半速
#   ./scripts/view_bag.sh --stop          # 停掉正在看的那个
#   ./scripts/view_bag.sh --list          # 只列 bag（不启动）
#
# 环境变量：A3D_BAGS_DIR 换 bag 目录（默认 ~/work_space_A3DE/bags）
#
# 真正的回放逻辑在 experiments/2026-11-30_outdoor/analysis/view_bag.sh：
# 它自己探测固定帧（V2 map / V3 enu|odom）和点云话题（/a3d/local_map 或 /a3d/ssmap），
# 再起 robot_marker.py 把「机器人 + FOV 环带 + TFSH 直方条 + 轨迹」发到 /a3d/robot_view。
# 这里只是「选包 + 换包」的外壳。
set -u

# readlink -f：本脚本同时在 ~/work_space_A3DE/view_bag.sh 做了软链接，
# 用 $0 的 dirname 会解析到链接所在目录（= 上一级），ROOT 就错了。
HERE="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
INNER="$ROOT/experiments/2026-11-30_outdoor/analysis/view_bag.sh"
BAGS_DIR="${A3D_BAGS_DIR:-$HOME/work_space_A3DE/bags}"

MODE=3d
RATE=""
PICK=""
DO_LIST=0
DO_STOP=0

while [ $# -gt 0 ]; do
  case "$1" in
    --2d)        MODE=2d ;;
    --3d)        MODE=3d ;;
    --rate)      RATE="$2"; shift ;;
    --rate=*)    RATE="${1#*=}" ;;
    --bags-dir)  BAGS_DIR="$2"; shift ;;
    --bags-dir=*) BAGS_DIR="${1#*=}" ;;
    --list|-l)   DO_LIST=1 ;;
    --stop)      DO_STOP=1 ;;
    -h|--help)   sed -n '2,18p' "$0"; exit 0 ;;
    -*)          echo "未知选项: $1（-h 看用法）" >&2; exit 2 ;;
    *)           PICK="$1" ;;
  esac
  shift
done

if [ ! -x "$INNER" ]; then
  echo "✘ 找不到回放脚本: $INNER" >&2; exit 2
fi

if [ "$DO_STOP" = 1 ]; then
  exec "$INNER" --stop
fi

# ---- 列出可用 bag：序号 | 名字 | 时长 | 大小 | 版本 | 帧提示 --------------
# 帧提示只做参考（有没有 GNSS fix），真正的帧由内层脚本探测后打印在第一行。
TABLE="$(python3 - "$BAGS_DIR" <<'PY'
import os, sys, yaml
root = sys.argv[1]
rows = []
for name in sorted(os.listdir(root)):
    d = os.path.join(root, name)
    meta = os.path.join(d, 'bag', 'metadata.yaml')
    if not os.path.isfile(meta):
        continue
    try:
        info = yaml.safe_load(open(meta))['rosbag2_bagfile_information']
    except Exception:
        continue
    dur = info.get('duration', {}).get('nanoseconds', 0) / 1e9
    size = sum(os.path.getsize(os.path.join(d, 'bag', f))
               for f in os.listdir(os.path.join(d, 'bag'))
               if f.endswith('.db3')) / 1e6
    counts = {t['topic_metadata']['name']: t['message_count']
              for t in info.get('topics_with_message_count', [])}
    v3 = '/a3d/local_map' in counts
    gnss = counts.get('/gnss/fix', 0) > 0
    kind = 'V3' if v3 else 'V2'
    # 帧提示：V2 是 map；V3 有 GNSS 时 enu，没有就是 odom（内层脚本还会再探测一次）
    hint = ('enu' if gnss else 'odom') if v3 else 'map'
    rows.append((os.path.getmtime(meta), name, dur, size, kind, hint))
for i, (_, name, dur, size, kind, hint) in enumerate(
        sorted(rows, reverse=True), 1):
    print(f"{i}|{name}|{dur:.0f}s|{size:.0f}MB|{kind}|{hint}")
PY
)"

if [ -z "$TABLE" ]; then
  echo "✘ $BAGS_DIR 下没有 rosbag2 目录（要 <bag>/bag/metadata.yaml）" >&2; exit 2
fi

if [ "$DO_LIST" = 1 ]; then
  printf '%s\n' "$TABLE"; exit 0
fi

print_table() {
  echo "  序号  名字                          时长    大小     版本  帧"
  echo "  ----  ----------------------------  ------  -------  ----  ------------"
  printf '%s\n' "$TABLE" | while IFS='|' read -r idx name dur size kind hint; do
    printf '  %-4s  %-28s  %-6s  %-7s  %-4s  %s\n' "$idx" "$name" "$dur" "$size" "$kind" "$hint"
  done
}

# ---- 选包 ---------------------------------------------------------------
# resolve <序号|名字片段> → stdout 打印唯一匹配的 bag 目录；失败返回 1 并打印原因
resolve() {
  local sel="$1" m n
  if [ -d "$sel" ]; then echo "$sel"; return 0; fi
  m="$(printf '%s\n' "$TABLE" | awk -F'|' -v p="$sel" '$1==p{print $2}')"
  if [ -z "$m" ]; then
    m="$(printf '%s\n' "$TABLE" | awk -F'|' -v p="$sel" 'index($2,p){print $2}')"
  fi
  n="$(printf '%s\n' "$m" | grep -c . || true)"
  case "$n" in
    1) echo "$BAGS_DIR/$m" ; return 0 ;;
    0) echo "✘ 没有匹配 '$sel' 的 bag" >&2 ; return 1 ;;
    *) echo "✘ '$sel' 匹配到多个 bag：" >&2
       printf '%s\n' "$m" | sed 's/^/    /' >&2 ; return 1 ;;
  esac
}

if [ -n "$PICK" ]; then
  BAG="$(resolve "$PICK")" || { print_table >&2; exit 2; }
else
  if [ ! -t 0 ]; then
    echo "✘ 非交互模式要直接给序号或名字：$0 <序号|名字>" >&2
    print_table >&2; exit 2
  fi
  echo "可回放的 bag（$BAGS_DIR）："
  print_table
  echo
  printf '选哪个回放？（序号/名字，q 退出）[1]: '
  read -r ans
  case "${ans:-1}" in
    q|Q|quit|exit) echo "退出"; exit 0 ;;
  esac
  BAG="$(resolve "${ans:-1}")" || exit 2
fi

if [ ! -f "$BAG/bag/metadata.yaml" ]; then
  echo "✘ $BAG 不是 rosbag2 目录" >&2; exit 2
fi

# ---- 换包：先收掉正在跑的那个（两个 /clock 会让 rviz 一直重置）----------
if pgrep -f 'ros2 bag pla[y]' >/dev/null 2>&1; then
  echo "（先在跑另一段回放，先停掉它）"
  "$INNER" --stop >/dev/null 2>&1
  sleep 1
fi

: "${DISPLAY:=:0}"; export DISPLAY
: "${QT_QPA_PLATFORM:=xcb}"; export QT_QPA_PLATFORM

echo "回放: $(basename "$BAG")   视角: $([ "$MODE" = 3d ] && echo '3D（左键拖拽旋转，滚轮缩放）' || echo '俯视 TopDownOrtho')${RATE:+   rate=$RATE}"
echo

ARGS=("$BAG")
[ "$MODE" = 3d ] && ARGS+=(--3d) || ARGS+=(--2d)
[ -n "$RATE" ] && ARGS+=(--rate "$RATE")

exec "$INNER" "${ARGS[@]}"
