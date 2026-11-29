#!/usr/bin/env bash
# A3D 整套启动：雷达 → TF → 里程计 → GNSS → 底盘桥 → A3D → 推送 PC
#
#   ./run_a3d.sh                     # 全流程，PC 默认 10.42.0.149
#   ./run_a3d.sh --pc 10.42.0.2      # 指定 PC 地址
#   ./run_a3d.sh --no-pc             # 不推 PC（本地调试）
#   ./run_a3d.sh --no-chassis        # 不接底盘（只验证 A3D 算路）
#   ./run_a3d.sh --no-gnss           # GNSS 串口没插时跳过
#
#   ./run_a3d.sh --params <yaml>    # 指定 A3D 参数文件（默认用安装包里的 a3d_params.yaml）
#
# Ctrl-C 一次全停。日志在 <本目录>/.a3d_run/
# 路径全部相对本脚本，换用户/换板子不用改（以前写死 /home/cat/work_space_A3DE）。
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

PC=10.42.0.149 ; PUSH=1 ; CHASSIS=1 ; GNSS=1 ; STOP=0 ; PARAMS=""
while [ $# -gt 0 ]; do
  case "$1" in
    --pc) PC="$2"; shift ;;
    --params) PARAMS="$2"; shift ;;
    --no-pc) PUSH=0 ;;
    --no-chassis) CHASSIS=0 ;;
    --no-gnss) GNSS=0 ;;
    --stop) STOP=1 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
  esac; shift
done

if [ "${STOP:-0}" = "1" ]; then
  for n in a3d_node a3d_odom gnss_fix lower_bridge livox_ros_drive static_transfor; do pkill -x $n 2>/dev/null; done
  for p in $(pgrep -x python3); do [ -r "/proc/$p/cmdline" ] || continue;
    c=$(tr "\0" " " < "/proc/$p/cmdline" 2>/dev/null || true);
    case "$c" in *ros2\ launch*) kill -9 $p 2>/dev/null;; esac; done
  sleep 2; echo "已停止全部 A3D 进程"; exit 0
fi

# ---- 校验 --pc：去掉粘贴带进来的 ~ / 引号 / 空格，并校验 IPv4 ----
PC="$(printf '%s' "$PC" | tr -d '~`\r\n\t ')"
PC="${PC%\~}"
if [ $PUSH -eq 1 ]; then
  if ! printf '%s' "$PC" | grep -Eq '^([0-9]{1,3}\.){3}[0-9]{1,3}$'; then
    printf '\033[31m✘ --pc 参数不是合法 IPv4: [%s]\033[0m\n' "$PC" >&2
    printf '   正确示例: ./run_a3d.sh --pc 10.42.0.149  （不要带 ~ 或引号）\n' >&2
    exit 2
  fi
fi

# env_ros.sh：优先用工作区根目录那份（板子上就是 ~/work_space_A3DE）
for cand in "$HERE/env_ros.sh" "$HERE/../env_ros.sh" "$HOME/work_space_A3DE/env_ros.sh"; do
  [ -r "$cand" ] && { ENV_ROS="$cand"; break; }
done
if [ -z "${ENV_ROS:-}" ]; then
  printf '\033[31m✘ 找不到 env_ros.sh（本目录、上级目录、~/work_space_A3DE 都没有）\033[0m\n' >&2
  exit 2
fi
source "$ENV_ROS"
L="$HERE/.a3d_run"
mkdir -p "$L"
PIDS=()
say(){ printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok(){  printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad(){ printf '   \033[31m✘\033[0m %s\n' "$*"; }
warn(){ printf '   \033[33m!\033[0m %s\n' "$*"; }
st(){ ( "$@" > "$L/$2.log" 2>&1 & ); }   # st <name> <log> <cmd...>
# 子进程与脚本同属一个进程组：Ctrl-C 会一起收到 SIGINT；关终端也会一起退出
st() { local n=$1; shift; "$@" > "$L/$n.log" 2>&1 & LAST_PID=$!; PIDS+=($LAST_PID);
       echo "   $n (pid $LAST_PID) → $L/$n.log"; }
waittemp(){ local t=$(( $(cat /sys/class/thermal/thermal_zone0/temp)/1000 )); echo "   SoC=${t}°C"; }
trap 'echo; echo "停止全部…"; for p in "${PIDS[@]}"; do kill $p 2>/dev/null; done;
  for n in a3d_node a3d_odom gnss_fix lower_bridge livox_ros_drive static_transfor; do pkill -x $n 2>/dev/null; done
  for p in $(pgrep -x python3); do [ -r "/proc/$p/cmdline" ] || continue;
    c=$(tr "\0" " " < "/proc/$p/cmdline" 2>/dev/null || true);
    case "$c" in *ros2\ launch*) kill -9 $p 2>/dev/null;; esac; done
  echo "已停止"; exit 0' INT TERM

say "0. 硬件与温度"
waittemp
ip -4 addr show eth0 2>/dev/null | grep -q "192.168.1.5" && ok "eth0=192.168.1.5" || warn "eth0 非 192.168.1.5（雷达可能连不上）"
timeout 4 ping -c2 -W1 192.168.1.176 >/dev/null 2>&1 && ok "雷达 192.168.1.176 可达" || bad "雷达不可达"
[ -e /dev/ttyACM0 ] && ok "下位机 /dev/ttyACM0" || warn "下位机串口不存在（--no-chassis 可跳过）"
[ -e /dev/ttyUSB0 ] && ok "GNSS /dev/ttyUSB0" || warn "GNSS 串口不存在（--no-gnss 可跳过）"

say "1. 雷达驱动"
st livox ros2 launch livox_ros_driver2 msg_MID360s_launch.py
for i in $(seq 1 25); do grep -q "PointCloud2 format" "$L/livox.log" 2>/dev/null && break; sleep 1; done
grep -q "PointCloud2 format" "$L/livox.log" && ok "/livox/lidar = PointCloud2" || bad "雷达未就绪（看 $L/livox.log）"
waittemp

say "2. 静态 TF base_link→livox_frame"
st tf ros2 run tf2_ros static_transform_publisher --frame-id base_link --child-frame-id livox_frame --z 0.15
sleep 2; ok "已发布"

say "3. 里程计（GNSS+IMU，GNSS 失效退回 IMU+履带）"
st odom ros2 run a3d_nav a3d_odom
sleep 3; ok "/odom 已启动"

if [ $GNSS -eq 1 ]; then
  say "4. GNSS 输入"
  st gnss ros2 run a3d_nav gnss_fix --ros-args -p port:=/dev/ttyUSB0
  sleep 3; ok "/gnss/fix + /gnss/status"
else echo; echo "== 4. GNSS（跳过）=="; fi

if [ $CHASSIS -eq 1 ]; then
  say "5. 底盘桥（/cmd_vel → STM32）"
  st lower ros2 run a3d_nav lower_bridge --ros-args -p transport:=serial -p port:=/dev/ttyACM0 -p baud:=115200
  for i in $(seq 1 40); do grep -q "navigation may start" "$L/lower.log" 2>/dev/null && break; sleep 1; done
  grep -q "navigation may start" "$L/lower.log" && ok "底盘桥就绪（启动旋转完成）" || warn "底盘桥未见就绪（看 $L/lower.log）"
else echo; echo "== 5. 底盘桥（跳过）=="; fi

say "6. A3D 导航"
# 参数文件：默认用安装包里的 a3d_params.yaml（键名 /**，含 20/12/10、0.92、
# distance 窗口、failure_* 与 require_goal）。--params 可覆盖。
if [ -z "${PARAMS:-}" ]; then
  PKG_SHARE="$(ros2 pkg prefix a3d_nav 2>/dev/null)/share/a3d_nav"
  [ -r "$PKG_SHARE/config/a3d_params.yaml" ] && PARAMS="$PKG_SHARE/config/a3d_params.yaml"
fi
[ -n "${PARAMS:-}" ] && [ -r "$PARAMS" ] && ok "参数文件 $PARAMS" || warn "没找到参数文件，用代码默认值"
# 启动自转：只有真的接了底盘（bridge 会转）才让 A3D 等 /a3d/startup_spin_done，
# 否则会白等 startup_spin_timeout。--no-chassis 时直接起步。
SPIN=true ; [ $CHASSIS -eq 0 ] && SPIN=false
PARAMS_ARGS=()
[ -n "${PARAMS:-}" ] && PARAMS_ARGS=(--params-file "$PARAMS")
st a3d ros2 run a3d_nav a3d_node --ros-args "${PARAMS_ARGS[@]}" \
    -p cloud_topic:=/livox/lidar -p odom_topic:=/odom -p startup_spin:=$SPIN
for i in $(seq 1 25); do grep -q "A3D ready" "$L/a3d.log" 2>/dev/null && break; sleep 1; done
if grep -q "A3D ready" "$L/a3d.log"; then
  ok "A3D 已就绪"
  grep -oE "stability=[^ ]+ flat>=[^ ]+ require_goal=[^ ]+" "$L/a3d.log" | tail -1 | sed 's/^/      /'
  warn "没收到 /goal_pose 前状态是 WAIT_GOAL（车不动），PC 上点「前往目标」才起步"
else
  bad "A3D 未就绪（看 $L/a3d.log）"
fi
waittemp

if [ $PUSH -eq 1 ]; then
  say "7a. PC 连通性预检"
if [ $PUSH -eq 1 ]; then
  echo "   本机到 PC 的路由：$(ip route get "$PC" 2>/dev/null | head -1)"
  for port in 8099 9099; do
    python3 - "$PC" "$port" <<'PYEOF'
import socket,sys,errno
host,port=sys.argv[1],int(sys.argv[2])
s=socket.socket(); s.settimeout(4)
try:
    s.connect((host,port)); print(f"   ✔ {host}:{port} 可连接")
except OSError as e:
    name=errno.errorcode.get(e.errno,'?')
    hint={errno.ECONNREFUSED:'对端没在监听（PC 程序没起/端口不对）',
          errno.ETIMEDOUT:'超时（网段不同 或 Windows 防火墙拦截）',
          errno.EHOSTUNREACH:'主机不可达',errno.ENETUNREACH:'网络不可达'}.get(e.errno,'')
    print(f"   ✘ {host}:{port} [{name}] {e}  {hint}")
finally: s.close()
PYEOF
  done
fi

say "7. 状态推 PC"
  # 注意：--no-gnss --no-chassis 必须有！否则会和 gnss_fix / lower_bridge 抢串口
  for cand in "$HERE/web_ui.py" "$HERE/tools/web_ui.py"; do
    [ -r "$cand" ] && { WEBUI="$cand"; break; }
  done
  st webui python3 "${WEBUI:-$HERE/web_ui.py}" --no-gnss --no-chassis \
      --push-to "http://$PC:8099/push"
  sleep 4; grep -q "本机在到 PC" "$L/webui.log" && ok "$(grep '本机在到 PC' $L/webui.log | tail -1)" || warn "web_ui 异常"
  say "8. 点云/面板推 PC"
  st bridge ros2 run a3d_bringup livox_bridge_tx.py --host "$PC" --port 9099 \
      --mode auto --rate-div 1
  for i in $(seq 1 25); do
    grep -q "已连接 PC" "$L/bridge.log" 2>/dev/null && break
    sleep 1
  done
  if grep -q "已连接 PC" "$L/bridge.log" 2>/dev/null; then
    ok "已连 PC $PC:9099"
    # 光「连上」不算好：还要真的有点云在发（否则 PC 页面是空的）
    for i in $(seq 1 30); do
      grep -qE "已发 [1-9][0-9]* 帧" "$L/bridge.log" 2>/dev/null && break
      sleep 1
    done
    if grep -qE "已发 [1-9][0-9]* 帧" "$L/bridge.log" 2>/dev/null; then
      ok "点云已在推：$(grep -E '已发 [1-9][0-9]* 帧' "$L/bridge.log" | tail -1 | sed 's/.*\] //')"
    else
      bad "连上了但 0 帧 —— 是数据源问题，不是网络问题："
      grep -E "数据源|还没收到任何帧|解析失败" "$L/bridge.log" 2>/dev/null | tail -3 | sed 's/^/       /'
      warn "检查：① 雷达话题有没有数据 ② 是否忘了 source env_ros.sh（ROS_LOCALHOST_ONLY）"
    fi
  else
    bad "桥接未连上（网络问题），诊断如下："
    grep -E "失败|本机出口|超时|拒绝" "$L/bridge.log" 2>/dev/null | tail -3 | sed 's/^/       /'
    warn "检查：ip route get $PC；PC 上防火墙是否放行 9099"
  fi
else echo; echo "== 7/8. 推 PC（跳过）=="; fi

cat <<TIP

────────────────────────────────────────────────
已启动。看运行状态（别用 topic hz，会加热）：
  tail -f $L/a3d.log        # state=NAVIGATE 正常；STALLED 且 best=-1 长期不变=无路
  tail -f $L/lower.log      # 底盘指令与回复
  cat /sys/class/thermal/thermal_zone0/temp   # 温度，>80000 请停下散热

PC 端：python a3d_pc_win.py  → 浏览器 http://127.0.0.1:8099/
Ctrl-C 一次全停
────────────────────────────────────────────────
TIP
# 等所有子进程；Ctrl-C 会中断并触发 trap 全部停止
wait
