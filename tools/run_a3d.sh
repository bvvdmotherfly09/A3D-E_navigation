#!/usr/bin/env bash
# A3D 整套启动：雷达 → TF → 里程计 → GNSS → 底盘桥 → A3D → 推送 PC
#
#   ./run_a3d.sh                     # 全流程，PC 默认 10.42.0.149
#   ./run_a3d.sh --pc 10.42.0.2      # 指定 PC 地址
#   ./run_a3d.sh --no-pc             # 不推 PC（本地调试）
#   ./run_a3d.sh --no-chassis        # 不接底盘（只验证 A3D 算路）
#   ./run_a3d.sh --no-gnss           # GNSS 串口没插时跳过
#
# Ctrl-C 一次全停。日志在 ~/.a3d_run/
set +u
cd "$(dirname "$0")"

PC=10.42.0.149 ; PUSH=1 ; CHASSIS=1 ; GNSS=1
while [ $# -gt 0 ]; do
  case "$1" in
    --pc) PC="$2"; shift ;;
    --no-pc) PUSH=0 ;;
    --no-chassis) CHASSIS=0 ;;
    --no-gnss) GNSS=0 ;;
    -h|--help) sed -n '2,10p' "$0"; exit 0 ;;
  esac; shift
done

source /home/cat/work_space_A3DE/env_ros.sh
L=/home/cat/work_space_A3DE/.a3d_run
mkdir -p "$L"
PIDS=()
say(){ printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok(){  printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad(){ printf '   \033[31m✘\033[0m %s\n' "$*"; }
warn(){ printf '   \033[33m!\033[0m %s\n' "$*"; }
st(){ ( "$@" > "$L/$2.log" 2>&1 & ); }   # st <name> <log> <cmd...>
st() { local n=$1; shift; ( nohup "$@" > "$L/$n.log" 2>&1 & ); echo "   $n → $L/$n.log"; }
waittemp(){ local t=$(( $(cat /sys/class/thermal/thermal_zone0/temp)/1000 )); echo "   SoC=${t}°C"; }
trap 'echo; echo "停止全部…"; for p in $(jobs -p); do kill $p 2>/dev/null; done;
  for n in a3d_node a3d_odom gnss_fix lower_bridge livox_ros_drive static_transfor; do pkill -x $n 2>/dev/null; done
  for p in $(pgrep -x python3); do c=$(tr "\0" " " < /proc/$p/cmdline 2>/dev/null); case "$c" in *ros2\ launch*) kill -9 $p 2>/dev/null;; esac; done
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
  for i in $(seq 1 20); do grep -q "navigation may start" "$L/lower.log" 2>/dev/null && break; sleep 1; done
  grep -q "navigation may start" "$L/lower.log" && ok "底盘桥就绪（启动旋转完成）" || warn "底盘桥未见就绪（看 $L/lower.log）"
else echo; echo "== 5. 底盘桥（跳过）=="; fi

say "6. A3D 导航"
st a3d ros2 run a3d_nav a3d_node --ros-args -p cloud_topic:=/livox/lidar -p odom_topic:=/odom -p startup_spin:=false
for i in $(seq 1 25); do grep -q "A3D ready" "$L/a3d.log" 2>/dev/null && break; sleep 1; done
grep -q "A3D ready" "$L/a3d.log" && ok "A3D 已就绪" || bad "A3D 未就绪（看 $L/a3d.log）"
waittemp

if [ $PUSH -eq 1 ]; then
  say "7. 状态推 PC"
  st webui python3 /home/cat/work_space_A3DE/web_ui.py --push-to "http://$PC:8099/push"
  sleep 4; grep -q "本机在到 PC" "$L/webui.log" && ok "$(grep '本机在到 PC' $L/webui.log | tail -1)" || warn "web_ui 异常"
  say "8. 点云/面板推 PC"
  st bridge ros2 run a3d_bringup livox_bridge_tx.py --host "$PC" --port 9099 --rate-div 1
  sleep 6; grep -q "已连接 PC" "$L/bridge.log" && ok "已连 PC $PC:9099" || bad "连不上 PC（PC 端工具没起？热点没开？）"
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
wait
