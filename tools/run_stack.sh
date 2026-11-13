#!/usr/bin/env bash
# 有序启动整套导航栈（每一步都等就绪，避免 Nav2 起来时 TF 还没好）
#
#   ./run_stack.sh                # 正常启动（底盘真实驱动）
#   ./run_stack.sh --dry-run      # 底盘只打印指令，不动车
#   ./run_stack.sh --no-chassis   # 不启动底盘桥
#
# 全部启动完成后，用另一终端发目标：
#   ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
#     "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 0.0}, orientation: {w: 1.0}}}}"
set +u      # ROS 的 setup.bash 里有未定义变量，不能开 -u
cd "$(dirname "$0")"

DRY=0; CHASSIS=1
for a in "$@"; do
  case "$a" in
    --dry-run) DRY=1 ;;
    --no-chassis) CHASSIS=0 ;;
    -h|--help) sed -n '2,12p' "$0"; exit 0 ;;
  esac
done

source ./env_ros.sh
LOGDIR=/home/cat/work_space_A3DE/.run_stack
mkdir -p "$LOGDIR"
PIDS=()

say()  { printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok()   { printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad()  { printf '   \033[31m✘\033[0m %s\n' "$*"; }

start() {   # start <名字> <命令...>
  local name=$1; shift
  ( "$@" > "$LOGDIR/$name.log" 2>&1 ) &
  PIDS+=($!)
  echo "   $name (pid ${PIDS[-1]}) → $LOGDIR/$name.log"
}

wait_topic() {   # wait_topic <话题> <秒>
  local t=$1 s=${2:-25} i=0
  while [ $i -lt "$s" ]; do
    if timeout 3 ros2 topic echo "$t" --once >/dev/null 2>&1; then return 0; fi
    sleep 1; i=$((i+1))
  done
  return 1
}

trap 'echo; echo "停止所有进程…"; for p in "${PIDS[@]}"; do kill $p 2>/dev/null; done; pkill -f fastlio_mapping 2>/dev/null; exit 0' INT TERM

say "0. 硬件检查"
if ip -4 addr show eth0 | grep -q "192.168.1.5"; then ok "eth0 = 192.168.1.5"; else bad "eth0 没配 192.168.1.5（sudo nmcli connection up \"Wired connection 1\"）"; fi
if timeout 4 ping -c2 -W1 192.168.1.176 >/dev/null 2>&1; then ok "雷达 192.168.1.176 可达"; else bad "雷达不可达"; fi
[ -e /dev/ttyACM0 ] && ok "下位机 /dev/ttyACM0 存在" || bad "下位机串口不存在"

say "1. 雷达驱动"
start livox ros2 launch livox_ros_driver2 msg_MID360s_launch.py
wait_topic /livox/lidar 30 && ok "/livox/lidar 有数据" || bad "/livox/lidar 无数据"

say "2. FAST-LIO（板端 SLAM）"
start fastlio ros2 launch fast_lio mapping.launch.py config_file:=mid360_lite3.yaml rviz:=false
wait_topic /Odometry 30 && ok "/Odometry 有数据" || bad "/Odometry 无数据"

say "3. 点云转扫描 + slam_toolbox（建 2D 图）"
start navbase ros2 launch a3d_bringup nav.launch.py
wait_topic /scan 30 && ok "/scan 有数据" || bad "/scan 无数据"
wait_topic /map 40 && ok "/map 已生成" || bad "/map 没出来"

say "4. 等 map→base_link 的 TF"
for i in $(seq 1 30); do
  if timeout 4 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null | grep -q Translation; then
    ok "TF map→base_link 就绪"; break
  fi
  [ $i -eq 30 ] && bad "TF 30 秒未就绪"
  sleep 1
done

say "5. Nav2（5 个节点）"
start nav2 ros2 launch a3d_bringup nav2_light.launch.py
for i in $(seq 1 40); do
  st=$(timeout 5 ros2 lifecycle get /controller_server 2>/dev/null | head -1)
  case "$st" in
    *active*) ok "Nav2 已 active"; break ;;
  esac
  [ $i -eq 40 ] && bad "Nav2 未激活（看 $LOGDIR/nav2.log）"
  sleep 1
done

say "6. 底盘桥（/cmd_vel → 串口）"
if [ $CHASSIS -eq 1 ]; then
  if [ $DRY -eq 1 ]; then
    start chassis ros2 run a3d_bringup cmd_vel_uart.py --dry-run
    ok "已启动（dry-run：只打印不驱动）"
  else
    start chassis ros2 run a3d_bringup cmd_vel_uart.py
    ok "已启动（真实驱动底盘）"
  fi
else
  echo "   跳过"
fi

cat <<TIP

------------------------------------------------------------
栈已就绪。发一个测试目标（0.8 m 正前方）：

  source ~/work_space_A3DE/env_ros.sh
  ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \\
    "{pose: {header: {frame_id: 'map'}, pose: {position: {x: 0.8, y: 0.0}, orientation: {w: 1.0}}}}"

观察底盘是否动作：
  tail -f $LOGDIR/chassis.log

一键跑探索 + 回原点：
  ros2 run a3d_bringup explore_return.py

停止：Ctrl-C（会杀掉本次启动的所有进程）
------------------------------------------------------------
TIP
wait
