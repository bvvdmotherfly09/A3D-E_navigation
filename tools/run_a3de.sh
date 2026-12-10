#!/usr/bin/env bash
# A3DE 一键上车 —— **V3**（localmap_v15 2.5D + P0 航向 + GNSS ENU，**无 LIO**）
#
#   ./run_a3de.sh                    # 全流程（不推 PC）
#   ./run_a3de.sh --pc 10.42.0.149   # 同时把点云/状态推给 PC
#   ./run_a3de.sh --no-pc            # 显式不推（默认）
#   ./run_a3de.sh --no-chassis       # 不接底盘（只验证 V3 定位 + A3D 算路）
#   ./run_a3de.sh --no-gnss          # GNSS 串口没插（V3 的 ENU 起不来，仅供看日志）
#   ./run_a3de.sh --check            # 只做启动前预检
#   ./run_a3de.sh --stop             # 全停
#
# 链路：雷达 → gnss_fix → a3d_odom（编码器实测轮速 + 陀螺）→ 静态TF
#       base_link→livox_frame → a3d_e_node（source=localmap_v15、frame=enu，
#       节点内 2.5D 局部图 + GNSS ENU）→ pc_telemetry（话题适配 + 安全门控）
#       → lower_bridge（T 轮询取编码器）→ STM32
#       → web_ui(--push-to) / livox_bridge_tx(→PC)
#
# 与 run_a3d.sh（老链路，FAST-LIO 版）**不能同时跑**：抢串口、且两套都会发布
# /a3d/motion_setpoint。老链路已废弃（LIO 放弃），保留只为回退。
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
cd "$HERE"

PC=""; PUSH=0; CHASSIS=1; GNSS=1; CHECK=0; STOP=0
while [ $# -gt 0 ]; do
  case "$1" in
    --pc) PC="$2"; PUSH=1; shift ;;
    --no-pc) PUSH=0 ;;
    --no-chassis) CHASSIS=0 ;;
    --no-gnss) GNSS=0 ;;
    --check) CHECK=1 ;;
    --stop) STOP=1 ;;
    -h|--help) sed -n '2,18p' "$0"; exit 0 ;;
    *) echo "未知参数: $1（--help 看用法）" >&2; exit 2 ;;
  esac; shift
done

# 停止全部：**不能只 pkill -x <节点名>** —— 这些节点是以
# `python3 .../a3d_e_node` 形式启动的，进程名是 python3，-x 匹配不到，
# 而且 `ros2 run` 只是个壳，kill 壳带不走真正的节点（本机实测踩过）。
stop_all() {
  # 先杀看护循环，否则下面杀掉节点后 3 s 又会被拉起来
  if [ -f "$L/watchdogs.pid" ]; then
    while read -r p; do
      [ -n "$p" ] || continue
      if tr '\0' ' ' < "/proc/$p/cmdline" 2>/dev/null | grep -q "a3d_nav\|a3d_board_io"; then
        kill -9 "$p" 2>/dev/null
      fi
    done < "$L/watchdogs.pid"
    rm -f "$L/watchdogs.pid"
  fi
  for n in a3d_e_node a3d_node a3d_odom fastlio_mapping lower_bridge \
           lower_emulator a3d_gnss_fix gnss_fix a3d_pc_telemetry; do
    pkill -x "$n" 2>/dev/null
  done
  # 方括号技巧：让这条 pkill 不会把自己（命令行里含同名字符串）也杀掉
  for pat in "a3d_nav/lib/a3d_nav/a3d_e_nod[e]" \
             "a3d_nav/lib/a3d_nav/a3d_nod[e]" \
             "a3d_nav/lib/a3d_nav/a3d_odo[m]" \
             "a3d_nav/lib/a3d_nav/lower_bridg[e]" \
             "a3d_board_io/lib/a3d_board_io/a3d_pc_telemetr[y]" \
             "a3d_board_io/lib/a3d_board_io/a3d_imu_s[i]" \
             "a3d_board_io/lib/a3d_board_io/a3d_gnss_fi[x]" \
             "livox_ros_driver2/lib/[^ ]*livox_ros_drive[r]" \
             "tf2_ros/static_transform_publishe[r]" \
             "a3d_bringup/livox_bridge_t[x]" \
             "web_ui.p[y]" \
             "a3d_ros_cli.p[y]"; do
    pkill -f "$pat" 2>/dev/null
  done
  # web_ui 必须单独补一轮 SIGKILL：老版本 web_ui（<= 2026-12-10）里的 rclpy
  # 会接管 SIGTERM —— 收到 SIGTERM 只 shutdown ROS 上下文、**进程不退**，
  # 变成占着 8080 的僵尸页面（HTTP 活着、清图/目标全废），下一轮启动的
  # web_ui 抢不到端口直接退出，PC 连的还是这个死页面。
  # 这就是"其他功能都正常、只有清空地图失败"的现场。
  pkill -9 -f "web_ui.p[y]" 2>/dev/null
  # 兜底：还挂在本工作区安装树上的残留节点。
  # 注意排除自己和祖先进程 —— 否则 `pkill -f host_stack/install/` 会把
  # 正在执行本脚本的 shell（命令行里可能带这个路径）一起杀掉。
  local me=$$ ppid=$PPID p
  for p in $(pgrep -f "host_stack/instal[l]/" 2>/dev/null); do
    [ "$p" = "$me" ] && continue
    [ "$p" = "$ppid" ] && continue
    kill "$p" 2>/dev/null
  done
  sleep 2
  local left=0
  for p in $(pgrep -f "host_stack/instal[l]/" 2>/dev/null); do
    [ "$p" = "$me" ] && continue
    [ "$p" = "$ppid" ] && continue
    left=$((left+1))
    kill -9 "$p" 2>/dev/null
  done
  [ "$left" -gt 0 ] && echo "   ! 强制结束了 $left 个残留进程"
}

L="$HERE/.a3d_run"; mkdir -p "$L"

if [ "$STOP" = "1" ]; then
  stop_all
  echo "已停止 A3DE 全部进程"
  exit 0
fi

source "$HERE/env_a3de.sh"

say(){ printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok(){  printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad(){ printf '   \033[31m✘\033[0m %s\n' "$*"; }
warn(){ printf '   \033[33m!\033[0m %s\n' "$*"; }
PIDS=()
st(){ local n=$1; shift; "$@" > "$L/$n.log" 2>&1 & local p=$!; PIDS+=($p);
      echo "   $n (pid $p) → $L/$n.log"; }
# 看护循环：进程退出后 3 s 自动拉起。
# PC 的「清空地图」= pkill a3d_e_node + a3d_odom，靠这里复活（复位功能的前提）。
#
# ⚠ 看护循环自己的命令行里**没有** host_stack/install 路径，所以 --stop 的
# 兜底 pkill 抓不到它 —— 单独杀节点会被 3 s 后重新拉起，多来几次就叠出
# 好几个 a3d_odom 同时发 /a3d/body_odom（实测踩过：三个 odom 抢同一话题，
# 航向读数在三个独立位姿之间跳）。所以把看护 PID 记下来，--stop 先杀循环。
WATCHDOGS="$L/watchdogs.pid"
st_sup(){ local n=$1; shift
  st "$n" bash -c 'while :; do
      "$@" 
      echo "[watchdog $(date +%H:%M:%S)] 进程退出（code $?），3 s 后重启" 
      sleep 3
    done' _ "$@"
  # st 里已经把 PID 追加到 PIDS；这里再单独记一份给跨进程的 --stop 用
  echo "${PIDS[-1]}" >> "$WATCHDOGS"
}
temp(){ echo "   SoC=$(( $(cat /sys/class/thermal/thermal_zone0/temp)/1000 ))°C"; }
trap 'echo; echo "停止全部…"; for p in "${PIDS[@]}"; do kill $p 2>/dev/null; done;
  stop_all; echo 已停止; exit 0' INT TERM

# ---------------------------------------------------------------- 0. 预检
say "0. 预检（V3：无 LIO）"
temp
ip -4 addr show eth0 2>/dev/null | grep -q "192.168.1.5" && ok "eth0=192.168.1.5" || warn "eth0 非 192.168.1.5（雷达可能连不上）"
timeout 4 ping -c2 -W1 192.168.1.176 >/dev/null 2>&1 && ok "雷达 192.168.1.176 可达" || bad "雷达不可达"
[ -e /dev/ttyACM0 ] && ok "下位机 /dev/ttyACM0" || { [ $CHASSIS -eq 1 ] && bad "下位机串口不存在"; }
[ -e /dev/a3de_lower ] || warn "没有 /dev/a3de_lower（udev 规则没装）→ 下面直接用 /dev/ttyACM0"
if [ $GNSS -eq 1 ]; then
  [ -e /dev/ttyUSB0 ] && ok "GNSS /dev/ttyUSB0" || warn "GNSS 串口不存在（V3 的 ENU 需要它，可用 --no-gnss 跳过）"
else
  warn "GNSS 被 --no-gnss 关掉：V3 的 localmap_frame=enu 会一直等 GNSS 窗口，位姿不会出来"
fi
[ -f "$HERE/.estop" ] && warn "停机闩锁存在 → 车不会动（PC 点「启动」或 rm -f .estop）" || ok "无停机闩锁"

# 同名包遮蔽检查：必须解析到本工作区（V3 不再需要 fast_lio）
for pkg in a3d_nav a3d_board_io; do
  p=$(ros2 pkg prefix "$pkg" 2>/dev/null)
  case "$p" in
    "$HERE/host_stack/install/"*) ok "$pkg → $p" ;;
    "") bad "$pkg 找不到（host_stack 没编译？）" ;;
    *)  bad "$pkg 解析到别处：$p（shell 里 source 过 ws_lio/a3de_host？）" ;;
  esac
done
[ "$CHECK" = "1" ] && { echo; echo "预检结束（--check）"; exit 0; }

# ---------------------------------------------------------------- 1. 雷达
say "1. 雷达驱动"
st livox ros2 launch livox_ros_driver2 msg_MID360s_launch.py
for i in $(seq 1 25); do grep -q "PointCloud2 format" "$L/livox.log" 2>/dev/null && break; sleep 1; done
grep -q "PointCloud2 format" "$L/livox.log" && ok "/livox/lidar = PointCloud2" || bad "雷达未就绪（看 $L/livox.log）"

# ---------------------------------------------------------------- 2. GNSS
if [ $GNSS -eq 1 ]; then
  say "2. GNSS（V3 的 ENU 原点与 1 Hz 修正都靠它）"
  st gnss ros2 run a3d_board_io a3d_gnss_fix --ros-args -p port:=/dev/ttyUSB0
  sleep 3; ok "/gnss/fix + /gnss/status（板上固定 1 Hz）"
else
  echo; echo "== 2. GNSS（跳过）=="
  warn "没有 /gnss/fix：V3 的 ENU 不会初始化，/a3d/status 的 x/y 不会更新"
fi

# ---------------------------------------------------------------- 3. 车体里程计
say "3. 车体里程计（a3d_odom：编码器实测轮速 + 陀螺）"
# 注意 V3 不需要 a3d_imu_si（那个 g→m/s² 中继是给 FAST-LIO 用的）：
#   · 陀螺已经是 rad/s；
#   · 加速度在 SourceV15 里只当重力方向用（归一化，单位无关）。
st_sup odom ros2 run a3d_nav a3d_odom --ros-args \
   -p twist_topic:=/a3d/motion_setpoint \
   -p imu_topic:=/livox/imu \
   -p wheel_topic:=/a3d/odom_cmd \
   -p odom_topic:=/a3d/body_odom \
   -p use_wheel:=true -p publish_tf:=true -p rate:=30.0 \
   -p wheel_dist_scale:=0.88
for i in $(seq 1 15); do grep -q "a3d_odom:" "$L/odom.log" 2>/dev/null && break; sleep 1; done
grep -q "a3d_odom:" "$L/odom.log" && ok "a3d_odom 已起（/a3d/body_odom + TF odom→base_link）" || bad "a3d_odom 未起（看 $L/odom.log）"
# wheel_dist_scale：履带里程计的**尺度**。草地上实测 0.81–0.95（打滑：轮子转、
# 车没走那么远），台架硬地 0.98，这里按 0.88 起步。这是唯一能**同时**修地图、
# 位姿、A3D 的 dist 三者的地方（GNSS 只能事后截断，截不断的 5 s 内游走还在）。
# 标定法：找一段直线 15–20 m，wheel_dist_scale = GNSS 位移 / 编码器位移；
#        改完重跑这一段，/a3d/status 的 gnss_abs_resid 应当明显变小。
warn "编码器通路要等底盘桥起来才有数据；先看下面第 7 步的 'wheel odom:' 日志"

# ---------------------------------------------------------------- 4. 静态 TF
say "4. 静态 TF base_link → livox_frame"
# V2 的静态 TF 是 lio_body→base_link（FAST-LIO 的相机系约定，z 朝前）。
# V3 的 SourceV15 用 base_link←<点云 frame> 做外参（source_v15.py on_cloud），
# 雷达帧是 livox_frame（x 前 / y 左 / z 上，与 base_link 同向），所以只需要
# "抬高 0.195 m + 前倾 5°"。
ST_Z="${A3D_MOUNT_Z:-0.195}"
# 旋转必须是 0：倾斜由 IMU 重力（SourceV15.align_up_to_z）补偿掉了，
# 这里再补 5° 就是重复计数（台架实测安装倾角 ≈4.0°，见 probe 记录）。
ST_PITCH="${A3D_MOUNT_PITCH:-0.0}"
st tf ros2 run tf2_ros static_transform_publisher \
   --x 0 --y 0 --z "$ST_Z" --roll 0 --pitch "$ST_PITCH" --yaw 0 \
   --frame-id base_link --child-frame-id livox_frame
sleep 2
ok "z=+$ST_Z pitch=+$ST_PITCH（可用 A3D_MOUNT_Z / A3D_MOUNT_PITCH 覆盖）"
warn "判据：平地静止时 enu→base_link 的 roll/pitch 应 <1°（tf2_echo 核）"

# ---------------------------------------------------------------- 5. A3D-E
say "5. A3D-E 导航（V3：localmap_v15 + ENU）"
SHARE="$(ros2 pkg prefix a3d_nav 2>/dev/null)/share/a3d_nav"
IO_CFG="$(ros2 pkg prefix a3d_board_io 2>/dev/null)/share/a3d_board_io/config"
OVL="$IO_CFG/a3d_robot_overlay.yaml"; [ -r "$OVL" ] || OVL="$HERE/config/a3d_robot_overlay.yaml"
PARAMS=()
for f in "$SHARE/config/a3d_params.yaml" "$SHARE/config/a3d_e_params.yaml" "$OVL"; do
  [ -r "$f" ] && PARAMS+=(--params-file "$f") || warn "缺参数文件 $f"
done
# 两条 remap：把名字让给 a3d_pc_telemetry（PC 侧零改动的关键）
# 台架/无 GNSS 时用 A3D_LOCALMAP_FRAME=odom 降级到 V1.5 的 odom 系
# （ENU 必须至少 3 帧 GNSS 才初始化；室内没有星时整条腿出不来位姿）。
FRAME="${A3D_LOCALMAP_FRAME:-enu}"
if [ "$FRAME" != "enu" ]; then
  warn "localmap_frame=$FRAME（降级：没有 ENU，PC 看到的坐标是 odom 系）"
fi
st_sup a3d ros2 run a3d_nav a3d_e_node --ros-args "${PARAMS[@]}" \
   -r /a3d/status:=/a3d/status_raw \
   -r /a3d/motion_setpoint:=/a3d/motion_setpoint_raw \
   -p use_sim_time:=false -p startup_spin:=false \
   -p localmap_frame:="$FRAME" -p map_frame:="$FRAME"
for i in $(seq 1 25); do grep -q "A3D-E enabled" "$L/a3d.log" 2>/dev/null && break; sleep 1; done
grep -q "A3D-E enabled" "$L/a3d.log" && ok "A3D-E 已就绪" || bad "A3D-E 未就绪（看 $L/a3d.log）"
grep -E "SourceV15|A3D ready" "$L/a3d.log" | tail -3 | sed 's/^/      /'
# ENU 初始化与 GNSS 原点（1 Hz 下约 3 s）
if [ "$FRAME" = "enu" ]; then
  for i in $(seq 1 20); do grep -q "V15 ENU initialised" "$L/a3d.log" 2>/dev/null && break; sleep 1; done
else
  :
fi
if grep -q "V15 ENU initialised" "$L/a3d.log"; then
  grep -E "V15 ENU origin|V15 ENU initialised" "$L/a3d.log" | sed 's/^/      /'
  ok "ENU 已初始化（psi 就是 initial_psi，现场要标定）"
else
  if [ "$FRAME" = "enu" ]; then
    bad "ENU 没初始化 → 整条腿出不了位姿（/a3d/odometry 不发、/a3d/status 没有 x/y/yaw）"
    if [ $GNSS -eq 1 ] && [ -x "$(command -v timeout)" ]; then
      fix="$(grep -o '"fix":[0-9]*' "$L/gnss.log" 2>/dev/null | tail -1)"
      warn "GNSS: ${fix:-没有 fix 日志}（室内无星就是这个原因）"
    fi
    warn "台架/室内请改成：A3D_LOCALMAP_FRAME=odom ./run_a3de.sh --no-pc"
  else
    ok "localmap_frame=$FRAME（跳过 ENU 判定）"
  fi
fi

# ---------------------------------------------------------------- 6. 遥测适配层
say "6. PC 遥测适配层（/a3d/status、/a3d/sectors、/odom、清图服务、安全门控）"
st telemetry ros2 run a3d_board_io a3d_pc_telemetry
sleep 3
grep -q "PC 遥测适配层启动" "$L/telemetry.log" && ok "适配层已起（require_goal=true）" || bad "适配层未起"
grep -E "pose=|map=" "$L/telemetry.log" | tail -1 | sed 's/^/      /'

# ---------------------------------------------------------------- 7. 底盘桥
if [ $CHASSIS -eq 1 ]; then
  say "7. 底盘桥（+ 编码器遥测）"
  # startup_spin_deg:=0 —— 自转改由 a3d_e_node 的 scan 负责（V3 设计）
  PORT="${A3D_LOWER_PORT:-/dev/ttyACM0}"
  st lower ros2 run a3d_nav lower_bridge --ros-args \
     -p transport:=serial -p port:="$PORT" -p baud:=115200 \
     -p control_mode:=direct -p startup_spin_deg:=0.0 \
     -p wheel_enabled:=true -p wheel_source:=rps -p wheel_poll_hz:=10.0 \
     -p wheel_topic:=/a3d/odom_cmd \
     -p wheel_radius:=0.025 -p track_gauge:=0.150 \
     -p wheel_counts_per_rev:=1980.0 -p left_pulse_sign:=-1.0
  for i in $(seq 1 20); do grep -qE "ready|READY" "$L/lower.log" 2>/dev/null && break; sleep 1; done
  grep -qE "ready|READY" "$L/lower.log" && ok "底盘桥就绪（自转已禁用，编码器轮询 10 Hz）" || warn "底盘桥未见 ready（看 $L/lower.log）"
  # 编码器通路：需要真的轮子转（或手推）才看得出非零
  for i in $(seq 1 12); do grep -q "wheel odom:" "$L/lower.log" 2>/dev/null && break; sleep 1; done
  grep "wheel odom:" "$L/lower.log" | tail -1 | sed 's/^/      /'
  grep -q "wheel odom:" "$L/lower.log" && ok "编码器遥测已通（T → TELEM → /a3d/odom_cmd）" \
    || warn "还没收到 TELEM：车没动也应有 0 位移日志；没有就是固件不认 T 或串口丢行"
else echo; echo "== 7. 底盘桥（跳过）=="; warn "没有 /a3d/odom_cmd → a3d_odom 回退到指令推算（V3 上游行为）"; fi

# ---------------------------------------------------------------- 8. PC
if [ $PUSH -eq 1 ]; then
  say "8. 推 PC（$PC）"
  PC="$(printf '%s' "$PC" | tr -d '~`\r\n\t ')"
  # 8080 被上一轮遗留的 web_ui 占着的话，下面这条会**起不来**（端口冲突直接退出），
  # PC 连的还是旧页面 —— 而旧页面的 ROS 很可能已经死了（清图/目标全废）。
  # 所以先确认端口干净；--force 让 web_ui 自己把占用者 kill -9 掉。
  if ss -ltn 2>/dev/null | grep -q ':8080 '; then
    warn "8080 已被占用（$(ss -ltnp 2>/dev/null | grep ':8080 ' | sed 's/.*users:/users:/' | head -1)）→ 用 --force 抢占"
  fi
  [ -f "$HERE/a3d_ros_cli.py" ] || warn "缺 $HERE/a3d_ros_cli.py（清图/目标的 ROS 兜底脚本）→ cp tools/a3d_ros_cli.py $HERE/"
  st webui python3 "$HERE/web_ui.py" --no-gnss --no-chassis --force --push-to "http://$PC:8099/push"
  sleep 4
  grep -q "本机在到 PC" "$L/webui.log" && ok "$(grep '本机在到 PC' $L/webui.log | tail -1)" || warn "web_ui 异常"
  # 端口真的在听吗？（web_ui 起不来的典型现象是日志里 "端口 8080 已被占用"）
  if ss -ltn 2>/dev/null | grep -q ':8080 '; then
    ok "PC 页面 8080 在听（板子内网地址见上面那行「本机在到 PC」）"
  else
    bad "8080 没在听：看 $L/webui.log（端口冲突 / 没装 numpy 之类）"
  fi
  grep -q "监控节点就绪" "$L/webui.log" && ok "web_ui 的 ROS 节点就绪（清图/目标可用）" \
    || warn "web_ui 的 ROS 节点没就绪（清图会走 a3d_ros_cli 兜底，慢 2–4 s）"
  # --cloud-topic 指到 **/a3d/local_map**（V3 的 2.5D 局部图，enu 系，2 Hz）：
  #   · 默认 --cloud-topic 是 /cloud_registered（FAST-LIO 才有），V3 没有；
  #   · 不指的话会退到 /livox/lidar 的 CustomMsg → PC 拿到的是**单帧雷达原始点**，
  #     「2.5D 俯视」就只是一帧扫描而不是一张地图。
  st bridge ros2 run a3d_bringup livox_bridge_tx.py --host "$PC" --port 9099 --mode points --rate-div 1 --cloud-topic /a3d/local_map
  for i in $(seq 1 25); do grep -q "已连接 PC" "$L/bridge.log" 2>/dev/null && break; sleep 1; done
  grep -q "已连接 PC" "$L/bridge.log" && ok "点云通道已连 PC:9099" || bad "桥接未连上（看 $L/bridge.log）"
else echo; echo "== 8. 推 PC（跳过）=="; fi

cat <<TIP

───────────────────────────────────────────────
已启动（V3 = localmap_v15 + P0 航向 + GNSS ENU，**无 LIO**）。看状态：
  tail -f $L/odom.log        # a3d_odom：wheel_samples / cmd_fallbacks
  tail -f $L/lower.log       # "wheel odom:" d/dyaw 与 TELEM 样本数；V,l,r 与 DONE/ERR
  tail -f $L/a3d.log         # state=NAVIGATE best=… theta=… vR=… dist=… / field_blind
  tail -f $L/telemetry.log   # 门控（no_goal / estop / lio_timeout）与目标回显
  cat /sys/class/thermal/thermal_zone0/temp

没有收到 /goal_pose 之前车不会动（遥测层门控）。PC 上点「前往目标」即起步。
启动**不会**自转（scan_startup=false）；逃逸前会扫 360°（scan_before_escape）。
全场无可行扇区时 A3D-E 走盲逃逸（escape_min_v_ratio=0.25）——**不停车**。
Ctrl-C 一次全停；回老链路（LIO 版）：./run_a3d.sh --stop 后跑 ./run_a3d.sh
───────────────────────────────────────────────
TIP
wait
