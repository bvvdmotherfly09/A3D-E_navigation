#!/usr/bin/env bash
# A3DE 一键上车（板端跑 Host_Computer 最新整套，PC 侧 web_ui/PC 页面零改动）
#
#   ./run_a3de.sh                    # 全流程（不推 PC）
#   ./run_a3de.sh --pc 10.42.0.149   # 同时把点云/状态推给 PC
#   ./run_a3de.sh --no-pc            # 显式不推（默认）
#   ./run_a3de.sh --no-chassis       # 不接底盘（只验证 LIO + A3D 算路）
#   ./run_a3de.sh --no-gnss          # GNSS 串口没插
#   ./run_a3de.sh --check            # 只做启动前预检
#   ./run_a3de.sh --stop             # 全停
#
# 链路：雷达 → gnss_fix → imu_si(g→m/s²) → fast_lio → 静态TF → a3d_e_node
#       → pc_telemetry(话题适配+安全门控) → lower_bridge → STM32
#       → web_ui(--push-to) / livox_bridge_tx(→PC)
#
# 与 run_a3d.sh（老链路）**不能同时跑**：抢串口、且两套都会发布 /a3d/motion_setpoint。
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
    -h|--help) sed -n '2,16p' "$0"; exit 0 ;;
    *) echo "未知参数: $1（--help 看用法）" >&2; exit 2 ;;
  esac; shift
done

# 停止全部：**不能只 pkill -x <节点名>** —— 这些节点是以
# `python3 .../a3d_e_node` 形式启动的，进程名是 python3，-x 匹配不到，
# 而且 `ros2 run` 只是个壳，kill 壳带不走真正的节点（本机实测踩过）。
stop_all() {
  for n in a3d_e_node a3d_node fastlio_mapping lower_bridge lower_emulator \
           a3d_gnss_fix gnss_fix; do
    pkill -x "$n" 2>/dev/null
  done
  # 方括号技巧：让这条 pkill 不会把自己（命令行里含同名字符串）也杀掉
  for pat in "a3d_nav/lib/a3d_nav/a3d_e_nod[e]" \
             "a3d_nav/lib/a3d_nav/a3d_nod[e]" \
             "a3d_nav/lib/a3d_nav/lower_bridg[e]" \
             "a3d_board_io/lib/a3d_board_io/a3d_pc_telemetr[y]" \
             "a3d_board_io/lib/a3d_board_io/a3d_imu_s[i]" \
             "a3d_board_io/lib/a3d_board_io/a3d_gnss_fi[x]" \
             "livox_ros_driver2/lib/[^ ]*livox_ros_drive[r]" \
             "tf2_ros/static_transform_publishe[r]" \
             "a3d_bringup/livox_bridge_t[x]" \
             "web_ui.p[y]"; do
    pkill -f "$pat" 2>/dev/null
  done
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

if [ "$STOP" = "1" ]; then
  stop_all
  echo "已停止 A3DE 全部进程"
  exit 0
fi

source "$HERE/env_a3de.sh"

L="$HERE/.a3d_run"; mkdir -p "$L"
say(){ printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok(){  printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad(){ printf '   \033[31m✘\033[0m %s\n' "$*"; }
warn(){ printf '   \033[33m!\033[0m %s\n' "$*"; }
PIDS=()
st(){ local n=$1; shift; "$@" > "$L/$n.log" 2>&1 & local p=$!; PIDS+=($p);
      echo "   $n (pid $p) → $L/$n.log"; }
# 看护循环：进程退出后 3 s 自动拉起。
# PC 的「清空地图」= pkill fastlio_mapping + a3d_e_node，靠这里复活（复位功能的前提）。
st_sup(){ local n=$1; shift
  st "$n" bash -c 'while :; do
      "$@" 
      echo "[watchdog $(date +%H:%M:%S)] 进程退出（code $?），3 s 后重启" 
      sleep 3
    done' _ "$@"
}
temp(){ echo "   SoC=$(( $(cat /sys/class/thermal/thermal_zone0/temp)/1000 ))°C"; }
trap 'echo; echo "停止全部…"; for p in "${PIDS[@]}"; do kill $p 2>/dev/null; done;
  stop_all; echo 已停止; exit 0' INT TERM

# ---------------------------------------------------------------- 0. 预检
say "0. 预检"
temp
ip -4 addr show eth0 2>/dev/null | grep -q "192.168.1.5" && ok "eth0=192.168.1.5" || warn "eth0 非 192.168.1.5（雷达可能连不上）"
timeout 4 ping -c2 -W1 192.168.1.176 >/dev/null 2>&1 && ok "雷达 192.168.1.176 可达" || bad "雷达不可达"
[ -e /dev/ttyACM0 ] && ok "下位机 /dev/ttyACM0" || { [ $CHASSIS -eq 1 ] && bad "下位机串口不存在"; }
[ -e /dev/ttyUSB0 ] && ok "GNSS /dev/ttyUSB0" || { [ $GNSS -eq 1 ] && warn "GNSS 串口不存在（--no-gnss 可跳过）"; }
[ -f "$HERE/.estop" ] && warn "停机闩锁存在 → 车不会动（PC 点「启动」或 rm -f .estop）" || ok "无停机闩锁"

# 同名包遮蔽检查：必须解析到本工作区
for pkg in a3d_nav fast_lio a3d_board_io; do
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
  say "2. GNSS"
  st gnss ros2 run a3d_board_io a3d_gnss_fix --ros-args -p port:=/dev/ttyUSB0
  sleep 3; ok "/gnss/fix + /gnss/status"
else echo; echo "== 2. GNSS（跳过）=="; warn "LIO 的 gnss_aid 与 A3D 的目标方位校正都会失效"; fi

# ---------------------------------------------------------------- 3. IMU 单位
say "3. IMU 单位（g → m/s^2）"
st imu ros2 run a3d_board_io a3d_imu_si
sleep 2
grep -q "IMU 加速度缩放" "$L/imu.log" && ok "中继已起：/livox/imu → /livox/imu_si" || bad "中继未起（看 $L/imu.log）"

# ---------------------------------------------------------------- 4. FAST-LIO
say "4. FAST-LIO2（位姿 + 15 m 局部图）"
# lio_real.yaml 的权威副本在 a3d_board_io 包里（fast_lio 是上游 vendored，不改它的 config）
LIO_CFG=""
for cand in "$(ros2 pkg prefix fast_lio 2>/dev/null)/share/fast_lio/config/lio_real.yaml" \
            "$(ros2 pkg prefix a3d_board_io 2>/dev/null)/share/a3d_board_io/config/lio_real.yaml" \
            "$HERE/config/lio_real.yaml"; do
  [ -r "$cand" ] && { LIO_CFG="$cand"; break; }
done
[ -r "${LIO_CFG:-}" ] || bad "找不到 lio_real.yaml（a3d_board_io 没编译？）"
st_sup lio ros2 run fast_lio fastlio_mapping --ros-args --params-file "$LIO_CFG"
for i in $(seq 1 40); do grep -q "Initialize the map kdtree" "$L/lio.log" 2>/dev/null && break; sleep 1; done
if grep -q "Initialize the map kdtree" "$L/lio.log"; then
  ok "LIO 已初始化"; grep -E "IMU Initial Done|aligned to gravity" "$L/lio.log" | tail -2 | sed 's/^/      /'
  # 初始化质量门限：g_lio 的模长应 ≈9.81、相对重力倾角应 <10°。
  # 本机实测：在"正在运动"的数据上初始化会让 EKF 直接跑飞（位姿到 1.4e4 m）。
  GL="$(grep -oE 'g_lio=\([^)]*\)' "$L/lio.log" | tail -1 | tr -d 'g_lio=()')"
  if [ -n "$GL" ]; then
    read -r GN TXT <<<"$(echo "$GL" | awk '{m=sqrt($1*$1+$2*$2+$3*$3);
        t=atan2(sqrt($1*$1+$2*$2), -$3)*57.29578; printf "%.2f %.1f", m, t}')"
    # 硬判据只看 |g|：初始化烂掉时它离 9.81 很远（实测跑飞那次特征就是它）。
    # 倾角只做提示：地面本来就有坡度（实测停车处 16°），不能当失败处理。
    if awk -v m="$GN" 'BEGIN{exit !(m>9.3 && m<10.3)}'; then
      ok "初始化质量 |g|=$GN m/s²"
      awk -v t="$TXT" 'BEGIN{exit !(t>20)}' && \
        warn "重力倾角 $TXT°（>20°：地面很陡，或安装/外参要核；平地应在个位数）" || \
        ok "重力倾角=$TXT°"
    else
      bad "初始化失败：|g|=$GN m/s²（应 ≈9.81）"
      warn "→ 多半是上电时车没停稳。让车完全静止后 ./run_a3de.sh --stop 再重跑"
    fi
  fi
else
  bad "LIO 未初始化（看 $L/lio.log）"
  warn "最常见原因：IMU 单位不是 m/s²（★ a3d_imu_si 起了吗）、雷达没点、上电时车没静止"
fi
temp

# ---------------------------------------------------------------- 5. 静态 TF
say "5. 静态 TF lio_body → base_link"
# 雷达安装：光学中心高 0.195 m、相对车体前倾 5°（实测值；换支架必须重量）
ST_Z="${A3D_MOUNT_Z:--0.195}"
ST_PITCH="${A3D_MOUNT_PITCH:--0.0872665}"
st tf ros2 run tf2_ros static_transform_publisher \
   --x 0 --y 0 --z "$ST_Z" --roll 0 --pitch "$ST_PITCH" --yaw 0 \
   --frame-id lio_body --child-frame-id base_link
sleep 2
ok "z=$ST_Z pitch=$ST_PITCH（可用 A3D_MOUNT_Z / A3D_MOUNT_PITCH 覆盖）"
warn "标定判据：平地静止时 map→base_link 的 roll/pitch 应 <1°（见 README §7）"

# ---------------------------------------------------------------- 6. A3D-E
say "6. A3D-E 导航"
SHARE="$(ros2 pkg prefix a3d_nav 2>/dev/null)/share/a3d_nav"
IO_CFG="$(ros2 pkg prefix a3d_board_io 2>/dev/null)/share/a3d_board_io/config"
OVL="$IO_CFG/a3d_robot_overlay.yaml"; [ -r "$OVL" ] || OVL="$HERE/config/a3d_robot_overlay.yaml"
PARAMS=()
for f in "$SHARE/config/a3d_params.yaml" "$SHARE/config/a3d_e_params.yaml" "$OVL"; do
  [ -r "$f" ] && PARAMS+=(--params-file "$f") || warn "缺参数文件 $f"
done
# 两条 remap：把名字让给 a3d_pc_telemetry（PC 侧零改动的关键）
st_sup a3d ros2 run a3d_nav a3d_e_node --ros-args "${PARAMS[@]}" \
   -r /a3d/status:=/a3d/status_raw \
   -r /a3d/motion_setpoint:=/a3d/motion_setpoint_raw \
   -p use_sim_time:=false -p startup_spin:=false -p scan_enabled:=false
for i in $(seq 1 25); do grep -q "A3D-E enabled" "$L/a3d.log" 2>/dev/null && break; sleep 1; done
grep -q "A3D-E enabled" "$L/a3d.log" && ok "A3D-E 已就绪" || bad "A3D-E 未就绪（看 $L/a3d.log）"
grep -E "A3D ready|A3D-E enabled" "$L/a3d.log" | tail -2 | sed 's/^/      /'

# ---------------------------------------------------------------- 7. 遥测适配层
say "7. PC 遥测适配层（/a3d/status、/a3d/sectors、/odom、清图服务、安全门控）"
st telemetry ros2 run a3d_board_io a3d_pc_telemetry
sleep 3
grep -q "PC 遥测适配层启动" "$L/telemetry.log" && ok "适配层已起（require_goal=true）" || bad "适配层未起"

# ---------------------------------------------------------------- 8. 底盘桥
if [ $CHASSIS -eq 1 ]; then
  say "8. 底盘桥"
  # startup_spin_deg:=0 —— LIO 对纯旋转退化，绝不能启动自转
  st lower ros2 run a3d_nav lower_bridge --ros-args \
     -p transport:=serial -p port:=/dev/ttyACM0 -p baud:=115200 \
     -p control_mode:=direct -p startup_spin_deg:=0.0
  for i in $(seq 1 20); do grep -qE "ready|READY" "$L/lower.log" 2>/dev/null && break; sleep 1; done
  grep -qE "ready|READY" "$L/lower.log" && ok "底盘桥就绪（自转已禁用）" || warn "底盘桥未见 ready（看 $L/lower.log）"
else echo; echo "== 8. 底盘桥（跳过）=="; fi

# ---------------------------------------------------------------- 9. PC
if [ $PUSH -eq 1 ]; then
  say "9. 推 PC（$PC）"
  PC="$(printf '%s' "$PC" | tr -d '~`\r\n\t ')"
  st webui python3 "$HERE/web_ui.py" --no-gnss --no-chassis --push-to "http://$PC:8099/push"
  sleep 4
  grep -q "本机在到 PC" "$L/webui.log" && ok "$(grep '本机在到 PC' $L/webui.log | tail -1)" || warn "web_ui 异常"
  st bridge ros2 run a3d_bringup livox_bridge_tx.py --host "$PC" --port 9099 --mode auto --rate-div 1
  for i in $(seq 1 25); do grep -q "已连接 PC" "$L/bridge.log" 2>/dev/null && break; sleep 1; done
  grep -q "已连接 PC" "$L/bridge.log" && ok "点云通道已连 PC:9099" || bad "桥接未连上（看 $L/bridge.log）"
else echo; echo "== 9. 推 PC（跳过）=="; fi

cat <<TIP

────────────────────────────────────────────────
已启动（A3DE = LIO2 + A3D-E）。看状态：
  tail -f $L/lio.log         # "Initialize the map kdtree"、/lio/odometry 10 Hz
  tail -f $L/a3d.log         # state=NAVIGATE best=… theta=… vR=… dist=…
  tail -f $L/telemetry.log   # 门控（no_goal / estop / lio_timeout）与目标回显
  tail -f $L/lower.log       # V,l,r 与 DONE/ERR
  cat /sys/class/thermal/thermal_zone0/temp

没有收到 /goal_pose 之前车不会动（遥测层门控）。PC 上点「前往目标」即起步。
Ctrl-C 一次全停；回老链路：./run_a3d.sh --stop 后跑 ./run_a3d.sh
────────────────────────────────────────────────
TIP
wait
