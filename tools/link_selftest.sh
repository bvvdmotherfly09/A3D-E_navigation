#!/usr/bin/env bash
# 板子→PC 链路自检（不需要雷达、不需要底盘、不加热，约 40 秒）
#
#   ./tools/link_selftest.sh
#
# 它在**本机回环**上把整条链路跑一遍：
#   合成点云 → livox_bridge_tx.py → a3d_pc_win.py 的 9099 接收端
# 然后从 PC 端的 HTTP 接口读出「收了多少帧 / 多少字节」，据此判断：
#
#   PASS  → 桥接程序和 PC 端都正常，问题只在网络（热点/防火墙/IP）或雷达数据源
#   FAIL1 → ROS 内部收不到点云  → ROS_LOCALHOST_ONLY 没生效（source env_ros.sh）
#   FAIL2 → 桥接收到了但发不出去 → 点云解析/带宽问题
#   FAIL3 → 完全连不上         → 端口被占用或程序异常
#
# 端口用 19099/19098，和正式的 8099/9099 不冲突，可以在正式运行时并行跑。
set +u
cd "$(dirname "$0")/.."
WS=$(pwd)

# 同一份脚本要能同时跑在两种布局里：
#   板上工作区:  <WS>/a3d_pc_win.py + <WS>/env_ros.sh
#   仓库        :  <WS>/pc/a3d_pc_win.py + <WS>/tools/env_ros.sh
PC_SCRIPT=""
for c in "$WS/a3d_pc_win.py" "$WS/pc/a3d_pc_win.py"; do
  [ -f "$c" ] && PC_SCRIPT="$c" && break
done
ENV_SH=""
for c in "$WS/env_ros.sh" "$WS/tools/env_ros.sh"; do
  [ -f "$c" ] && ENV_SH="$c" && break
done
SRC_SCRIPT="$WS/tools/fake_cloud_src.py"

PC_PORT=19099
DATA_PORT=19098
LOG=$WS/.a3d_diag/selftest
mkdir -p "$LOG"
PIDS=()

say()  { printf '\n\033[1m== %s ==\033[0m\n' "$*"; }
ok()   { printf '   \033[32m✔\033[0m %s\n' "$*"; }
bad()  { printf '   \033[31m✘\033[0m %s\n' "$*"; }

cleanup() {
  for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done
  wait 2>/dev/null
}
trap cleanup EXIT INT TERM

if [ -z "$PC_SCRIPT" ] || [ -z "$ENV_SH" ]; then
  bad "找不到 a3d_pc_win.py 或 env_ros.sh（WS=$WS）"
  exit 1
fi
echo "   PC 脚本: $PC_SCRIPT"
echo "   env    : $ENV_SH"
source "$ENV_SH"
say "0. 环境"
echo "   ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-<未设置>}（必须是 1）"
if [ "${ROS_LOCALHOST_ONLY:-0}" != "1" ]; then
  bad "ROS_LOCALHOST_ONLY 不是 1 —— 这个板子会收不到 /livox/lidar"
fi

say "1. 启动 PC 端接收器（回环 ${PC_PORT}/${DATA_PORT}）"
python3 "$PC_SCRIPT" -p "$PC_PORT" --data-port "$DATA_PORT" \
  > "$LOG/pc.log" 2>&1 &
PIDS+=($!)
sleep 4
if grep -q "监听 $DATA_PORT" "$LOG/pc.log"; then ok "PC 端已监听"; else
  bad "PC 端起不来"; tail -5 "$LOG/pc.log" | sed 's/^/      /'; exit 1
fi

say "2. 启动合成点云源"
python3 "$SRC_SCRIPT" > "$LOG/src.log" 2>&1 &
PIDS+=($!)
sleep 5
if grep -q "fake_cloud_src 已启动\|已启动" "$LOG/src.log"; then ok "合成源已启动";
else bad "合成源异常"; tail -5 "$LOG/src.log" | sed 's/^/      /'; fi

say "3. 启动桥接（--mode auto）"
ros2 run a3d_bringup livox_bridge_tx.py --host 127.0.0.1 \
  --port "$DATA_PORT" --mode auto --rate-div 1 > "$LOG/bridge.log" 2>&1 &
PIDS+=($!)

for i in $(seq 1 25); do
  grep -qE "已发 [1-9][0-9]* 帧" "$LOG/bridge.log" 2>/dev/null && break
  sleep 1
done

say "4. 判定"
frames=$(curl -s --max-time 3 "http://127.0.0.1:$PC_PORT/cloud_info" 2>/dev/null)
bytes=$(printf '%s' "$frames" | grep -o '"bytes": [0-9]*' | grep -o '[0-9]*')
count=$(printf '%s' "$frames" | grep -o '"count": [0-9]*' | grep -o '[0-9]*')
src_lines=$(grep -cE "数据源 =" "$LOG/bridge.log" 2>/dev/null || echo 0)

printf '   桥接日志：\n'
grep -E "数据源|已连接|已发|解析失败|还没收到" "$LOG/bridge.log" 2>/dev/null | tail -4 | sed 's/^/      /'
printf '   PC 端统计：bytes=%s  points=%s\n' "${bytes:-0}" "${count:-0}"

if grep -q "点云解析失败" "$LOG/bridge.log" 2>/dev/null; then
  bad "FAIL2 桥接收到了点云但解析失败（看上面的报错）"
elif grep -q "还没收到任何帧" "$LOG/bridge.log" 2>/dev/null && [ "${bytes:-0}" -lt 20000 ]; then
  bad "FAIL1 桥接连上了，但 ROS 内部收不到点云"
  echo "         → source env_ros.sh 里 ROS_LOCALHOST_ONLY=1 没生效，或合成源没起来"
elif [ "${count:-0}" -gt 0 ] && [ "${bytes:-0}" -gt 100000 ]; then
  ok "PASS 整条链路正常：PC 收到 ${count} 个点 / ${bytes} 字节"
  echo "         → 这部分没问题。剩下的连接问题在「网络」或「雷达数据源」："
  echo "           板子: ping PC、ip route get <PC_IP>"
  echo "           PC  : 防火墙放行 8099/9099（专用网络）"
else
  bad "FAIL3 桥接没连上/没发出去"
  echo "         → 端口 $DATA_PORT 被占用？或 a3d_pc_win.py 异常"
fi

printf '\n完整日志在 %s/\n' "$LOG"
