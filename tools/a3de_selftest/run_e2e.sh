#!/usr/bin/env bash
# ⚠ **V2 / FAST-LIO 链路专用**（要 fast_lio + imu_si + 合成静止场景）。
# 板上已切到 V3（无 LIO），看 V3 的离线冒烟请用 ./run_v3_smoke.sh。
#
# 端到端自检（无硬件）：bag 回放 → LIO → A3D-E → 遥测适配层
set +u
HERE="$(cd "$(dirname "$0")" && pwd)"
WS=${WS:-$HOME/work_space_A3DE/host_stack}
# 用哪段 bag：默认取最近的录制；也可以 BAG=... 指定
BAG=${BAG:-$(ls -d $HOME/work_space_A3DE/bags/*/bag 2>/dev/null | tail -1)}
ETC=/tmp/a3de_e2e
LOG=$ETC/logs; rm -rf $ETC; mkdir -p $LOG

if pgrep -x a3d_e_node >/dev/null || pgrep -x fastlio_mapping >/dev/null; then
  echo "✘ 检测到正在运行的 a3d_e_node / fastlio_mapping：本自检会 kill 它们。" >&2
  echo "  先在车上 ./run_a3de.sh --stop 再跑本脚本。" >&2
  exit 3
fi
if [ -z "$BAG" ] || [ ! -d "$BAG" ]; then
  echo "✘ 找不到 bag（BAG=$BAG）。用 BAG=~/work_space_A3DE/bags/<name>/bag 指定。" >&2
  exit 3
fi

source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=/tmp/a3de_e2e/roslog ROS_HOME=/tmp/a3de_e2e/roshome
export OMP_NUM_THREADS=2
mkdir -p $ROS_LOG_DIR $ROS_HOME

SHARE_LIO="$(ros2 pkg prefix fast_lio)/share/fast_lio"
SHARE_A3D="$(ros2 pkg prefix a3d_nav)/share/a3d_nav"
SHARE_IO="$(ros2 pkg prefix a3d_board_io)/share/a3d_board_io"
echo "lio=$SHARE_LIO"; echo "a3d=$SHARE_A3D"; echo "io=$SHARE_IO"

python3 -m a3d_board_io.imu_si > $LOG/imu.log 2>&1 &
# ① 先用"合成静止 IMU"把 FAST-LIO 初始化喂过去（实车等价于"上电静止"）
# 合成数据的起始时间 = bag 首帧之前 8 s —— 必须与 bag 的时间轴单调衔接
BAG_T0=$(awk '/nanoseconds_since_epoch/{print $2; exit}' "$BAG/metadata.yaml" 2>/dev/null)
[ -n "${BAG_T0:-}" ] && START_STAMP=$(awk -v t="$BAG_T0" 'BEGIN{printf "%.9f", t/1e9 - 8.0}')
python3 "$HERE/fake_static_scene.py" --ros-args \
  -p start_stamp:=${START_STAMP:-0.0} > $LOG/fakescene.log 2>&1 &
FAKE=$!
LIO_CFG=$SHARE_IO/config/lio_real.yaml   # 权威副本在 a3d_board_io 包里
[ -r "$LIO_CFG" ] || LIO_CFG=$SHARE_LIO/config/lio_real.yaml
ros2 run fast_lio fastlio_mapping --ros-args --params-file "$LIO_CFG" > $LOG/lio.log 2>&1 &
for i in $(seq 1 25); do grep -q "IMU Initial Done" $LOG/lio.log && break; sleep 1; done
if grep -q "IMU Initial Done" $LOG/lio.log; then
  echo "[warmup] FAST-LIO 初始化完成（合成静止场景：地面点云 + 静止 IMU）"
  grep -oE "g_lio=\([^)]*\)" $LOG/lio.log | tail -1 | sed 's/^/[warmup] /'
else
  echo "[warmup] ✘ 25 s 内 IMU 未初始化，看 $LOG/lio.log / $LOG/fakescene.log" >&2
fi
sleep 2
kill $FAKE 2>/dev/null; pkill -f "fake_static_scen[e]" 2>/dev/null   # 交给真实 bag 数据
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z -0.195 \
  --roll 0 --pitch -0.0872665 --yaw 0 \
  --frame-id lio_body --child-frame-id base_link > $LOG/tf.log 2>&1 &
sleep 2
ros2 run a3d_nav a3d_e_node --ros-args \
  --params-file $SHARE_A3D/config/a3d_params.yaml \
  --params-file $SHARE_A3D/config/a3d_e_params.yaml \
  --params-file $SHARE_IO/config/a3d_robot_overlay.yaml \
  -r /a3d/status:=/a3d/status_raw \
  -r /a3d/motion_setpoint:=/a3d/motion_setpoint_raw \
  -p use_sim_time:=false -p startup_spin:=false -p scan_enabled:=false \
  > $LOG/a3d.log 2>&1 &
sleep 2
ros2 run a3d_board_io a3d_pc_telemetry --ros-args \
  -p estop_file:=/tmp/a3de_e2e/.estop_test > $LOG/telemetry.log 2>&1 &
sleep 3

ros2 bag play "$BAG" --rate 0.6 ${START_OFFSET:+--start-offset $START_OFFSET} --topics /livox/lidar /livox/imu /gnss/fix > $LOG/play.log 2>&1 &
sleep 1

python3 "$HERE/test_e2e_contract.py" $ETC/.estop_test 2>&1 | tee $LOG/check.log

pkill -f fastlio_mapping; pkill -f a3d_e_node; pkill -f a3d_pc_telemetry
pkill -f a3d_board_io.imu_si; pkill -f "bag play"; pkill -f static_transform_publisher
sleep 1
echo "--- lio.log 关键行 ---"; grep -E "IMU Initial Done|kdtree|aligned to gravity" $LOG/lio.log | head -5
echo "--- a3d.log 关键行 ---"; grep -E "A3D-E enabled|A3D ready" $LOG/a3d.log | head -3
echo "--- telemetry.log ---"; head -4 $LOG/telemetry.log
