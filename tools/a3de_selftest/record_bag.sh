#!/usr/bin/env bash
# 户外一趟：录 V3 的标定 bag（带话题白名单 + 动作清单）
#
#   ./record_bag.sh                 # 录到 ~/work_space_A3DE/bags/v3_<时间戳>/
#   OUT=... ./record_bag.sh         # 指定输出目录
#
# 录之前先把全栈起起来（另开一个终端）：
#   ./run_a3de.sh --no-pc
# 本脚本只管录；**不会**动车。
#
# 录完在 PC/板上跑分析：
#   python3 tools/a3de_selftest/analyze_bag_v3.py <bag 目录>
set +u
SELF="$(cd "$(dirname "$0")" && pwd)"
WS=${WS:-/home/cat/work_space_A3DE}
STAMP=$(date +%Y%m%d_%H%M%S)
OUT=${OUT:-$WS/bags/v3_$STAMP}

source /opt/ros/humble/setup.bash
[ -f "$WS/host_stack/install/setup.bash" ] && source "$WS/host_stack/install/setup.bash"
export ROS_LOCALHOST_ONLY=1

TOPICS="/livox/lidar /livox/imu /gnss/fix /gnss/status \
/a3d/odom_cmd /a3d/body_odom /a3d/odometry /odom /odom/status \
/a3d/status /a3d/status_raw /a3d_e/status /a3d/motion_setpoint \
/a3d/motion_setpoint_raw /a3d/local_map /a3d/ssmap /a3d/theta /a3d/v_ratio \
/tf /tf_static"

cat <<TIP
────────────────────────────────────────────────
将会录到: $OUT
话题:
$(for t in $TOPICS; do printf '  %s\n' "$t"; done)

⚠ 开录前确认：
  · 车在**平地**、周围 6 m 内无障碍（A3D 的场是 6 m）+ 上方有星（GNSS fix ≥ 5 颗）
  · ../run_a3de.sh --no-pc 已在跑，且 a3d.log 里出现 "A3D-E enabled"
  · GNSS 已定位：ros2 topic echo /gnss/status 显示 fix>0
  · .estop 闩锁已清（否则车不动，只录到静止数据）

按顺序做这 4 段动作（每段之间停 3 s，全程别急）：
  ① 静止 30 s            —— 陀螺零偏 / 重力 / 噪声
  ② 直线前进 15–20 m      —— initial_psi + odom_v_scale
  ③ 原地左转 360°         —— odom_w_scale + 陀螺符号 + scan 是否真的转到
  ④ PC 下发一个 5–8 m 的目标，让它自己跑完一段 —— A3D-E 行为 + field_blind
────────────────────────────────────────────────
TIP
read -r -p "回车开始录（Ctrl-C 结束）... " _
mkdir -p "$OUT"
timeout 900 ros2 bag record -o "$OUT/bag" $TOPICS
echo
echo "录完：$(du -sh "$OUT" 2>/dev/null | cut -f1)  →  $OUT"
echo "分析：python3 $SELF/analyze_bag_v3.py $OUT"
