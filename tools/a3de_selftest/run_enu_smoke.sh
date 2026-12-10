#!/usr/bin/env bash
# ENU 腿的离线冒烟：用**带 GNSS 的户外 bag** 喂 V3 的 SourceV15（localmap_frame=enu），
# 验证 0.2 Hz / 5 s 均值的 GNSS 修正在真数据上确实在跑、且没被门控全拒掉。
#
#   ./run_enu_smoke.sh [bag_dir] [秒数]
#   默认用 a3d_20261209_161822（129 s，GNSS 1 Hz，曾出现 94/109 次被拒）
#
# 追加参数（覆盖配置，测特定分支用）：
#   SMOKE_PARAMS="-p gnss_obs_mode:=delta -p gnss_update_hz:=0.2" ./run_enu_smoke.sh
#   （delta 分支要能接受修正，initial_psi 必须对，或等 gnss_psi_auto 标定完）
#
# 与 run_v3_smoke.sh 的区别：那个只跑 odom 腿（不需要 GNSS），这个专测 ENU 腿。
set +u
SELF="$(cd "$(dirname "$0")" && pwd)"
BAG=${1:-$HOME/work_space_A3DE/bags/a3d_20261209_161822}
SECS=${2:-70}
ETC=/tmp/a3de_enu_smoke; rm -rf $ETC; mkdir -p $ETC

source /home/cat/work_space_A3DE/env_a3de.sh >/dev/null 2>&1
export ROS_LOCALHOST_ONLY=1
export ROS_LOG_DIR=$ETC/roslog ROS_HOME=$ETC/roshome
mkdir -p $ROS_LOG_DIR $ROS_HOME

SHARE="$(ros2 pkg prefix a3d_nav)/share/a3d_nav"
OVL="$(ros2 pkg prefix a3d_board_io)/share/a3d_board_io/config/a3d_robot_overlay.yaml"
echo "a3d_nav=$SHARE"
echo "overlay=$OVL"

cleanup() {
  pkill -f "a3d_nav/lib/a3d_nav/a3d_e_nod[e]" 2>/dev/null
  pkill -f "ros2 bag pla[y]" 2>/dev/null
  sleep 1
}
trap cleanup EXIT INT TERM

echo "== 起 a3d_e_node（frame=enu，odom 用 bag 里的 /a3d/body_odom）"
ros2 run a3d_nav a3d_e_node --ros-args \
  --params-file "$SHARE/config/a3d_params.yaml" \
  --params-file "$SHARE/config/a3d_e_params.yaml" \
  --params-file "$OVL" \
  -p localmap_frame:=enu -p map_frame:=enu -p startup_spin:=false \
  ${SMOKE_PARAMS:-} \
  > $ETC/a3d.log 2>&1 &

# /tf_static 必须一起放：SourceV15 在 on_cloud 里要查 base_link<-livox_frame，
# 查不到就直接 return（整个点云帧被丢掉）→ ENU 永远不会初始化。第一次跑就踩了这个。
echo "== 回放 $BAG（lidar/imu/gnss/body_odom + tf_static），${SECS}s"
timeout "$SECS" ros2 bag play "$BAG/bag" \
  --topics /livox/lidar /livox/imu /gnss/fix /a3d/body_odom /tf_static \
  > $ETC/play.log 2>&1
sleep 2

echo "== ENU / GNSS 相关日志 =="
grep -E "V15 ENU|V15 GNSS|ENU odom jump" $ETC/a3d.log | head -20
echo
echo "== 统计 =="
python3 - "$ETC/a3d.log" <<'PY'
import re, sys
lines = open(sys.argv[1], errors='replace').read().splitlines()
fix = [l for l in lines if 'V15 GNSS 修正' in l or 'V15 GNSS 增量修正' in l]
rej = [l for l in lines if 'V15 GNSS 被拒' in l or 'V15 GNSS rejected' in l]
rea = [l for l in lines if '重锚' in l]
psi = [l for l in lines if '自动标定 odom→ENU' in l]
mode = [l for l in lines if 'V15 ENU initialised' in l]
print(f'  ENU 初始化 : {"有" if any("V15 ENU initialised" in l for l in lines) else "✘ 没有"}')
print(f'  GNSS 修正   : {len(fix)} 次')
print(f'  GNSS 被拒   : {len(rej)} 次')
print(f'  重锚        : {len(rea)} 次')
print(f'  psi 自动标定: {"已收敛" if psi else "未完成/不需要"}')
if mode:
    print('  模式        : ' + mode[0].split('] ')[-1])
d2 = [float(m.group(1)) for l in fix
      for m in [re.search(r'd2=([\d.]+)', l)] if m]
if d2:
    print(f'  d2 中位/最大: {sorted(d2)[len(d2)//2]:.1f} / {max(d2):.1f}')
print()
for l in fix[:3] + fix[-2:]:
    print('  ' + l.split('] ')[-1])
PY
echo
echo "日志在 $ETC/a3d.log"
