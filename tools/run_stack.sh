#!/usr/bin/env bash
# 【已废弃】旧的「Nav2 全流程」启动脚本。
#
# Nav2 / slam_toolbox / pointcloud_to_laserscan 已经从这个项目里删除了，
# 导航和探索全部由 A3D 自己完成（/goal_pose + 24 扇区势场），不再需要
# 2D 栅格图、全局规划器和行为树。
#
# 请改用：
#   ./run_a3d.sh --pc <PC的IP>      # 全流程：雷达 → TF → 里程计 → GNSS → 底盘 → A3D → 推 PC
#   ./run_a3d.sh --no-chassis       # 只验证算路，不动车
#   ./run_a3d.sh --no-gnss          # GNSS 串口没插
#   ./run_a3d.sh --stop             # 停掉全部
#
# 本脚本只做转发，参数基本兼容（--dry-run 不再支持，请直接跑 run_a3d.sh）。
set +u
cd "$(dirname "$0")"

echo "⚠️  run_stack.sh 已废弃：Nav2 已移除，导航与探索都在 A3D 里完成。"
echo "    正在转给 run_a3d.sh ..."
case " $* " in
  *" --dry-run "*)
    echo "✘ --dry-run 已不支持。想不动车地验证，请用："
    echo "    ./run_a3d.sh --no-chassis"
    exit 2 ;;
esac
exec ./run_a3d.sh "$@"
