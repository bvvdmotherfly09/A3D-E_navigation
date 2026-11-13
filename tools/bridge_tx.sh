#!/usr/bin/env bash
# 一键启动「板子→PC」数据转发（自动 source 环境）
#   用法: ./bridge_tx.sh <PC的IP> [端口] [抽帧倍数]
#   例:   ./bridge_tx.sh 10.42.0.2 9099 2
set -e
if [ -z "$1" ]; then
  echo "用法: $0 <PC的IP> [端口默认9099] [抽帧倍数默认1]" >&2
  echo "  本机各网卡地址：" >&2
  ip -4 -br addr | awk '$2=="UP"{print "    "$1"  "$3}' >&2
  exit 1
fi
source /home/cat/work_space_A3DE/env_ros.sh
exec ros2 run a3d_bringup livox_bridge_tx.py \
  --host "$1" --port "${2:-9099}" --rate-div "${3:-1}"
