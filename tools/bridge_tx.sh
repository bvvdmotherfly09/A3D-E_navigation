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
# 粘贴命令常带进 ~ / 引号 / 空格，先清掉再校验，否则会去连 "10.42.0.149~" 这种地址
HOST="$(printf '%s' "$1" | tr -d '~`\r\n\t '\''')"
if ! printf '%s' "$HOST" | grep -Eq '^([0-9]{1,3}\.){3}[0-9]{1,3}$'; then
  echo "IP 不合法: [$1]（清洗后 [$HOST]），正确示例: ./bridge_tx.sh 10.42.0.149" >&2
  exit 2
fi
# --mode auto：有 /cloud_registered 就用它，否则用 /livox/lidar（本机雷达发的是 PointCloud2）
exec ros2 run a3d_bringup livox_bridge_tx.py \
  --host "$HOST" --port "${2:-9099}" --mode auto --rate-div "${3:-1}"
