#!/usr/bin/env bash
# 开发板开/关 WiFi 热点（PC 连这个热点，再用 webui_pc.py 看数据）
#
#   sudo ./start_hotspot.sh                    # 默认 SSID=A3D-ROBOT 密码=a3d12345
#   sudo ./start_hotspot.sh MyRobot 12345678   # 自定义
#   sudo ./start_hotspot.sh --status
#   sudo ./start_hotspot.sh --stop             # 关热点（之后可重新连回原来的 WiFi）
#
# 注意：一块网卡不能同时做 AP 和 STA，开热点会自动断开原来的 WiFi 连接，
#       板子此时没有外网（不影响串口/雷达/网页）。IP 固定为 10.42.0.1。

set -euo pipefail

IFACE="${HOTSPOT_IFACE:-wlan0}"
CON_NAME="Hotspot"

usage() { sed -n '2,12p' "$0"; }

need_root() {
  if [[ ${EUID} -ne 0 ]]; then
    echo "请用 sudo 运行： sudo $0 $*" >&2
    exit 1
  fi
}

case "${1:-}" in
  -h|--help) usage; exit 0 ;;
  --stop)
    need_root "$@"
    nmcli connection down "$CON_NAME" 2>/dev/null || true
    echo "热点已关闭。要连回原来的 WiFi： nmcli device wifi connect <SSID> password <密码>"
    exit 0 ;;
  --status)
    nmcli -f NAME,TYPE,DEVICE connection show --active | sed -n '1,10p'
    ip -4 -br addr show "$IFACE"
    exit 0 ;;
esac

need_root "$@"

SSID="${1:-A3D-ROBOT}"
PASS="${2:-a3d12345}"

if [[ ${#PASS} -lt 8 ]]; then
  echo "WPA2 密码至少 8 位，当前 ${#PASS} 位" >&2
  exit 1
fi

echo "== 关闭已有热点连接（如果有）=="
nmcli connection down "$CON_NAME" 2>/dev/null || true

echo "== 在 ${IFACE} 上创建热点： SSID=${SSID} =="
nmcli device wifi hotspot ifname "$IFACE" ssid "$SSID" password "$PASS"

echo
echo "== 热点状态 =="
nmcli -f NAME,TYPE,DEVICE connection show --active | sed -n '1,8p'
ip -4 -br addr show "$IFACE"

IP=$(ip -4 -o addr show "$IFACE" | awk '{print $4}' | cut -d/ -f1 | head -1)
cat <<EOF

热点已就绪：
  SSID     : ${SSID}
  密码      : ${PASS}
  板子地址   : ${IP:-10.42.0.1}

接下来：
  1) 电脑连上这个 WiFi（PC 一般会拿到 10.42.0.x）
  2) 电脑上跑：  python3 webui_pc.py
     —— 它会打印本机 IP 和要在板子上执行的命令
  3) 板子上跑：  python3 web_ui.py --push-to http://<电脑IP>:8099/push
  4) 电脑浏览器打开 http://127.0.0.1:8099/ ，点「紧急停机」可直接停车
EOF
