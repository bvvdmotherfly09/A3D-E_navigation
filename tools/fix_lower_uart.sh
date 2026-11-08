#!/usr/bin/env bash
# 修复 RK3588 (Ubuntu 22.04) 上 STM32 下位机串口不可用的问题。
#
# 本板实测到的拓扑与两个坑：
#   · 运动下位机(STM32F407) = 1a86:55d4 (CH9102) → 内核 cdc_acm → /dev/ttyACM0
#   · GNSS 模块             = 1a86:7523 (CH340)  → ch341 → /dev/ttyUSB0
#
#   坑 1：串口节点默认 root:dialout 0660，普通用户不在 dialout 组
#         → 打开报 Permission denied（当前 /dev/ttyACM0 就是这个问题）。
#   坑 2：brltty（盲文点显器服务）把 CH340(1a86:7523) 当成 Baum 盲文设备抢走：
#           ch341-uart converter now attached to ttyUSB0
#           usbfs: interface 0 claimed by ch341 while 'brltty' sets config #1
#           ch341-uart ttyUSB0: ch341-uart converter now disconnected from ttyUSB0
#         → /dev/ttyUSB0 根本不存在（GNSS 那边会遇到）。
#
# 用法（必须 sudo，且在普通终端里跑；DSH 会话内是 no_new_privs，无法提权）：
#   sudo ./fix_lower_uart.sh                  # 推荐：权限 + brltty 一起修
#   sudo ./fix_lower_uart.sh --no-brltty      # 只修串口权限
#   sudo ./fix_lower_uart.sh --restore-brltty # 撤销：恢复 brltty 服务
#
# 跑完后重新执行：python3 slave_uart_test.py --scan

set -euo pipefail

TARGET_USER="${SUDO_USER:-${USER:-cat}}"
DO_BRLTTY=1
RESTORE=0

for arg in "$@"; do
  case "$arg" in
    --no-brltty) DO_BRLTTY=0 ;;
    --no-usermod) DO_USERMOD=0 ;;
    --restore-brltty) RESTORE=1 ;;
    -h|--help) sed -n '2,27p' "$0"; exit 0 ;;
    *) echo "未知参数：$arg" >&2; exit 1 ;;
  esac
done
DO_USERMOD="${DO_USERMOD:-1}"

if [[ ${EUID} -ne 0 ]]; then
  echo "请用 sudo 运行： sudo $0 $*" >&2
  exit 1
fi

BRTTY_SRC=/usr/lib/udev/rules.d/85-brltty.rules
BRTTY_SHADOW=/etc/udev/rules.d/85-brltty.rules
PERM_RULE=/etc/udev/rules.d/99-lower-uart.rules

say() { printf '\n=== %s ===\n' "$*"; }

# --------------------------------------------------------------------------- #
if [[ ${RESTORE} -eq 1 ]]; then
  say "撤销：恢复 brltty"
  rm -f "${BRTTY_SHADOW}" "${PERM_RULE}"
  systemctl unmask brltty.service brltty-udev.service 2>/dev/null || true
  udevadm control --reload-rules
  echo "已删除 /etc 下的覆盖规则并解除 brltty 屏蔽；重新插拔 USB 串口线生效。"
  exit 0
fi

# --------------------------------------------------------------------------- #
say "1. 串口权限：让普通用户直接访问 USB 转串口（否则 Permission denied）"
cat > "${PERM_RULE}" <<'EOF'
# 运动下位机 CH9102(1a86:55d4) 与 CH340(1a86:7523)：放开权限，避免 dialout 组限制
SUBSYSTEM=="tty", ATTRS{idVendor}=="1a86", MODE="0666", GROUP="dialout"
EOF
echo "已写入 ${PERM_RULE}"

udevadm control --reload-rules
udevadm trigger --subsystem-match=tty --action=change || true
# 立即生效（udev trigger 已经改过权限，这里再兜一次底，不用重新插拔）
for node in /dev/ttyACM* /dev/ttyUSB*; do
  [[ -e ${node} ]] || continue
  chmod 666 "${node}" && echo "已放开权限：${node}"
done

say "2. 用户组（长期生效，避免以后设备插拔又被收回权限）"
if [[ ${DO_USERMOD:-1} -eq 1 ]]; then
  if id -nG "${TARGET_USER}" | tr ' ' '\n' | grep -qx dialout; then
    echo "${TARGET_USER} 已在 dialout 组。"
  else
    usermod -aG dialout "${TARGET_USER}"
    echo "已把 ${TARGET_USER} 加入 dialout 组（下次登录生效；当前会话已由上面的 0666 覆盖）。"
  fi
fi

# --------------------------------------------------------------------------- #
if [[ ${DO_BRLTTY} -eq 1 ]]; then
  say "3. 停用 brltty（它会把 CH340 当成盲文点显器抢走，影响 GNSS 串口）"
  systemctl stop brltty.service 2>/dev/null || true
  systemctl stop brltty-udev.service 2>/dev/null || true
  systemctl mask brltty.service brltty-udev.service 2>/dev/null || true
  pkill -f '/sbin/brltty' 2>/dev/null || true
  echo "brltty 已停止并屏蔽。"

  say "4. 用 /etc 覆盖规则剔除 CH340 的盲文匹配"
  if [[ -f ${BRTTY_SRC} ]]; then
    # 只删掉 1a86:7523 这一条 ENV 匹配行，brltty 对其它真盲文设备仍然可用
    grep -v 'PRODUCT}=="1a86/7523/\*"' "${BRTTY_SRC}" > "${BRTTY_SHADOW}"
    echo "已写入 ${BRTTY_SHADOW}（去掉 CH340 那条匹配）"
  else
    echo "未找到 ${BRTTY_SRC}，跳过。"
  fi
  udevadm control --reload-rules

  say "5. 重新枚举 1a86 USB 串口（等价于拔插一次线，让被抢的 ttyUSB0 回来）"
  found=0
  for dev in /sys/bus/usb/devices/*; do
    [[ -f "${dev}/idVendor" && -f "${dev}/idProduct" ]] || continue
    vid=$(cat "${dev}/idVendor")
    pid=$(cat "${dev}/idProduct")
    [[ ${vid} == "1a86" ]] || continue
    case "${pid}" in 7523|55d4) ;; *) continue ;; esac
    if [[ -w "${dev}/authorized" ]]; then
      echo 0 > "${dev}/authorized" 2>/dev/null || true
      sleep 0.6
      echo 1 > "${dev}/authorized" 2>/dev/null || true
      echo "已重新枚举 $(basename "${dev}") (${vid}:${pid})"
      found=1
    fi
  done
  [[ ${found} -eq 1 ]] || echo "当前没有插着 1a86 串口设备（GNSS 已拔掉是正常的）。"

  for _ in $(seq 1 20); do
    compgen -G "/dev/ttyUSB*" > /dev/null && break
    sleep 0.25
  done
fi

# --------------------------------------------------------------------------- #
say "6. 当前串口状态"
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null || echo "（没有 /dev/ttyUSB* 或 /dev/ttyACM*）"
echo
ls -l /dev/serial/by-id/ 2>/dev/null || true

cat <<'EOF'

下一步：
  python3 slave_uart_test.py --scan      # 识别哪条是下位机（readme 里的协议行）
  python3 slave_uart_test.py             # 跑完整动作测试（车要架空）

若 /dev/ttyUSB0 还是没出现：直接拔插一次 CH340 那根 USB 线，
或 sudo dmesg | grep -iE "ch341|brltty|ttyUSB" 看是否又被抢。
EOF
