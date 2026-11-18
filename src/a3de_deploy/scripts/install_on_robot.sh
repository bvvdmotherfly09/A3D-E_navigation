#!/usr/bin/env bash
# Install the A3D-E vehicle-side assets (udev rule + systemd units).
#
#   ./src/a3de_deploy/scripts/install_on_robot.sh            # dry run: print
#   ./src/a3de_deploy/scripts/install_on_robot.sh --apply    # do it (sudo)
#   USER_NAME=rover WS=/home/rover/a3de_ws ... --apply       # explicit
#
# Run it from the workspace after `colcon build`.  It does not touch ROS
# settings; it only makes /dev/a3de_lower stable and the stack start at boot.
set -uo pipefail

WS_DEFAULT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
WS="${WS:-${WS_DEFAULT}}"
USER_NAME="${USER_NAME:-$(id -un)}"
APPLY=0
[[ "${1:-}" == "--apply" ]] && APPLY=1

SHARE="${WS}/install/a3de_deploy/share/a3de_deploy"
UDEV="${SHARE}/udev/99-a3de-lower.rules"
UNIT="${SHARE}/systemd/a3de.service"
PRE="${SHARE}/systemd/a3de-preflight.service"

for f in "${UDEV}" "${UNIT}" "${PRE}"; do
  if [[ ! -f "${f}" ]]; then
    echo "missing ${f}; run 'colcon build --packages-up-to a3de_deploy' first" >&2
    exit 1
  fi
done

echo "workspace : ${WS}"
echo "user      : ${USER_NAME}"
echo "udev      : /etc/udev/rules.d/99-a3de-lower.rules"
echo "services  : a3de.service, a3de-preflight.service"
echo "group     : dialout (the user must be a member: sudo usermod -aG dialout ${USER_NAME})"
echo

if (( ! APPLY )); then
  echo "dry run.  Re-run with --apply to install.  The commands would be:"
  echo "  sudo install -m 644 ${UDEV} /etc/udev/rules.d/99-a3de-lower.rules"
  echo "  sudo udevadm control --reload-rules && sudo udevadm trigger"
  echo "  sed 's|User=rover|User=${USER_NAME}|; s|/home/rover/a3de_ws|${WS}|g' \\"
  echo "      ${UNIT} | sudo tee /etc/systemd/system/a3de.service"
  echo "  sudo systemctl daemon-reload && sudo systemctl enable a3de"
  exit 0
fi

set -e
sudo install -m 644 "${UDEV}" /etc/udev/rules.d/99-a3de-lower.rules
sudo udevadm control --reload-rules
sudo udevadm trigger
sed "s|User=rover|User=${USER_NAME}|; s|/home/rover/a3de_ws|${WS}|g" "${UNIT}" \
  | sudo tee /etc/systemd/system/a3de.service >/dev/null
sed "s|User=rover|User=${USER_NAME}|; s|/home/rover/a3de_ws|${WS}|g" "${PRE}" \
  | sudo tee /etc/systemd/system/a3de-preflight.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable a3de

echo
echo "installed.  Next:"
echo "  ls -l /dev/a3de_lower                       # udev symlink"
echo "  sudo usermod -aG dialout ${USER_NAME}       # once, then re-login"
echo "  systemctl start a3de && journalctl -u a3de -f"
