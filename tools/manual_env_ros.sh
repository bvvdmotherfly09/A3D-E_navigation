#!/usr/bin/env bash
# 旧名字，保留兼容 —— 真正的内容在同目录的 env_ros.sh
#   source tools/manual_env_ros.sh   ==   source tools/env_ros.sh
_here="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
# shellcheck disable=SC1091
source "$_here/env_ros.sh"
unset _here
