#!/usr/bin/env bash
# V3 preset: V1.5 2.5D + P0 yaw + low-rate GNSS ENU, no LIO.
#
#   ./runs/compare/run_v3.sh <world> [wall_s] [tag] [seed] [spawn_z] [goal_x] [goal_y]
#
# Example:
#   ./runs/compare/run_v3.sh obst_field 180 v3 7
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
if [[ $# -lt 1 ]]; then
  echo "usage: $0 <world> [wall_s] [tag] [seed] [spawn_z] [goal_x] [goal_y]" >&2
  exit 2
fi
WORLD=$1; shift
WALL=${1:-180}; [[ $# -gt 0 ]] && shift
TAG=${1:-v3}; [[ $# -gt 0 ]] && shift
SEED=${1:-7}; [[ $# -gt 0 ]] && shift
SPAWN=${1:-}; [[ $# -gt 0 ]] && shift
GOAL_X=${1:-}; [[ $# -gt 0 ]] && shift
GOAL_Y=${1:-}
LOCALMAP_FRAME=enu YAW_SOURCE=fused \
  "${ROOT}/runs/compare/run_compare.sh" v15 "${WORLD}" "${WALL}" "${TAG}" \
  "${SEED}" "${SPAWN}" "${GOAL_X}" "${GOAL_Y}"
