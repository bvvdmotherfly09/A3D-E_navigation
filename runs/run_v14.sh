#!/usr/bin/env bash
# Validation matrix for V1.4 (scan + orbit fallback): trap/concave, seeds 2-3
# (trap seed 1 = runs/trap/a3de_v13) with the current defaults.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROG="${ROOT}/runs/progress_v14.txt"
: > "${PROG}"
run() {
  local map=$1 arm=$2 wall=$3 tag=$4 seed=$5
  echo "[$(date +%H:%M:%S)] START ${map}/${arm}_${tag} seed=${seed}" >> "${PROG}"
  "${ROOT}/runs/run_one.sh" "${map}" "${arm}" "${wall}" "${tag}" "${seed}" >> "${PROG}" 2>&1
  echo "[$(date +%H:%M:%S)] END   ${map}/${arm}_${tag} $(grep -E 'stop_reason|wall_elapsed_s|csv_rows' "${ROOT}/runs/${map}/${arm}_${tag}/meta.txt" 2>/dev/null | tr '\n' ' ')" >> "${PROG}"
}
run trap    a3de 700 v14_2 2
run trap    a3de 700 v14_3 3
run concave a3de 700 v14_1 1
run concave a3de 700 v14_2 2
run concave a3de 700 v14_3 3
echo "[$(date +%H:%M:%S)] ALL DONE" >> "${PROG}"
