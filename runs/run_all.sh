#!/usr/bin/env bash
# Round-3 (plan A): A3D baseline vs A3D-E, true odometry, mid-run snapshots,
# three annealing seeds for A3D-E, plus one valley spawn diagnostic.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROG="${ROOT}/runs/progress.txt"
: > "${PROG}"

run() {  # map arm wall tag seed spawn
  local map=$1 arm=$2 wall=$3 tag=${4:-} seed=${5:-7} spawn=${6:-}
  local dir="${ROOT}/runs/${map}/${arm}${tag:+_$tag}"
  echo "[$(date +%H:%M:%S)] START ${map}/${arm}${tag:+_$tag} wall<=${wall}s seed=${seed} spawn=${spawn:-default}" >> "${PROG}"
  "${ROOT}/runs/run_one.sh" "${map}" "${arm}" "${wall}" "${tag}" "${seed}" "${spawn}" >> "${PROG}" 2>&1
  echo "[$(date +%H:%M:%S)] END   ${map}/${arm}${tag:+_$tag} $(grep -E 'stop_reason|wall_elapsed_s|csv_rows|snapshots' "${dir}/meta.txt" 2>/dev/null | tr '\n' ' ')" >> "${PROG}"
}

# --- valley: both arms at the archived spawn, plus one spawn diagnostic
run valley a3d  400 ""        7
run valley a3de 700 ""        7
run valley a3d  300 diag12    7 1.2

# --- concave: baseline once, A3D-E with three seeds
run concave a3d  400 ""
run concave a3de 700 s1 1
run concave a3de 700 s2 2
run concave a3de 700 s3 3

# --- trap: same
run trap a3d  400 ""
run trap a3de 700 s1 1
run trap a3de 700 s2 2
run trap a3de 700 s3 3

echo "[$(date +%H:%M:%S)] ALL DONE" >> "${PROG}"
