#!/usr/bin/env bash
# Full ablation after the steering-gain fix (V1.5):
#   4 maps x (A3D baseline 1 run + A3D-E 3 seeds) = 16 runs
# Protocol (identical for both arms): /odom_true, no bridge spin, angle+direct,
# node-level 360 deg scan at startup and before every escape, 12.5 s snapshots.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PROG="${ROOT}/runs/progress_v15.txt"
: > "${PROG}"

run() {  # map arm wall tag seed
  local map=$1 arm=$2 wall=$3 tag=$4 seed=${5:-7}
  echo "[$(date +%H:%M:%S)] START ${map}/${arm}_${tag} seed=${seed}" >> "${PROG}"
  "${ROOT}/runs/run_one.sh" "${map}" "${arm}" "${wall}" "${tag}" "${seed}" >> "${PROG}" 2>&1
  echo "[$(date +%H:%M:%S)] END   ${map}/${arm}_${tag} $(grep -E 'stop_reason|wall_elapsed_s|csv_rows' "${ROOT}/runs/${map}/${arm}_${tag}/meta.txt" 2>/dev/null | tr '\n' ' ')" >> "${PROG}"
}

# --- baselines (deterministic; one run per map)
run valley  a3d 500 v15
run concave a3d 500 v15
run slalom  a3d 500 v15
run trap    a3d 500 v15

# --- A3D-E, three seeds per map
for seed in 1 2 3; do
  run valley a3de 800 "v15_s${seed}" "${seed}"
done
for seed in 1 2 3; do
  run concave a3de 800 "v15_s${seed}" "${seed}"
done
for seed in 1 2 3; do
  run slalom a3de 800 "v15_s${seed}" "${seed}"
done
for seed in 1 2 3; do
  run trap a3de 800 "v15_s${seed}" "${seed}"
done

echo "[$(date +%H:%M:%S)] ALL DONE" >> "${PROG}"
