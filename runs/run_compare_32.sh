#!/usr/bin/env bash
# V1.5 (wheel/IMU + 2.5D local map) vs V2.1 (FAST-LIO2 + ENU) A3D-E comparison.
# 4 rugged terrains x 2 versions x 3 seeds = 24 A3D-E runs
# + 4 terrains x 2 versions x 1 seed A3D baseline = 8 runs.
# One worker only (4.3 GB machine; two V2 instances would OOM).
set -uo pipefail

ROOT_NEW="/home/rosetta/文档/deepseek-harness/default-workspace/ugv_tracked_sim"
ROOT_OLD="/home/rosetta/文档/deepseek-harness/default-workspace/ugv_v1"
OUT="${ROOT_NEW}/runs/compare_v1v2"
PROG="${OUT}/progress.txt"
mkdir -p "${OUT}"
: > "${PROG}"

terrains=("concave:26:0" "slalom:28:0" "trap:22:0" "valley:32:0")
seeds=(1 2 3)

log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "${PROG}"; }

meta_value() {  # run_dir key
  local f="$1/meta.txt"
  [ -f "$f" ] || { echo ""; return; }
  grep -E "^$2=" "$f" | head -1 | cut -d= -f2-
}

run_one() {  # version terrain map gx gy tag seed arm wall
  local version=$1 terrain=$2 map=$3 gx=$4 gy=$5 tag=$6 seed=$7 arm=$8 wall=$9
  local base="${OUT}/${terrain}/${version}"
  local rtag="${arm}_${tag}"
  local dir="${base}/${map}/${rtag}"
  local truth="${dir}/truth.csv"
  mkdir -p "${dir}"
  log "START ${terrain}/${version}/${arm}/${tag} goal=(${gx},${gy}) wall=${wall}"
  if [ "${version}" = "v1" ]; then
    ( cd "${ROOT_OLD}" && OUT_BASE="${base}" TRUTH_LOG="${truth}" \
        ./runs/run_one_v1_odom.sh "${map}" "${arm}" "${wall}" "${tag}" "${seed}" auto "${gx}" "${gy}" ) \
        >> "${dir}/runner.log" 2>&1
  else
    ( cd "${ROOT_NEW}" && SCAN_ENABLED=true SCAN_RATE=0.6 SCAN_TIMEOUT=45 \
        OUT_BASE="${base}" TRUTH_LOG="${truth}" \
        ./runs/run_one.sh "${map}" "${arm}" "${wall}" "${tag}" "${seed}" auto "${gx}" "${gy}" ) \
        >> "${dir}/runner.log" 2>&1
  fi
  local stop; stop=$(meta_value "${dir}" stop_reason)
  local elapsed; elapsed=$(meta_value "${dir}" wall_elapsed_s)
  log "END   ${terrain}/${version}/${arm}/${tag} stop=${stop:-MISSING} wall=${elapsed:-?}"
  if [ "${stop}" = "terminal_ARRIVED" ]; then return 0; else return 1; fi
}

for t in "${terrains[@]}"; do
  IFS=: read -r terrain gx gy <<< "${t}"
  map="${terrain}"
  log "===== ${terrain} ====="
  # seed 1 first; if both versions fail, skip remaining seeds + baseline
  run_one v1 "${terrain}" "${map}" "${gx}" "${gy}" s1 1 a3de 800 && old_ok=1 || old_ok=0
  run_one v2 "${terrain}" "${map}" "${gx}" "${gy}" s1 1 a3de 800 && new_ok=1 || new_ok=0
  if [ "${old_ok}" -eq 0 ] && [ "${new_ok}" -eq 0 ]; then
    log "SKIP ${terrain}: both v1 and v2 A3D-E failed at seed 1; next terrain"
    continue
  fi
  # remaining A3D-E seeds
  for seed in 2 3; do
    run_one v1 "${terrain}" "${map}" "${gx}" "${gy}" "s${seed}" "${seed}" a3de 800 || true
    run_one v2 "${terrain}" "${map}" "${gx}" "${gy}" "s${seed}" "${seed}" a3de 800 || true
  done
  # A3D baseline, one seed each
  run_one v1 "${terrain}" "${map}" "${gx}" "${gy}" base 1 a3d 500 || true
  run_one v2 "${terrain}" "${map}" "${gx}" "${gy}" base 1 a3d 500 || true
done

log "ALL DONE"
