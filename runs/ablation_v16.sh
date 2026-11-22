#!/usr/bin/env bash
# Outdoor obstacle-avoidance ablation (V1.6):
#   6 worlds x 2 point-to-point tasks x 2 arms x 4 repeats = 96 runs,
#   split over two workers (3 worlds each) so only two Gazebo instances run
#   at a time.
#
#   ./runs/ablation_v16.sh
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"

MAPS_A=(obst_boulder obst_gate obst_field)
MAPS_B=(obst_corridor obst_slalom3 obst_pocket)

goal_of() {  # map task_index -> "x y"
  python3 - "$1" "$2" <<'PY'
import json, sys
p = 'runs/obstacle_tasks.json'
d = json.load(open(p))['tasks'][sys.argv[1]][int(sys.argv[2])]
print(d[0], d[1])
PY
}

worker() {  # instance maps...
  local inst=$1; shift
  local maps=("$@")
  local prog="${ROOT}/runs/progress_v16_${inst}.txt"
  : > "${prog}"
  for map in "${maps[@]}"; do
    for ti in 0 1; do
      read -r gx gy <<< "$(goal_of "${map}" "${ti}")"
      for arm in a3d a3de; do
        local wall=300
        [[ "${arm}" == "a3de" ]] && wall=450
        for r in 1 2 3 4; do
          local tag="t$((ti + 1))r${r}"
          local seed=$((10 + r))
          echo "[$(date +%H:%M:%S)] START ${map}/${arm}_${tag} goal=(${gx},${gy}) seed=${seed}" >> "${prog}"
          INSTANCE="${inst}" "${ROOT}/runs/run_one.sh" \
            "${map}" "${arm}" "${wall}" "${tag}" "${seed}" auto "${gx}" "${gy}" \
            >> "${prog}" 2>&1
          echo "[$(date +%H:%M:%S)] END   ${map}/${arm}_${tag} $(grep -E 'stop_reason|wall_elapsed_s' "${ROOT}/runs/${map}/${arm}_${tag}/meta.txt" 2>/dev/null | tr '\n' ' ')" >> "${prog}"
        done
      done
    done
  done
  echo "[$(date +%H:%M:%S)] WORKER ${inst} DONE" >> "${prog}"
}

worker 0 "${MAPS_A[@]}" &
worker 1 "${MAPS_B[@]}" &
wait
echo "[$(date +%H:%M:%S)] ALL DONE" > "${ROOT}/runs/progress_v16_done.txt"
