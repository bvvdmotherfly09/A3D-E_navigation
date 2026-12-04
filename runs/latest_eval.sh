#!/usr/bin/env bash
# Run the current stack on the existing maps with mid-run snapshots, then build
# the 3D trajectory / key-frame report.
#
#   runs/latest_eval.sh [field] [corridor] [course]
#     default = field + corridor + course
#   output: runs/latest_eval/<map>/<arm>_<tag>/  +  runs/latest_eval/figures/
set -u
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
BASE="${ROOT}/runs/latest_eval"
mkdir -p "${BASE}"

run_one() {  # map wall tag goal_x goal_y
  local map=$1 wall=$2 tag=$3 gx=$4 gy=$5
  echo "=== ${map} (${wall}s) ==="
  OUT_BASE="${BASE}" TRUTH_LOG="${BASE}/${map}/a3de_${tag}/truth.csv" \
  DUMP_EVERY=100 \
    "${ROOT}/runs/run_one.sh" "${map}" a3de "${wall}" "${tag}" 7 auto "${gx}" "${gy}"
}

if [[ $# -eq 0 ]]; then
  set -- field corridor course
fi
for what in "$@"; do
  case "${what}" in
    field)    run_one obst_field    220 field    14 0    ;;
    corridor) run_one obst_corridor 220 corridor 15 2.5  ;;
    course)   run_one a3d_course    320 course   22 0    ;;
    *) echo "unknown scene ${what}" >&2; exit 2 ;;
  esac
done

python3 "${ROOT}/runs/make_fastlio_report.py" \
  --run "${BASE}/obst_field/a3de_field" \
  --run "${BASE}/obst_corridor/a3de_corridor" \
  --run "${BASE}/a3d_course/a3de_course" \
  --out "${BASE}/figures" 2>&1 | tail -5
echo "=== figures ==="
ls -la "${BASE}/figures"
