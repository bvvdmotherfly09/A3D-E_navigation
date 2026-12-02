#!/usr/bin/env bash
# Deployment test: freeze FAST-LIO for a few seconds while A3D is navigating.
#
# Expected behaviour: /lio/local_map goes stale -> A3D stops planning (no new
# setpoints) -> lower_bridge times out and sends 'S'; after FAST-LIO resumes,
# A3D re-anchors and the task continues to ARRIVED.
#
#   runs/deploy/test_lio_outage.sh [freeze_seconds] [freeze_at_seconds]
set -u
FREEZE=${1:-3}
AT=${2:-45}
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
OUT="${PERF_OUT:-/tmp/a3de_deploy}/obst_field/a3de_lio_outage"

OUT_BASE="${PERF_OUT:-/tmp/a3de_deploy}" \
TRUTH_LOG="${OUT}/truth.csv" DUMP_EVERY=100000 \
  "${ROOT}/runs/run_one.sh" obst_field a3de 170 lio_outage 7 auto 14 0 \
  > /tmp/a3de_lio_outage.log 2>&1 &
RUN=$!

sleep "${AT}"
echo "=== freeze FAST-LIO for ${FREEZE}s at $(date +%T)"
pkill -STOP -f "[f]astlio_mapping"
sleep "${FREEZE}"
echo "=== resume FAST-LIO at $(date +%T)"
pkill -CONT -f "[f]astlio_mapping"

wait "${RUN}"
echo "=== run finished"
grep -E "stop_reason|wall_elapsed" "${OUT}/meta.txt" || true
