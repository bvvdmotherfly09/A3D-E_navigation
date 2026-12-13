#!/bin/bash
# T-24 two-phase resume (v3, user authorised more parallelism 2026-12-13 23:36):
# phase A maze+rubicon at K=4, phase B fortress at K=2; per-cell process-group
# cleanup; deep clean between phases.
set -u
cd /mnt/d/Dev/Projects/A3D-E || exit 1
KA="${1:-4}"
KB="${2:-2}"
bash _cache/t24_deep_clean.sh 2>&1 | tail -1
OUT="$HOME/d11_runs/main"
mkdir -p "$OUT"
echo "[$(date -Iseconds)] phase A: maze,rubicon K=$KA"
python3 _cache/t24_batch_parallel.py --outdir "$OUT" --jobs "$KA" --duration 400 \
  --worlds maze,rubicon
echo "[$(date -Iseconds)] phase A exit=$?"
bash _cache/t24_deep_clean.sh 2>&1 | tail -1
echo "[$(date -Iseconds)] phase B: fortress K=$KB"
python3 _cache/t24_batch_parallel.py --outdir "$OUT" --jobs "$KB" --duration 400 \
  --worlds fortress
echo "[$(date -Iseconds)] phase B exit=$?"
bash _cache/t24_deep_clean.sh 2>&1 | tail -1
echo "[$(date -Iseconds)] two-phase batch done"
