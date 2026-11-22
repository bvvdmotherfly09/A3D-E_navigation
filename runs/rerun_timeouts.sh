#!/usr/bin/env bash
# Re-run the A3D-E cells that were cut by the 450 s wall cap while still
# driving (RTF drops to ~0.5 when two workers share the VM, so 450 s wall is
# only ~220 s of simulation).  Single worker, 900 s wall, same output dir.
set -uo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "${ROOT}"
python3 - <<'PY' > /tmp/rerun_list.txt
import csv, glob, json, os
spec = json.load(open('runs/obstacle_tasks.json'))['tasks']
for d in sorted(glob.glob('runs/obst_*/a3de_t*')):
    meta = {}
    mp = os.path.join(d, 'meta.txt')
    if os.path.isfile(mp):
        for line in open(mp):
            if '=' in line:
                k, v = line.strip().split('=', 1); meta[k] = v
    if meta.get('stop_reason') != 'wall_timeout':
        continue
    rows = list(csv.DictReader(open(os.path.join(d, 'run.csv'))))
    if len(rows) < 2:
        continue
    final = float(rows[-1]['dist'])
    last_mode = ''
    ep = os.path.join(d, 'escape.csv')
    if os.path.isfile(ep):
        esc = list(csv.DictReader(open(ep)))
        if esc:
            last_mode = esc[-1]['mode']
    # only cells that were still driving: mid-escape, or already close
    if last_mode == 'ESCAPE' or final < 3.0:
        world = os.path.basename(os.path.dirname(d))
        tag = os.path.basename(d).split('_t')[-1]
        ti = int(tag[0]) - 1
        gx, gy = spec[world][ti]
        print(world, 'a3de', f"t{tag}", str(gx), str(gy))
PY
while read -r world arm tag gx gy; do
  [[ -z "${world:-}" ]] && continue
  echo "[$(date +%H:%M:%S)] RERUN ${world}/${arm}_${tag} goal=(${gx},${gy}) wall=900"
  INSTANCE=0 ./runs/run_one.sh "${world}" "${arm}" 900 "${tag}" 12 auto "${gx}" "${gy}"
done < /tmp/rerun_list.txt
echo "[$(date +%H:%M:%S)] RERUN DONE"
