#!/bin/zsh
# Night job 1: CMA-ES gait search for all six locomotion objectives at n = 11 UNDER the deployable 7 rad/s target-rate limit (owner kept it, 2026-11-30). 3 seeds each.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. PETCTL_RATE_LIMIT=7
mkdir -p data/rl/gait_search/r7
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for obj in forward reverse left right turn_left turn_right; do
  for seed in 0 1 2; do
    python scripts/rl/gait_search_cma.py --n 11 --objective $obj --evals 3000 --workers 6 --seed $seed --out data/rl/gait_search/r7/${obj}_n11_s${seed}.json > $LOG/gait_r7_${obj}_s${seed}.log 2>&1
  done
  python - <<PY
import json,glob
best=None
for f in sorted(glob.glob("data/rl/gait_search/r7/${obj}_n11_s*.json")):
    d=json.load(open(f))
    if best is None or d["score"]>best[0]["score"]: best=(d,f)
d,f=best; m=d["metrics"]
print(f"OBJ_DONE r7 ${obj}: best score {d['score']:.3f} ({f.split('_')[-1][:-5]}) vx {100*m['vx']:+.1f} vy {100*m['vy']:+.1f} cm/s yaw {m['yaw_rate']:+.2f} rad/s tau_peak {m['tau_peak']:.2f}", flush=True)
PY
done
echo "QUEUE_DONE gait_r7"
