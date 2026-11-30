#!/bin/zsh
# Night job: curved (arc) gaits and more seeds under the 7 rad/s limit -> data/rl/gait_search/r7b/ (r7 stays untouched so earlier results stay reproducible).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. PETCTL_RATE_LIMIT=7
mkdir -p data/rl/gait_search/r7b
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
run() {  # objective seed
  python scripts/rl/gait_search_cma.py --n 11 --objective $1 --evals 3000 --workers 8 --seed $2 --out data/rl/gait_search/r7b/${1}_n11_s${2}.json > $LOG/gait_r7b_${1}_s${2}.log 2>&1
}
for obj in arc_left arc_right; do for seed in 0 1 2; do run $obj $seed; done
  python - <<PY
import json,glob
best=max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7b/${obj}_n11_s*.json")), key=lambda d:d["score"]); m=best["metrics"]
print(f"ARC_DONE ${obj}: score {best['score']:.3f} vx {100*m['vx']:+.1f} cm/s yaw {m['yaw_rate']:+.2f} rad/s", flush=True)
PY
done
for obj in forward reverse left right turn_left turn_right; do for seed in 3 4 5; do run $obj $seed; done
  python - <<PY
import json,glob
r7=max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/${obj}_n11_s*.json")), key=lambda d:d["score"])
r7b=max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7b/${obj}_n11_s*.json")), key=lambda d:d["score"])
print(f"MORE_SEEDS ${obj}: best of seeds 0-2 {r7['score']:.3f}, best of seeds 3-5 {r7b['score']:.3f}", flush=True)
PY
done
echo "R7B_DONE" 
