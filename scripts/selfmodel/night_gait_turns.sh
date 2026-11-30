#!/bin/zsh
# Run the two turning objectives in parallel on the cores the serial gait queue leaves idle (2 workers each, 3 seeds, 3000 evals), same output names as night_gait_r7.sh.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. PETCTL_RATE_LIMIT=7 OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
mkdir -p data/rl/gait_search/r7
run_obj() {
  for seed in 0 1 2; do
    python scripts/rl/gait_search_cma.py --n 11 --objective $1 --evals 3000 --workers 2 --seed $seed --out data/rl/gait_search/r7/${1}_n11_s${seed}.json > $LOG/gait_r7b_${1}_s${seed}.log 2>&1
  done
  python - <<PY
import json,glob
best=None
for f in sorted(glob.glob("data/rl/gait_search/r7/$1_n11_s*.json")):
    d=json.load(open(f))
    if best is None or d["score"]>best["score"]: best=d
m=best["metrics"]
print(f"TURN_DONE r7 $1: best score {best['score']:.3f} vx {100*m['vx']:+.1f} vy {100*m['vy']:+.1f} cm/s yaw {m['yaw_rate']:+.2f} rad/s", flush=True)
PY
}
run_obj turn_left &
run_obj turn_right &
wait
echo "TURNS_DONE $(date +%H:%M)"
