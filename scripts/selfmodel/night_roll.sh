#!/bin/zsh
# Searched ROLLING gaits (roll_travel objective) under the 7 rad/s ramp, then their speed across rugged relief.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1 PETCTL_RATE_LIMIT=7
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for seed in 0 1 2; do
  python scripts/rl/gait_search_cma.py --n 11 --objective roll_travel --evals 1500 --workers 4 --seed $seed --out data/rl/gait_search/r7c/roll_travel_n11_s${seed}.json > $LOG/roll_search_s${seed}.log 2>&1
  echo "ROLL search seed $seed: $(tail -1 $LOG/roll_search_s${seed}.log | cut -c1-160)"
done
python scripts/selfmodel/rolling_eval.py 4 > $LOG/rolling_eval.log 2>&1
echo "ROLL eval: $(grep ROLLEVAL $LOG/rolling_eval.log | cut -c1-240 | tr '\n' ';')"
echo "ROLL_DONE"
