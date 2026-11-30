#!/bin/zsh
# Step-climbing curricula (up, then down) after the rugged-terrain curriculum chain.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f "night_dunes.sh|night_curriculum.sh" > /dev/null; do sleep 30; done
for mode in up down; do
  python scripts/selfmodel/step_curriculum.py --mode $mode --workers 8 > $LOG/step_$mode.log 2>&1
  echo "STEPS $mode: $(grep -E 'LIMIT|STEP_DONE|Traceback' $LOG/step_$mode.log | cut -c1-300 | tr '\n' ';')"
done
echo "STEPS_ALL_DONE"
