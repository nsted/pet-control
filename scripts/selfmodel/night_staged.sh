#!/bin/zsh
# Staged climbing primitive (periodic CPG + one-shot lift pose), up then down, warm-started from the periodic ladders. Waits for the marker line MASTER_DONE in the main queue's log (no process-name matching).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
until grep -q MASTER_DONE $LOG/night_master.log 2>/dev/null; do sleep 30; done
for mode in up down; do
  python scripts/selfmodel/step_curriculum.py --mode $mode --family staged --workers 8 --gens 30 > $LOG/step_staged_$mode.log 2>&1
  echo "STAGED $mode: $(grep -E 'LIMIT|STEP_DONE|Traceback' $LOG/step_staged_$mode.log | cut -c1-300 | tr '\n' ';')"
done
echo "STAGED_DONE"
