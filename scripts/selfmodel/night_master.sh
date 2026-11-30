#!/bin/zsh
# One sequential queue, no process-waiting (the earlier chains deadlocked by pgrep-matching each other's launcher): rugged-terrain curriculum for the four translating gaits, then step climbing up and down.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for obj in forward left right reverse; do
  python scripts/selfmodel/terrain_curriculum.py $obj --workers 8 > $LOG/curriculum_$obj.log 2>&1
  echo "CURR $obj: $(grep -E 'LIMIT|CURR_DONE|Traceback' $LOG/curriculum_$obj.log | cut -c1-170 | tr '\n' ';')"
done
for mode in up down; do
  python scripts/selfmodel/step_curriculum.py --mode $mode --workers 8 > $LOG/step_$mode.log 2>&1
  echo "STEPS $mode: $(grep -E 'LIMIT|STEP_DONE|Traceback' $LOG/step_$mode.log | cut -c1-300 | tr '\n' ';')"
done
echo "MASTER_DONE"
