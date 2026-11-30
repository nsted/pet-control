#!/bin/zsh
# Adaptive rugged-terrain curriculum (dense hills / valleys / flats, amplitude raised only after the gait has proved itself), the four translating gaits, after the dune searches.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_dunes.sh > /dev/null; do sleep 20; done
for obj in forward left right reverse; do
  python scripts/selfmodel/terrain_curriculum.py $obj --workers 8 > $LOG/curriculum_$obj.log 2>&1
  echo "CURR $obj: $(grep -E 'LIMIT|CURR_DONE|Traceback' $LOG/curriculum_$obj.log | cut -c1-170 | tr '\n' ';')"
done
echo "CURR_ALL_DONE"
