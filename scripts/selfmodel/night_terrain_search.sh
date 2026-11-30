#!/bin/zsh
# Terrain-robust gait search for the four translating gaits on rolling terrain (docs/plans/ROUGH_TERRAIN_GAITS.md stage 1).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for obj in forward left right reverse; do
  python scripts/selfmodel/terrain_gait_search.py $obj --workers 8 --gens 25 > $LOG/terrain_search_$obj.log 2>&1
  echo "TSEARCH $obj: $(grep -E 'TSEARCH_DONE|Traceback' $LOG/terrain_search_$obj.log | cut -c1-200 | tr '\n' ';')"
done
echo "TSEARCH_ALL_DONE"
