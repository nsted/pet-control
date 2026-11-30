#!/bin/zsh
# Dune-specialist gaits (loose sand, asymmetric ripples), all four translating gaits.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for obj in forward reverse left right; do
  python scripts/selfmodel/terrain_gait_search.py $obj --family dunes --levels 0.35,0.7,1.0 --workers 8 --gens 40 --pop 20 --tag _dunes > $LOG/dunes_search_$obj.log 2>&1
  echo "DUNES $obj: $(grep -E 'TSEARCH_DONE|Traceback' $LOG/dunes_search_$obj.log | cut -c1-200 | tr '\n' ';')"
done
echo "DUNES_ALL_DONE"
