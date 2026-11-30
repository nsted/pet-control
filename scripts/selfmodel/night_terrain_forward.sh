#!/bin/zsh
# Forward gait, corrected selection: robust (mixed levels) and hills-only specialist, longer search.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/selfmodel/terrain_gait_search.py forward --workers 8 --gens 40 --pop 20 --tag _robust > $LOG/terrain_search_forward_robust.log 2>&1
echo "TFWD robust: $(grep -E 'TSEARCH_DONE|Traceback' $LOG/terrain_search_forward_robust.log | cut -c1-200 | tr '\n' ';')"
python scripts/selfmodel/terrain_gait_search.py forward --workers 8 --gens 60 --pop 24 --levels 0.8,1.0 --tag _spec > $LOG/terrain_search_forward_spec.log 2>&1
echo "TFWD specialist: $(grep -E 'TSEARCH_DONE|Traceback' $LOG/terrain_search_forward_spec.log | cut -c1-200 | tr '\n' ';')"
echo "TFWD_ALL_DONE"
