#!/bin/zsh
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/selfmodel/retreat_search.py search --gens 15 --pop 10 --workers 5 > $LOG/retreat_search_v3.log 2>&1
echo "RETREAT3 $(grep -E 'RETREAT_DONE|Traceback' $LOG/retreat_search_v3.log | tail -1 | cut -c1-420)"
python scripts/selfmodel/video_retreat.py > $LOG/video_retreat.log 2>&1
echo "RETREAT3_VIDEO $(grep -v Warn $LOG/video_retreat.log | tail -2 | tr '\n' ' ')"
