#!/bin/zsh
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while [ ! -f data/selfmodel/rest_search.json ]; do sleep 20; done
python scripts/selfmodel/video_rest_best.py > $LOG/video_rest_best.log 2>&1
echo "RESTVIDEO $(grep -v Warn $LOG/video_rest_best.log | tail -1)"
