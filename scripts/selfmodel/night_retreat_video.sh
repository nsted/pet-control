#!/bin/zsh
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while [ ! -f data/selfmodel/retreat_search.json ]; do sleep 20; done
python scripts/selfmodel/video_retreat.py > $LOG/video_retreat.log 2>&1
echo "RETREATVIDEO $(grep -v Warn $LOG/video_retreat.log | tail -2 | tr '\n' ' ')"
