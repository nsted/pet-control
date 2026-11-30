#!/bin/zsh
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_gait_r7b.sh > /dev/null; do sleep 20; done
python scripts/selfmodel/contour_follow_arc.py search --gens 20 --workers 8 > $LOG/contour_follow_arc.log 2>&1
echo "ARCFOLLOW $(grep -E 'ARCFOLLOW hand|ARCFOLLOW_DONE|Traceback' $LOG/contour_follow_arc.log | cut -c1-230 | tr '\n' ';')"
