#!/bin/zsh
# Night chain 6: contour following (circumnavigation) on the rate-limited gaits, after the earlier chains.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_gait_r7.sh > /dev/null || pgrep -f night_chain3.sh > /dev/null || pgrep -f night_chain4.sh > /dev/null || pgrep -f night_chain5.sh > /dev/null; do sleep 25; done
echo "CHAIN6 starting contour following $(date +%H:%M)"
python scripts/selfmodel/contour_follow.py search --gens 20 --workers 8 > $LOG/contour_follow.log 2>&1
echo "CHAIN6_RESULT $(grep -E 'CONTOUR hand|CONTOUR_DONE|Traceback' $LOG/contour_follow.log | cut -c1-200 | tr '\n' ';')"
echo "CHAIN6_DONE $(date +%H:%M)"
