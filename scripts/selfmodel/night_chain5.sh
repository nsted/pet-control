#!/bin/zsh
# Night chain 5: after chain 4 (and the gait queue), the retreat search on the rate-limited gaits.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_gait_r7.sh > /dev/null || pgrep -f night_chain4.sh > /dev/null || pgrep -f night_chain3.sh > /dev/null; do sleep 20; done
echo "CHAIN5 starting retreat search $(date +%H:%M)"
python scripts/selfmodel/retreat_search.py search --gens 25 --workers 8 > $LOG/retreat_search.log 2>&1
echo "CHAIN5_RESULT $(grep -E 'RETREAT_DONE|Traceback' $LOG/retreat_search.log | tail -1 | cut -c1-400)"
echo "CHAIN5_DONE $(date +%H:%M)"
