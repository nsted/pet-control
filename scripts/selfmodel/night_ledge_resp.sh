#!/bin/zsh
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f "ledge_retreat.py --extra" > /dev/null; do sleep 15; done
python scripts/selfmodel/ledge_retreat.py > $LOG/ledge_retreat_resp.log 2>&1
python scripts/selfmodel/ledge_retreat.py --extra > $LOG/ledge_retreat_extra_resp.log 2>&1
echo "LEDGERESP done $(grep -h 'LEDGE-RESP' $LOG/ledge_retreat_resp.log $LOG/ledge_retreat_extra_resp.log | cut -c1-210 | tr '\n' ';')"
