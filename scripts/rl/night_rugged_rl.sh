#!/bin/zsh
# Start the rugged-terrain RL ladder when the touch-only contour run has written its final line (no process-name matching).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=scripts/rl:. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
until grep -q "TOUCH_DONE FRESH blind" $LOG/contour_rnn3.log 2>/dev/null; do sleep 30; done
python scripts/rl/rugged_rl.py ladder > $LOG/rugged_rl.log 2>&1
echo "RUGRL: $(grep -E 'LIMIT|RUGRL_DONE|Traceback' $LOG/rugged_rl.log | cut -c1-300 | tr '\n' ';')"
