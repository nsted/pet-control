#!/bin/zsh
# Mixed ground (flat + rugged patches) for the gait-library policy: train from the ladder's last passed policy, then evaluate against the single gaits and the oracle switches.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/rl/gait_blend_mixed.py train data/rl/gait_blend/ladder_rung12_a1 data/rl/gait_blend/mixed1 3e6 > $LOG/gait_blend_mixed.log 2>&1
python scripts/rl/gait_blend_mixed.py eval data/rl/gait_blend/mixed1 >> $LOG/gait_blend_mixed.log 2>&1
echo "MIXED_ALL_DONE"
