#!/bin/zsh
# Re-evaluate the mixed-ground policy with the 3.6 m episode bound (the first evaluation was inflated by episodes reaching the patch edge).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/rl/gait_blend_mixed.py eval data/rl/gait_blend/mixed1 > $LOG/gait_blend_mixed_reval.log 2>&1
echo "MIXED_REVAL_DONE"
