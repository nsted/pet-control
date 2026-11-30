#!/bin/zsh
# Night chain: more wander data -> detector trained on ~3x more episodes -> ledge routine confirmatory (300 fresh episodes, same seeds as ledge_routine_confirm.py).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=2
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
export LEDGE_DATA=data/selfmodel/edge_wander_r7_1200.npz LEDGE_NTR=1000 CONFIRM_ONLY=detector
python scripts/selfmodel/ledge_routine_confirm.py > $LOG/ledge_routine_confirm_1200.log 2>&1
echo "DETMORE routine: $(grep -E 'ROUTINE detector|CONFIRM ' $LOG/ledge_routine_confirm_1200.log | cut -c1-210 | tr '\n' ';')"
