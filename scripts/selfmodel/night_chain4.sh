#!/bin/zsh
# Night chain 4: after the gait search, redo the obstacle pipeline on the RATE-LIMITED gaits: collect, stage-1 detector curve, contact location.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_gait_r7.sh > /dev/null; do sleep 20; done
echo "CHAIN4 gait queue done; collecting obstacle data on r7 gaits $(date +%H:%M)"
python scripts/selfmodel/obstacle_sim_r7.py collect --layouts 40 --episodes-per-layout 12 --workers 5 > $LOG/obstacle_r7_collect.log 2>&1
echo "CHAIN4_RESULT collect: $(grep -v Warn $LOG/obstacle_r7_collect.log | tail -1)"
OBS_DATA=data/selfmodel/obstacle_wander_r7.npz python scripts/selfmodel/obstacle_suspect_curve.py > $LOG/obstacle_r7_suspect.log 2>&1
echo "CHAIN4_RESULT stage-1 on r7 gaits: $(grep 'per-tick AUC' $LOG/obstacle_r7_suspect.log | cut -c1-250)"
OBS_DATA=data/selfmodel/obstacle_wander_r7.npz python scripts/selfmodel/obstacle_locate.py > $LOG/obstacle_r7_locate.log 2>&1
echo "CHAIN4_RESULT location on r7 gaits: $(grep -E 'top-1|accuracy' $LOG/obstacle_r7_locate.log | cut -c1-200 | tr '\n' ';')"
echo "CHAIN4_DONE $(date +%H:%M)"
