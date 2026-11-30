#!/bin/zsh
# Night chain 7: redo the LEDGE analyses on the rate-limited gaits: collect platform wander data, residual detector AUCs, event-level suspicion trade-off, overhang-by-count.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=3
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f night_gait_r7.sh > /dev/null; do sleep 25; done
echo "CHAIN7 collecting ledge data on r7 gaits $(date +%H:%M)"
python scripts/selfmodel/edge_sim_r7.py collect --episodes 400 --workers 5 > $LOG/edge_r7_collect.log 2>&1
echo "CHAIN7_RESULT collect: $(grep -v Warn $LOG/edge_r7_collect.log | tail -1)"
export EDGE_DATA=data/selfmodel/edge_wander_r7.npz
python scripts/selfmodel/edge_residual_probe.py > $LOG/edge_r7_residual.log 2>&1
echo "CHAIN7_RESULT residual probe on r7 gaits: $(grep -E 'AUC' $LOG/edge_r7_residual.log | grep -E 'A existing|B existing|C residual only' | cut -c1-120 | tr '\n' ';')"
python scripts/selfmodel/edge_suspect_curve.py > $LOG/edge_r7_suspect.log 2>&1
echo "CHAIN7_RESULT event-level (first block): $(grep -A8 'A existing features | trained with label .overhang within 0.5' $LOG/edge_r7_suspect.log | grep -E '^ +1 +0.(10|20)' | cut -c1-110 | tr '\n' ';')"
python scripts/selfmodel/edge_overhang_unsigned.py > $LOG/edge_r7_unsigned.log 2>&1
echo "CHAIN7_RESULT overhang by count: $(grep -E 'torque:|error :|both:' $LOG/edge_r7_unsigned.log | cut -c1-130 | tr '\n' ';')"
echo "CHAIN7_DONE $(date +%H:%M)"
