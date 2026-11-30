#!/bin/zsh
# Rerun everything that depended on the (wrong) start pose where the robot head began inside the object (root frame is 9.5 cm behind the head).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=2
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/selfmodel/contour_trace.py > $LOG/contour_trace_fixed.log 2>&1
echo "FIX trace: $(grep -v Warn $LOG/contour_trace_fixed.log | cut -c1-200 | tr '\n' ';')"
python scripts/selfmodel/contour_follow_arc.py hand --workers 8 > $LOG/contour_arc_hand_fixed.log 2>&1
echo "FIX arc hand: $(grep ARCFOLLOW $LOG/contour_arc_hand_fixed.log | cut -c1-150 | tr '\n' ';')"
python scripts/selfmodel/probe_sim.py collect --instances 300 --workers 8 --out data/selfmodel/probes_v4.pkl > $LOG/probes_collect_v4.log 2>&1
echo "FIX probes collected: $(tail -2 $LOG/probes_collect_v4.log | cut -c1-200 | tr '\n' ';')"
python scripts/selfmodel/probe_analysis.py data/selfmodel/probes_v4.pkl --fk --tag v4_fk > $LOG/probe_analysis_v4.log 2>&1
echo "FIX probes: $(grep -E 'CONTROL|=== probe|touch\+wrap|touch\+scan\+wrap|slide\+scan\+wrap' $LOG/probe_analysis_v4.log | cut -c1-170 | tr '\n' ';')"
python scripts/selfmodel/probe_size.py data/selfmodel/probes_v4.pkl > $LOG/probe_size_v4.log 2>&1
echo "FIX size: $(grep -E 'MAE' $LOG/probe_size_v4.log | cut -c1-120 | tr '\n' ';')"
python scripts/selfmodel/contour_rnn2.py --gens 120 > $LOG/contour_rnn2_fixed.log 2>&1
echo "FIX rnn: $(grep -E 'RNNFOLLOW_DONE|gen 120/' $LOG/contour_rnn2_fixed.log | cut -c1-200 | tr '\n' ';')"
