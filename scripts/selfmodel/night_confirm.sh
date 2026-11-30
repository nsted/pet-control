#!/bin/zsh
# Night chain: confirmatory runs (larger samples) for the headline results.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=2
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f contour_follow_arc.py > /dev/null; do sleep 20; done
python scripts/selfmodel/ledge_routine_confirm.py > $LOG/ledge_routine_confirm.log 2>&1
echo "CONFIRMDONE routine: $(grep CONFIRM $LOG/ledge_routine_confirm.log | cut -c1-200 | tr '\n' ';')"
python scripts/selfmodel/probe_sim.py collect --instances 300 --workers 8 --out data/selfmodel/probes_v3.pkl > $LOG/probes_collect_v3.log 2>&1
python scripts/selfmodel/probe_analysis.py data/selfmodel/probes_v3.pkl --fk --tag v3_fk > $LOG/probe_analysis_v3.log 2>&1
echo "CONFIRMDONE probes: $(grep -E 'CONTROL|=== probe|threshold 0.50' $LOG/probe_analysis_v3.log | cut -c1-170 | tr '\n' ';')"
python scripts/selfmodel/probe_size.py data/selfmodel/probes_v3.pkl > $LOG/probe_size_v3.log 2>&1
echo "CONFIRMDONE size: $(grep -E 'MAE' $LOG/probe_size_v3.log | cut -c1-150 | tr '\n' ';')"
