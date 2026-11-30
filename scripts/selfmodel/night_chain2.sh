#!/bin/zsh
# Night chain 2: wait for the gait-search queue and the probe collection, then run the probe analysis (v1), the extended-range probe collection + analysis, and the rest-posture search.
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
while pgrep -f probe_sim.py > /dev/null; do sleep 10; done
echo "CHAIN2 probes v1 collected $(date +%H:%M)"
python scripts/selfmodel/probe_analysis.py data/selfmodel/probes.pkl --tag v1 > $LOG/probe_analysis_v1.log 2>&1
echo "CHAIN2_RESULT probe analysis v1 done: $(grep -E 'probe (touch|slide|scan|wrap):' $LOG/probe_analysis_v1.log | cut -c1-120 | tr '\n' ';')"
PROBE_RANGE=ext python scripts/selfmodel/probe_sim.py collect --instances 80 --workers 5 --out data/selfmodel/probes_ext.pkl > $LOG/probes_collect_ext.log 2>&1
python scripts/selfmodel/probe_analysis.py data/selfmodel/probes_ext.pkl --tag ext > $LOG/probe_analysis_ext.log 2>&1
echo "CHAIN2_RESULT probe analysis ext done: $(grep -E 'probe (touch|slide|scan|wrap):' $LOG/probe_analysis_ext.log | cut -c1-120 | tr '\n' ';')"
while pgrep -f night_gait_r7.sh > /dev/null; do sleep 15; done
echo "CHAIN2 gait queue finished; starting rest-posture search $(date +%H:%M)"
python scripts/selfmodel/rest_posture_search.py --gens 40 --workers 8 > $LOG/rest_search.log 2>&1
echo "CHAIN2_RESULT $(grep -E 'REST_DONE|Traceback' $LOG/rest_search.log | tail -1 | cut -c1-300)"
echo "CHAIN2_DONE $(date +%H:%M)"
