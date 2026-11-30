#!/bin/zsh
# Night chain 3 (replaces chain 2 after the approach-angle leakage fix): probes v2 (equal approach angles), analysis; extended-curl probes, analysis; probe video; rest-posture search (after the gait queue).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=.
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
python scripts/selfmodel/probe_sim.py collect --instances 80 --workers 5 --out data/selfmodel/probes_v2.pkl > $LOG/probes_collect_v2.log 2>&1
python scripts/selfmodel/probe_analysis.py data/selfmodel/probes_v2.pkl --tag v2 > $LOG/probe_analysis_v2.log 2>&1
echo "CHAIN3_RESULT probes v2 (short curl range): $(grep -E 'LEAKAGE|probe (touch|slide|scan|wrap):' $LOG/probe_analysis_v2.log | cut -c1-130 | tr '\n' ';')"
PROBE_RANGE=ext python scripts/selfmodel/probe_sim.py collect --instances 80 --workers 5 --out data/selfmodel/probes_v2ext.pkl > $LOG/probes_collect_v2ext.log 2>&1
PROBE_RANGE=ext python scripts/selfmodel/probe_analysis.py data/selfmodel/probes_v2ext.pkl --tag v2ext > $LOG/probe_analysis_v2ext.log 2>&1
echo "CHAIN3_RESULT probes v2ext (extended curl range): $(grep -E 'LEAKAGE|probe (touch|slide|scan|wrap):' $LOG/probe_analysis_v2ext.log | cut -c1-130 | tr '\n' ';')"
python scripts/selfmodel/video_probes.py v2ext > $LOG/video_probes.log 2>&1
echo "CHAIN3_VIDEO $(tail -1 $LOG/video_probes.log)"
while pgrep -f night_gait_r7.sh > /dev/null; do sleep 15; done
echo "CHAIN3 gait queue finished; starting rest-posture search $(date +%H:%M)"
python scripts/selfmodel/rest_posture_search.py --gens 40 --workers 8 > $LOG/rest_search.log 2>&1
echo "CHAIN3_RESULT $(grep -E 'REST_DONE|Traceback' $LOG/rest_search.log | tail -1 | cut -c1-300)"
echo "CHAIN3_DONE $(date +%H:%M)"
