#!/bin/zsh
# Re-render the videos with smooth shadows (shadow map 8192, 8x multisampling now the default in petctl/sim/style.py).
cd /Users/nsted/Documents/PET/code/petctl
export PYTHONPATH=. OMP_NUM_THREADS=1
LOG=${CLAUDE_JOB_DIR:-/tmp}/tmp
for v in video_ledge_routine video_ledge_escape video_retreat video_r7_gaits video_obstacle_suspect video_edge_rest video_rest_best; do
  python scripts/selfmodel/$v.py > $LOG/rerender_$v.log 2>&1 && echo "RERENDER ok $v" || echo "RERENDER FAILED $v: $(tail -1 $LOG/rerender_$v.log | cut -c1-150)"
done
echo "RERENDER_DONE"
