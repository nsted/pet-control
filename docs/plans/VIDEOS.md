# Video index (every run gets a video of its best output; rule in CLAUDE.md > Preferences)

Videos live under `docs/media/` (git-ignored, never committed). Add a row when a run ends. Status: OK = rendered and checked; TODO = to render; n/a = no behaviour to show (state why).

| Run / trial | Video | Script | Status |
|---|---|---|---|
| Self-model SSL, float sim (babbling, estimates, identification, structure) | docs/media/self_model/float_v1, float_v2/ | scripts/selfmodel/video_*.py | OK (earlier session) |
| Gait library under the 7 rad/s ramp (incl. curve gaits) | docs/media/edge_sensing/gaits/r7_gait_library.mp4 | video_r7_gaits.py | OK |
| Rest posture (straight vs searched) | docs/media/edge_sensing/rest_test/rest_singularity.mp4, rest_best_posture.mp4 | video_edge_rest.py, video_rest_best.py | OK |
| Obstacle detector in the wander | docs/media/edge_sensing/obstacle/obstacle_suspect.mp4 | video_obstacle_suspect.py | OK |
| Learning to back away (retreat) | docs/media/edge_sensing/retreat/retreat_comparison.mp4 | video_retreat.py | OK |
| Ledge escape gaits by roll | docs/media/edge_sensing/ledge_escape/ledge_escape_by_roll.mp4 | video_ledge_escape.py | OK |
| Ledge routine (no response vs tuned) | docs/media/edge_sensing/ledge_routine/ledge_routine.mp4 | video_ledge_routine.py | OK |
| Exploration probes (corrected start; near-chance result) | docs/media/edge_sensing/probes/probes_fixed.mp4 | video_probes.py | OK (probes_test / probes_v2ext are obsolete: overlapping start) |
| Contour following (learned recurrent policy vs hand-built) | docs/media/edge_sensing/contour/contour_following.mp4 | video_contour.py | RETRACTED (the policy used a world-frame heading signal; see EDGE_AVOIDANCE.md CORRECTION); to be re-rendered with the touch-only policy |
| Terrain: library on rolling hills (baseline) | docs/media/edge_sensing/terrain/terrain_baseline.mp4 | video_terrain_baseline.py | OK |
| Terrain: sensed gait switch on a mixed arena | docs/media/edge_sensing/terrain/terrain_switch.mp4 | video_terrain_switch.py | OK |
| Terrain: rolling-hill specialists vs library (four gaits) | docs/media/edge_sensing/terrain/terrain_rolling.mp4 | video_terrain_families.py rolling | OK (80 s) |
| Terrain: dune specialists vs library (four gaits) | docs/media/edge_sensing/terrain/terrain_dunes.mp4 | video_terrain_families.py dunes | OK (80 s) |
| Terrain: rugged curriculum gaits vs library (forward, right) | docs/media/edge_sensing/terrain/terrain_rugged.mp4 | video_terrain_rugged.py | OK |
| Terrain: rugged curriculum, left and reverse | docs/media/edge_sensing/terrain/terrain_rugged_lr.mp4 | video_terrain_families.py rugged_lr | OK (40 s) |
| Step climbing, periodic gait ladders (up to 5 cm; down to 15 cm) | docs/media/edge_sensing/steps/step_climbing.mp4 | video_steps.py | OK |
| Step climbing STRATEGY (approach, feel, hoist, pull) | docs/media/edge_sensing/steps/step_strategy.mp4 | video_step_strategy.py | OK (best run = the last passed rung at 1 / 2 / 3 cm; shows the 3 cm failure) |
| Slither-only search vs library vs curriculum gait | docs/media/edge_sensing/terrain/slither_vs_library.mp4 | video_slither.py | OK (36 s, one rugged 6 cm terrain: library, curriculum gait, pure slither; slither parameters rounded to 2 decimals as printed) |
| Pause-and-probe ledge routine, joint escape-gait optimisation, more-seeds gaits, detector on 3x data | (negative controls: the ledge routine video is the best candidate shown) | n/a | n/a |
| Rolling gaits (roll_travel search under the 7 rad/s ramp) on flat and rugged 8 cm, vs the curriculum forward gait | docs/media/edge_sensing/terrain/rolling_gaits.mp4 | video_rolling.py | OK (54 s, seeds 0 and 1; re-render with seed 2 and the best seed when the evaluation is done) |
| Touch-only contour following (contour_rnn3) and its blind control | docs/media/edge_sensing/contour/contour_touch_only.mp4 | video_contour_touch.py | OK (180 s: best of 12 starts on 6 / 12 / 18 cm cylinders, then the same policy with all sensors zeroed on the 12 cm start). Shows mostly sideways circling with sparse contact: weak evidence of touch following (28 % vs 7 % laps with vs without sensors) |
| RL policy over a gait library + residual on all-rugged terrain, vs the best single gait | docs/media/rugged_rl/gait_blend_policy.mp4 | scripts/rl/video_gait_blend.py | OK (48 s, one terrain, relief 4 cm and 8 cm; policy 131 / 51 cm vs best single gait 87 / 44 cm by 11.6 s) |
| Pure-RL ladder (collapsed to standing still) | (negative result; the stabilised run's best output is a stationary policy) | n/a | n/a |
| Gait-library + residual policy after the amplitude ladder (12 cm policy) vs the best single gait | docs/media/rugged_rl/gait_blend_ladder.mp4 | scripts/rl/video_gait_blend.py RUN OUT 6:1,12:2 | OK (48 s, one terrain each at 6 and 12 cm: policy 67 / 73 cm vs best single 48 / 66 cm by 11.6 s) |
| Gait-library + residual policy on MIXED ground (flat + rugged patches) vs the best single gait | docs/media/rugged_rl/gait_blend_mixed.mp4 | scripts/rl/video_gait_blend.py (BLEND_MIXED=1) RUN OUT 6:3,10:3 | OK (48 s, one terrain each at 6 / 10 cm: policy 283 / 267 cm vs best single 134 / 118 cm by 11.6 s; the first clip runs near the patch edge, the evaluation table uses a 3.6 m bound) |

