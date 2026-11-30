# Night summary, 2026-11-30 (autonomous run; read this first)

Branch `feat/self-model-float`; everything committed locally, nothing pushed. Details and decisions: `NIGHT_LOG_2026-11-30.md`; results with numbers: `EDGE_AVOIDANCE.md` (bottom sections). Videos (git-ignored): `docs/media/edge_sensing/`.

## What was done (state at about 01:15; updated at the end of the run)
1. **Deployable gaits.** `gait_eval.evaluate_gait` got an optional `max_target_rate`; CMA-ES gait search for six objectives at n = 11 under the 7 rad/s ramp (3 seeds each, `data/rl/gait_search/r7/`). Under the ramp the OLD best forward gait walks backwards (-7.1 cm/s vs +17.9 unlimited); the new search finds forward +23.0, reverse -19.2, left +22.8 cm/s (right, turn_left, turn_right: see the log). `r7_gaits.py` turns the table into a commandable locomotion layer.
2. **Object set and exploration probes** (answer to "wrapping is one tool, not the first probe"). Six static objects, four probes (touch, slide, curl-scan, wrap), held-out instances: touch 0.57, slide 0.55, scan 0.63, wrap 0.59 six-class accuracy; touch + scan 0.69; reading the wrapped body through forward kinematics (the self-model's job) lifts wrap to 0.68 and touch + wrap to 0.70 at 5.7 s; sequential rule 0.72 at about 8.5 s. The wall is solved; small box / small cylinder / pole stay confusable. Size from wrap + FK: MAE 2.9 cm vs 4.8 baseline (coarse). Probe v1 was confounded (approach angle leaked the class) and was discarded; the fix and controls are in the log.
3. **Rest posture search.** Straight posture is blind to ledge overhang at roll 0 (twist-chain singularity). CMA-ES posture: roll-0 AUC 0.19 -> 0.68 (fresh placements), other rolls 0.91 / 0.82, tip rate 0.06 -> 0.14.
4. **Corrections to earlier statements.** The planar curl needs ALL joints the same sign (odd/even alternating = twist); with 1.4 rad per joint the body coils to R_g about 8 cm at the 0.5 N.m cap (self-collision, not torque, is the limit): my first calibration (0.7 rad, "0.29 m") was wrong. All earlier ledge / obstacle detector numbers used the old library gaits WITHOUT the 7 rad/s ramp (not deployable): being redone (chains 4 and 7).

## Still running / queued at the time of writing
Gait queue (right, turn_left, turn_right) -> chain 4 (obstacle detector + localisation on r7 gaits), chain 7 (ledge detector, event-level curve, overhang by count on r7 gaits) -> chain 5 (retreat search: learned back-away) -> chain 6 (contour following / circumnavigation). Results land in the logs and are appended to `EDGE_AVOIDANCE.md`.

## Videos
- `edge_sensing/rest_test/rest_singularity.mp4` (rigid beam over the ledge at roll 0 vs droop at roll 120)
- `edge_sensing/rest_test/rest_best_posture.mp4` (searched rest posture at the ledge, three rolls)
- `edge_sensing/obstacle/obstacle_suspect.mp4` (in-gait obstacle detector on a held-out arena; old gaits)
- `edge_sensing/probes/probes_v2ext.mp4` (exploration probes on the six objects)
