# Night summary, 2026-11-30 (autonomous run; read this first)

Branch `feat/self-model-float`; everything committed locally, nothing pushed. Details and decisions: `NIGHT_LOG_2026-11-30.md`; results with numbers: `EDGE_AVOIDANCE.md` (bottom sections). Videos (git-ignored): `docs/media/edge_sensing/`.

## What was done (state at about 01:15; updated at the end of the run)
1. **Deployable gaits.** `gait_eval.evaluate_gait` got an optional `max_target_rate`; CMA-ES gait search for six objectives at n = 11 under the 7 rad/s ramp (3 seeds each, `data/rl/gait_search/r7/`). Under the ramp the OLD best forward gait walks backwards (-7.1 cm/s vs +17.9 unlimited); the new search finds forward +23.0, reverse -19.2, left +22.8 cm/s (right, turn_left, turn_right: see the log). `r7_gaits.py` turns the table into a commandable locomotion layer.
2. **Object set and exploration probes** (answer to "wrapping is one tool, not the first probe"). Six static objects, four probes (touch, slide, curl-scan, wrap), held-out instances: touch 0.57, slide 0.55, scan 0.63, wrap 0.59 six-class accuracy; touch + scan 0.69; reading the wrapped body through forward kinematics (the self-model's job) lifts wrap to 0.68 and touch + wrap to 0.70 at 5.7 s; sequential rule 0.72 at about 8.5 s. The wall is solved; small box / small cylinder / pole stay confusable. Size from wrap + FK: MAE 2.9 cm vs 4.8 baseline (coarse). Probe v1 was confounded (approach angle leaked the class) and was discarded; the fix and controls are in the log.
3. **Rest posture search.** Straight posture is blind to ledge overhang at roll 0 (twist-chain singularity). CMA-ES posture: roll-0 AUC 0.19 -> 0.68 (fresh placements), other rolls 0.91 / 0.82, tip rate 0.06 -> 0.14.
4. **Corrections to earlier statements.** The planar curl needs ALL joints the same sign (odd/even alternating = twist); with 1.4 rad per joint the body coils to R_g about 8 cm at the 0.5 N.m cap (self-collision, not torque, is the limit): my first calibration (0.7 rad, "0.29 m") was wrong. All earlier ledge / obstacle detector numbers used the old library gaits WITHOUT the 7 rad/s ramp (not deployable): being redone (chains 4 and 7).

## Later results (stage 1 redone on deployable gaits, retreat, contour, ledge escape)
5. **Deployable gait library complete**: forward +23.0, reverse -19.2, left +22.8, right -24.7 cm/s, turns +2.01 / -2.20 rad/s under 7 rad/s; runtime layer `r7_gaits.py` reproduces them (forward veers: -11.6 cm/s lateral drift with the 1 Hz parameter smoothing).
6. **Stage 1 on the deployable gaits** (obstacle and ledge): conclusions hold; obstacle per-tick AUC 0.93, 54 % flagged within 0.25 s at 0.054 false alarms per second; ledge 70 % flagged before the 2nd module at 0.18 false alarms per second (27 % of time paused). **Contact location is much weaker than first reported** (side 81 % vs 94 %, 4-sector 0.52 vs 0.70): the earlier claim was wrong for the real gaits.
7. **Learning to back away on obstacles**: success measured at the end of back-off + turn (>= 20 cm away, facing away): keep going 0 %, reverse alone 3 %, turn away 30 %, turn toward 42 %, searched (reverse 2.1 s then turn 1.0 s) 47 % (n = 40, +-15): reversing + turning beats either alone; not clearly better than the best simple baseline. First measure was flawed and replaced (see log).
8. **Contour following: negative.** 0 % circumnavigate on fresh episodes (the 18 % in the search was noise); needs continuous steering, not timed fixed-rate gaits.
9. **Ledge response and escape.** With an oracle trigger the library reverse/turn retreat does NOT save the robot (falls 98-100 %); freezing at the first overhang cuts falls from 98 % to 57 %. Searching an escape gait from rest (CMA-ES): the in-search 0.79 was selection bias; on 240 fresh placements it rescues 0.54 +- 0.07 and falls only 0.17 (library gaits 0.18-0.57 rescued, 0.39-0.73 falling): a much SAFER gait. **Conditioned on the resting roll** (known from the IMU) the escape gait rescues 0.72 / 0.77 / 0.62 at roll 0 / 120 / 240 (+-0.07) with 14-20 % falling.
10. **End-to-end ledge routine** (real detector -> freeze -> roll-conditioned escape), 100 fresh 60 s episodes: no response 99 % falls; default routine 83 %; after CMA-ES tuning of its own timings 37 % falls at 57 % of the unprotected speed. Controls: random-time escape bursts 82 % at 37 % duty but 54 % at the same 52 % duty (no sensing at all), detector + stand 61 %: at equal duty the detector is worth about 17 points (0.54 -> 0.37); most of the drop from 99 % comes from interrupting the wander often with the escape gait. Far from the plan's 5 % target; first end-to-end evidence that suspect -> escape works in the sim.

## Videos (all under docs/media/edge_sensing/, git-ignored)
ledge_routine/ledge_routine.mp4 (no response vs tuned routine), rest_test/rest_singularity.mp4, rest_test/rest_best_posture.mp4, obstacle/obstacle_suspect.mp4, probes/probes_v2ext.mp4, gaits/r7_gait_library.mp4, retreat/retreat_comparison.mp4, ledge_escape/ledge_escape_by_roll.mp4.

## Confirmatory run, ledge routine, 300 FRESH episodes per condition (`ledge_routine_confirm.py`, 95 % intervals)
| condition | fell | median time to fall | speed | responding |
|---|---|---|---|---|
| no response | 0.99 +- 0.01 | 7.7 s | 17.6 cm/s | 0 % |
| default routine | 0.83 +- 0.04 | 21.9 s | 11.9 | 35 % |
| tuned routine | 0.47 +- 0.06 | 35.5 s | 10.2 | 54 % |
| random escape bursts, same duty | 0.63 +- 0.05 | 28.2 s | 10.9 | 54 % |
| detector + stand, same time | 0.62 +- 0.05 | 28.7 s | 6.9 | 56 % |
Correction: the tuned routine's 37 % (earlier, smaller samples, tuned on those seeds) regresses to 47 % on fresh seeds; the detector's real advantage over duty-matched random bursts is about 16 points (0.47 vs 0.63, intervals do not overlap), not 17 / 32. Still far from the 5 % target.

## Confirmatory probe study (`probes_v3.pkl`, 300 instances per object, 6 objects, held-out; analysis with FK shape readout)
Single probes (6-class, chance 0.17): touch 0.65, slide 0.59, scan 0.69, wrap 0.73 (the earlier 100-instance study: 0.57 / 0.55 / 0.63 / 0.68: more training data helps every probe, order unchanged, wrap best). Combinations: touch+wrap 0.75 at 5.8 s, touch+slide 0.70, touch+scan 0.74, touch+scan+wrap 0.77 at 13.8 s, all four 0.77 at 20.8 s. Controls: approach angle alone 0.19, first 4 ticks of contact 0.58 (legitimate first-touch information). Reading: touch followed by wrap carries nearly all of the information (0.75 vs 0.77 for everything), which supports the owner's ordering (wrapping is a strong distinguisher, not needed first or every time).

Object size from the probes (805 cylinder instances, radius 2-18 cm, always-mean MAE 4.78 cm): touch 2.71 cm, wrap + FK shape 2.46, scan 2.77, touch + wrap 2.41, all four 2.49 (correlation 0.81). Roughly halves the error; touch + wrap again as good as everything. Large cylinders are the hardest (3.0-3.4 cm) since the chain cannot wrap them tightly.
