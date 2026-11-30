# Rough-terrain gaits (hills and valleys, no large flat sections)

Owner request 2026-11-30 (after the contour-following run finishes): augment the gaits to handle difficult settings, including rough terrain such as hills and valleys without large flat sections.
Terrain generator: `petctl/sim/terrain.py` (`generate_terrain(level, seed, rolling=True)`: signed three-octave relief, slopes up to 20 deg x level, peak +-9 cm x level, only the 0.45 m start disk flat;
also ridges, rings, dunes). Deployable limits as before (7 rad/s joint-target ramp, 0.5 N.m cap, n = 11). Gaits stay scaffolding (search), see `docs/PET_PURPOSE.md`; the sensing-and-selection step is where
action-perception inseparability comes in.

## Stages
- [x] 0. Baseline (done 09:50): the r7 library on rolling terrain at levels 0 / 0.35 / 0.7 / 1.0 (`scripts/selfmodel/terrain_baseline.py`, 12 unseen terrains per level). Flipping is not a failure (rolling gaits flip by design): read speed and stuck rate.
- [x] 1. Terrain-robust gaits (done 11:15: sidesteps +40-70 %, forward specialist +44 % on steep hills, reverse already robust): CMA-ES per objective (forward, reverse, left, right; turns first if the baseline shows they degrade) on a mixture of rolling terrains (levels 0.5 / 0.8 / 1.0, fresh terrains each generation, warm start from the library), score = mean speed along the heading with a stuck penalty; compare with the library on 24 fresh terrains per level (`scripts/selfmodel/terrain_gait_search.py`).
- [ ] 2. Harder families beyond hills and valleys: dunes (loose sand, low friction), ridge rings, mixed friction tiles; same search, same fresh-terrain protocol.
- [~] 3. Sensing and selection (forward done: sensed switch matches the oracle; sidesteps and command following open): proprioceptive roughness / tilt features (IMU gravity direction, torque variance, tracking error) decide between the flat gait and the terrain gait; end-to-end measure on mixed arenas (flat patches + hills).
- [ ] 4. Integrate into the runtime layer (`R7Gaits`: terrain variants and a selector) and the videos.

## Stage 0 result (12 unseen terrains per level, 14 s, mean speed along the gait direction; level 0 = flat)
| gait | L0.00 | L0.35 | L0.70 | L1.00 |
|---|---|---|---|---|
| forward | 20.8 cm/s | 17.4 | 14.6 | 7.5 |
| reverse | 18.6 | 16.8 | 12.6 | 12.0 |
| sidestep left | 21.1 | 16.6 | 11.2 (8 % stuck) | 6.9 |
| sidestep right | 24.4 | 20.6 | 15.6 (17 % stuck) | 11.5 (8 % stuck) |
| turn left | 1.9 rad/s | 1.8 | 1.8 | 1.8 |
| turn right | 2.1 | 2.1 | 2.1 | 2.1 |
Reading: the translating gaits lose about 30 % of their speed at level 0.7 and 40-65 % at level 1.0 (forward and sidestep left worst: 7.5 and 6.9 cm/s); a few episodes get stuck; the turning gaits are unaffected (the body pivots about itself, so relief matters little). Flip fractions rise with level (forward 0 -> 100 %) but flipping is not a failure here. Stage 1 therefore targets forward, reverse, left and right. Stage 1 starts when the contour-following run finishes (owner request: after it).

## Design decision (2026-11-30, owner asked: train gait switching on difficult terrain, and/or develop distinct gaits for it?)
Do both, in this order, and let a measurement decide how much switching is worth building:
1. Distinct terrain gaits first (stage 1). Switching can only choose among what the library offers, and the baseline shows the flat-tuned gaits lose 30-65 % of their speed on hills. Search two variants per direction: a ROBUST one (scored on the mix of levels 0.5 / 0.8 / 1.0 and flat) and a SPECIALIST (level 1.0 only).
2. Decision rule for switching: if a specialist beats the library at level 1.0 by more than about 30 % but loses more than about 15 % on flat ground, a switch is worth training; if one robust gait recovers most of the gap, a switch adds little and a single gait is simpler.
3. Then train the switch (stage 3) on MIXED arenas (flat patches, gentle hills, steep hills), because that is where the best gait changes along one episode. It is the model-free-RL layer of the plan in PET_PURPOSE.md (primitives scaffolded into a network that blends them) and the action-perception part: observations are proprioceptive only (IMU gravity direction, joint-torque statistics, tracking error, recent speed), actions are the choice of / blend between library gaits (including a "get unstuck" gait: sidesteps get stuck in 8-17 % of hill episodes). Reward = progress along the commanded direction, with the stuck and energy terms; baselines = best fixed gait, oracle selection (true local slope). Compare on held-out terrains.
Why not RL first: the earlier pure-RL runs collapsed onto variations of one gait; the search gaits are the good part. A small switching policy over good primitives is the version of RL that avoids that.

## Stage 1, forward gait, first search (25 generations x 16 candidates x 6 terrains, mix of levels 0.5 / 0.8 / 1.0, sigma 0.07 warm start; old selection code = the per-generation maximum, a lucky draw; fresh test: 36 unseen terrains per level)
| level | library | searched |
|---|---|---|
| 0.0 (flat) | 20.8 cm/s | 11.6 |
| 0.5 | 14.7 | 13.6 |
| 0.8 | 10.0 | 12.2 |
| 1.0 | 7.2 | 8.7 |
Reading: the terrain-trained forward gait is +20 % at levels 0.8 / 1.0 and -44 % on flat ground (-8 % at 0.5): a real trade-off (so a switch is worth having), but the hill gain is small (below the 30 % bar of the decision rule) and 7-9 cm/s is still far from the flat speed. Next: a longer and wider search (more generations, larger population, hill levels only = SPECIALIST) with the common-terrain selection now in the script; if the CPG parametrisation itself limits the hill speed, widen the gait family (e.g. per-joint offsets / a slow-wave variant).

## Stage 1 results for left, right, reverse (25 generations x 16 candidates x 6 terrains; winner chosen on 24 common terrains among the library, the final mean and the 5 best candidates; fresh test 36 unseen terrains per level; cm/s, (stuck-or-backwards fraction))
| gait | level | library | searched |
|---|---|---|---|
| sidestep left | 0.0 / 0.5 / 0.8 / 1.0 | 21.1 / 13.4 (0.06) / 8.4 (0.14) / 6.1 (0.25) | 16.2 / 14.8 (0) / 11.8 (0.03) / 10.5 (0.06) |
| sidestep right | 0.0 / 0.5 / 0.8 / 1.0 | 24.4 / 19.4 / 10.8 (0.17) / 8.8 (0.25) | 18.0 / 16.8 / 15.2 (0) / 13.6 (0) |
| reverse | 0.0 / 0.5 / 0.8 / 1.0 | 18.6 / 15.0 / 13.0 / 10.7 (0.03) | 16.2 / 14.3 / 12.2 (0.03) / 9.2 (0.08) |
Reading: the sidesteps gain +40-70 % on the steep hills (level 0.8-1.0) and the 17-25 % stuck episodes disappear, at -23 to -26 % on flat ground: the trade-off that makes a switch worthwhile (decision rule met for left and right). Reverse is already robust (10.7 cm/s at level 1.0, the search finds nothing better): no terrain variant needed. Forward (old selection code) +20 % on hills / -44 % flat: rerun below with the corrected selection, mixed levels and hills-only (specialist).

## Forward gait, corrected selection, robust (40 generations x 20 candidates, mixed levels): fresh 36 terrains per level
library 20.8 / 14.7 / 10.0 / 7.2 cm/s at levels 0 / 0.5 / 0.8 / 1.0, searched 14.7 / 15.4 / 12.3 / 9.5 (flat -29 %, level 1.0 +32 %, none stuck in either).

## Gait switching on mixed terrain, first oracle test (`terrain_switch.py`, flat patches and full-relief hills, 24 s forward walking through the runtime layer, n = 24 arenas, robust forward gait as the hill gait; +- = standard error)
library fixed 8.4 +- 1.0 cm/s, hill gait fixed 6.9 +- 0.9, ORACLE switch (true patch mask at the body centre) 10.0 +- 1.0. The upper bound of a switch is +19 % over the library gait here (within about 1.2 standard errors at n = 24): not yet a convincing case; rerun at n = 96 with the specialist gait, and read the arena speeds with care (the runtime layer with 1 Hz parameter smoothing is slower than the open-loop evaluation: library 8.4 here vs about 13 expected from the per-level numbers).

## Forward specialist (hills only, levels 0.8 / 1.0; 60 generations x 24 candidates; fresh 36 terrains per level)
library 20.8 / 14.7 / 10.0 / 7.2 cm/s at levels 0 / 0.5 / 0.8 / 1.0, specialist 16.9 / 15.6 / 13.8 / 10.4 (flat -19 %, level 0.8 +38 %, level 1.0 +44 %, none stuck). Better than the mixed-level (robust) gait at every level. File: data/selfmodel/terrain_gait_forward_spec.json.

## Gait switching on mixed terrain, n = 96 arenas (specialist as the hill gait)
library fixed 8.5 +- 0.5 cm/s, specialist fixed 7.8 +- 0.4, ORACLE switch 10.8 +- 0.5 (+27 % over the library, +38 % over the specialist; neither fixed gait is best, because the specialist loses on flat patches and the library on hills). Decision rule met: a switch is worth building. Next: can proprioception tell hill from flat (terrain sensor from IMU / torque / tracking-error features), then the sensed switch, then a learned (RL) switch.

## Terrain sensing and the SENSED gait switch (`terrain_sense.py`; proprioception only: joint torque, tracking error, joint velocity, IMU gravity direction, gyro, CPG phase, running gait, 0.5 s window statistics)
Sensor (MLP, trained on 96 mixed arenas with random gait switching, tested on 24 held-out arenas): per-tick AUC 0.835, 0.881 after 0.5 s smoothing (hill share of ticks 0.47). Switch rule: smoothed probability, hill gait above 0.6, library gait below 0.4. 96 arenas, 24 s forward walking through the runtime layer:
| policy | speed along the heading | hill gait used |
|---|---|---|
| library fixed | 8.5 +- 0.5 cm/s | 0 % |
| specialist fixed | 7.8 +- 0.4 | 100 % |
| ORACLE switch (true patch mask) | 10.8 +- 0.5 | 58 % |
| SENSED switch | 11.1 +- 0.4 | 60 % |
The proprioceptive switch matches the oracle (+31 % over the library gait, +42 % over the specialist) without any privileged terrain information: a first working example of action-perception coupling for gait selection. Since a simple threshold rule on the sensor already reaches the oracle, an RL-trained switch has little to add for forward walking on this terrain family; where RL could add value is the command-following case (several directions, turns, sticking) and harder terrain (dunes, ridges, loose sand). Next: sidestep variants in the same switch, a command-following test, dunes / ridges, a video.

Per-arena spread of the sensed switch (24 of the 96 arenas, seeds 40000 + 7k): the switch beats the library gait in 16 arenas and loses in 8 (worst -5.5 cm/s, best +11.4); the mean gain is real but individual arenas vary a lot, and the hill estimate sometimes lags the true terrain (false alarms after leaving hills). Video: `docs/media/edge_sensing/terrain/terrain_switch.mp4` (arena 40091, a typical case: library +242 cm vs sensed switch +290 cm in 24 s, with the live estimate in the caption). Sensor weights: data/selfmodel/terrain_sensor_spec.pt.

## Stage 2 baseline: the library on harder terrain families (12 unseen terrains per level; cm/s; levels 0 / 0.35 / 0.7 / 1.0)
| family | forward | reverse | sidestep left | sidestep right |
|---|---|---|---|---|
| dunes (loose low-friction sand, asymmetric ripples) | 20.8 / 5.2 / 3.4 / 3.5 | 18.6 / 12.1 / 7.0 / 4.3 | 21.1 / 9.7 / 4.8 / 2.7 | 24.4 / 12.2 / 5.9 / 4.5 |
| ridges (finite sawtooth ridges on rolling hills) | 20.8 / 14.0 / 10.2 / 6.4 | 18.6 / 13.4 / 7.0 / 4.9 | 21.1 / 14.6 / 9.3 / 6.4 | 24.4 / 18.5 / 6.5 / 5.2 |
Turns are unaffected in both (1.8-2.1 rad/s). Dunes are the hardest family: all four translating gaits collapse to 3-5 cm/s at the hardest levels, forward already at the mildest level (5.2 cm/s at 0.35). Dune-specialist searches (40 generations x 20 candidates, mixed levels 0.35 / 0.7 / 1.0) for all four gaits are running (`night_dunes.sh`, results data/selfmodel/terrain_gait_<gait>_dunes.json).

## Owner: "That terrain is not nearly difficult enough" (2026-11-30 12:00): rugged terrain and an adaptive curriculum
Request: many consecutive hills, valleys and flats within a square metre, height and depth raised gradually as the robot proves itself. The earlier rolling terrain (features 0.3-1.5 m, +-9 cm, only slopes up to 20 deg) is now regarded as the EASY family.
- New generator `petctl/sim/terrain.py: generate_rugged(amp_m, seed, flat_frac)`: three octaves with feature sizes 0.20 / 0.32 / 0.50 m, a dead zone flattening 30 % of the relief (flat sections between hills and valleys), 99.5th-percentile relief = amp_m (up to 18 cm), uniform friction; slopes (99.5th percentile): about 25 deg at 4 cm, 43 deg at 8 cm, 59 deg at 14 cm. Separate from `generate_terrain` (earlier results unchanged).
- Library forward gait on it (cm/s; flat 20.8): 2 cm about 7, 6 cm about 3, 10 cm about 2, 14 cm about 2.5. The terrain is now genuinely hard from the first rung.
- Curriculum `scripts/selfmodel/terrain_curriculum.py`: ladder A = 2, 3, 4, 5, 6, 8, 10, 12, 14 cm; PROVE (24 fresh terrains: speed >= 30 % of the library's flat speed, < 15 % stuck, the bar set after the baseline) before advancing; otherwise LEARN (CMA-ES warm-started from the current gait, 2/3 current-amplitude and 1/3 previous-amplitude terrains for retention, up to 2 x 30 generations); the ladder stops where the gait cannot pass (the limit). Chain: `night_curriculum.sh` (forward, left, right, reverse), after the dune searches.

## Dune-specialist gaits (40 generations x 20 candidates, mixed dune levels 0.35 / 0.7 / 1.0; fresh 36 unseen terrains per level; cm/s at levels 0 / 0.35 / 0.7 / 1.0)
| gait | library | dune specialist |
|---|---|---|
| forward | 20.8 / 5.8 / 3.8 / 3.7 | 8.5 / 8.4 / 5.7 / 5.3 |
| reverse | 18.6 / 11.5 / 5.9 / 3.3 | 6.1 / 12.4 / 9.1 / 6.2 |
| sidestep left | 21.1 / 8.7 / 5.0 / 2.4 | 10.7 / 10.5 / 7.0 / 5.6 |
| sidestep right | 24.4 / 13.2 / 6.3 / 3.5 | 19.0 / 16.5 / 11.8 / 7.1 |
Reading: on loose sand the specialists roughly double the hardest-level speed (forward +43 %, reverse +88 %, left +133 %, right +103 %) and remove the stuck episodes (up to 14 % for the library), but 5-7 cm/s on the hardest sand is still far from the flat 20 cm/s, and flat-ground speed halves for forward / reverse / left (right keeps 78 %). So on sand too, a sensed switch between flat and sand gaits would pay; the gait family (periodic CPG) probably limits sand speed. Files: data/selfmodel/terrain_gait_<gait>_dunes.json.

## Rugged-terrain curriculum, forward gait (ladder 2-14 cm; pass = 30 % of the flat library speed = 6.2 cm/s and < 15 % stuck; 24 fresh terrains per stage; 12:10-12:40)
Ladder trace: 2 cm needed one learning attempt (library 6.0 -> 7.1), 3 cm passed as is, 4 cm needed two attempts (5.6 -> 9.7), 5 / 6 / 8 cm passed as is (7.2 / 7.5 / 6.3), 10 cm needed two attempts (5.3 -> 6.5), 12 cm failed twice (5.7, 5.4; 5.7 and 0 stuck: a soft limit just under the bar). Final comparison on 24 fresh terrains per amplitude (cm/s, stuck fraction), the forward library gait versus the ladder gait:
| A | library | ladder gait |
|---|---|---|
| 0 (flat) | 20.8 (0) | 10.9 (0) |
| 2 cm | 6.4 (0) | 10.4 (0) |
| 3 cm | 4.9 (0.04) | 8.7 (0) |
| 4 cm | 4.0 (0) | 8.7 (0) |
| 5 cm | 4.0 (0.08) | 7.2 (0) |
| 6 cm | 4.1 (0.04) | 6.6 (0) |
| 8 cm | 3.6 (0.25) | 6.0 (0) |
| 10 cm | 3.2 (0.21) | 6.1 (0.04) |
| 12 cm | 2.8 (0.42) | 5.8 (0) |
Reading: the ladder gait is 1.6-2x faster than the library on every rugged amplitude and never gets stuck (the library is stuck in 25-42 % of episodes from 8 cm), but halves the flat-ground speed (10.9 vs 20.8): the same trade-off as on the earlier families, so the sensed switch (stage 3) should pay again. The speed drifts down slowly with amplitude (10.4 -> 5.8 cm/s from 2 to 12 cm): the periodic CPG is a family that degrades gracefully but cannot adapt. Left, right and reverse follow; then the step ladders. File: data/selfmodel/terrain_curriculum_forward.json.

## Rugged-terrain curriculum, left / right / reverse (same protocol; ladder limits: forward 12 cm, left 6 cm, right 8 cm, reverse 10 cm; fresh 24 terrains per amplitude; cm/s, stuck fraction in brackets)
| A | left library | left ladder | right library | right ladder | reverse library | reverse ladder |
|---|---|---|---|---|---|---|
| 0 | 21.1 (0) | 12.3 (0) | 24.4 (0) | 4.9 (0) | 18.6 (0) | 4.7 (0) |
| 2 cm | 10.3 (0) | 10.2 (0) | 12.5 (0) | 7.5 (0) | 11.8 (0.04) | 7.9 (0) |
| 3 cm | 6.6 (0.04) | 9.4 (0) | 10.5 (0) | 7.3 (0) | 9.5 (0.04) | 8.0 (0) |
| 4 cm | 5.2 (0.08) | 8.1 (0) | 8.5 (0.08) | 8.0 (0) | 7.8 (0.12) | 8.0 (0) |
| 5 cm | 4.3 (0.17) | 7.1 (0) | 7.0 (0.08) | 8.2 (0) | 5.4 (0.04) | 6.9 (0) |
| 6 cm | 3.1 (0.25) | 5.2 (0) | 5.1 (0.12) | 7.9 (0) | 3.6 (0.29) | 6.2 (0) |
| 8 cm | | | 2.7 (0.33) | 7.2 (0) | 1.3 (0.67) | 5.7 (0) |
| 10 cm | | | | | 0.9 (0.75) | 4.4 (0) |
Reading: the library gaits collapse on dense relief (reverse 0.9 cm/s with 75 % stuck at 10 cm), the curriculum gaits keep 4-8 cm/s and never get stuck; the price is flat-ground speed (right 4.9 vs 24.4, reverse 4.7 vs 18.6, left 12.3 vs 21.1): the ladder gaits are rugged specialists, so the flat / rugged switch (stage 3) is where the combined skill comes from. The right and reverse ladder gaits lose most of their flat speed because flat ground is not in the learning mix; a retained flat anchor in the learning terrains would keep more of it (open improvement). Files: data/selfmodel/terrain_curriculum_<gait>.json. Video: docs/media/edge_sensing/terrain/terrain_rugged.mp4.

## Why no forward "slither"? (owner question 2026-11-30; `slither_search.py`)
The CPG family IS a travelling-wave family and the searched forward gait is already a body-length yaw wave (f 1.96 Hz and yaw amplitude 1.5 at their bounds; phase lag -1.77 rad per pair; twist amplitude 0.2 with a twist bias that selects the plane); the 7 rad/s joint-rate limit is saturated (a 0.75 rad swing at 2 Hz needs about 9 rad/s). Test of a PURE planar slither (twist amplitude and twist taper 0, CMA-ES over the other 8 parameters from three random starts) on 24 fresh terrains per level (cm/s):
| relief | library | rugged-curriculum gait | slither searched on flat | slither searched on rugged 6 cm |
|---|---|---|---|---|
| 0 (flat) | 20.8 | 10.9 | 6.8 | 4.1 |
| 3 cm | 4.8 | 8.2 | 4.2 | 4.6 |
| 6 cm | 3.4 | 6.6 | 2.4 | 4.5 |
| 10 cm | 3.2 | 5.6 | 1.1 | 4.4 |
Reading: a planar slither is 3x slower than the library on flat ground (6.8 vs 20.8), consistent with the twist-chain geometry (no joint bends the body in one plane by itself; the twist component is part of the propulsion); on rugged terrain the slither searched there is flat (4.4-4.6 cm/s from 3 to 10 cm) and beats the library from 6 cm, but never the curriculum gait (8.2 / 6.6 / 5.6). Slithering is not the missing piece; its steadiness on relief is the interesting property (open: combine a slither-like wave with the twist component at low frequency for the roughest terrain, or a sensed switch).

## Rolling and rugged terrain (owner 2026-11-30: "rolling seems to be useful for rugged terrain"; `rolling_analysis.py`, 24 fresh rugged terrains per level; mean speed along the gait direction, mean |whole-body roll rate| about the long axis, share of episodes with |roll rate| > 1 rad/s)
| gait | 0 cm | 4 cm | 8 cm | 12 cm |
|---|---|---|---|---|
| forward, library | 20.8 cm/s, roll 0, 0 % | 3.8, 1.28 rad/s, 62 % | 3.7, 1.21, 62 % | 3.0, 1.07, 71 % |
| forward, rugged-curriculum | 10.9, 1.08, 100 % | 7.5, 0.91, 50 % | 6.1, 0.72, 33 % | 5.0, 0.76, 29 % |
| reverse, library / curriculum | 18.6 / 4.7, roll 0 | 7.2 / 7.8, 0 | 2.0 / 6.1, 0 | 1.1 / 4.0, 0 |
| left, library | 21.1, 0 | 4.9, 0.78, 33 % | 2.6, 0.87, 42 % | 1.3, 0.90, 38 % |
| left, curriculum | 12.3, 0 | 7.3, 0.43, 0 % | 4.7, 0.41, 8 % | 3.5, 0.46, 12 % |
| right, library / curriculum | 24.4 / 4.9, roll 0 | 8.5 / 9.3, 0 | 3.5 / 6.1, 0 | 0.5 / 4.5, 0 |
Reading: (1) CORRECTION: the library's right sidestep is NOT a rolling gait (roll rate 0; its flip flag means it moves inverted, not rolling): my earlier remark that it was rolling was wrong. (2) The rugged-curriculum FORWARD gait rolls (100 % of flat episodes, 29-50 % on rugged ground) and is the best forward gait there (7.5 / 6.1 / 5.0 vs 3.8 / 3.7 / 3.0); on rugged ground the terrain also rolls the library forward gait (62-71 % of episodes) while it makes 3-4 cm/s. (3) Reverse and right keep 4-6 cm/s at 12 cm WITHOUT rolling, so rolling is one route, not the only one. Test of rolling as a gait family: roll-travel searches under the 7 rad/s ramp (`night_roll.sh`), then their speed across rugged relief.

## Rolling gaits searched explicitly (roll_travel objective under the 7 rad/s ramp, 3 seeds x 1500 evaluations, `night_roll.sh`) versus the others on rugged terrain (`rolling_eval.py`; 2-D speed in cm/s, mean |whole-body roll rate| in brackets; 24 fresh terrains per level)
| gait | flat | 4 cm | 8 cm | 12 cm |
|---|---|---|---|---|
| roll-travel seed 0 (phase lag about pi) | 12.2 (3.7) | 7.8 (2.3) | 7.0 (2.8) | 6.3 (2.5) |
| roll-travel seed 1 (synchronous roll, no phase lag) | 7.2 (2.0) | 5.5 (0.9) | 3.8 (0.6) | 3.6 (0.5) |
| roll-travel seed 2 (phase lag about pi) | 11.0 (2.6) | 8.6 (1.9) | 6.1 (1.2) | 4.6 (1.0) |
| library forward | 21.2 (0) | 5.6 (1.3) | 4.7 (1.3) | 4.3 (1.2) |
| rugged-curriculum forward | 11.5 (1.1) | 8.8 (1.2) | 6.4 (0.9) | 5.9 (0.7) |
Reading: rolling is the family that works on rugged terrain, found two independent ways (the rugged curriculum turned the non-rolling library gait into a rolling one on its own; the explicit roll search finds gaits of the same speed). Explicit rolling does NOT beat the curriculum gait by a meaningful margin: seed 0 is about 10 % ahead at 8 and 12 cm, seed 2 about level, seed 1 worse; the difference is within the evaluation noise (24 terrains, no intervals computed). Both are 1.4-1.5x faster than the library at 12 cm (6.3 / 5.9 vs 4.3). Open: the 12 cm limit of the periodic family (roll gaits slow as relief grows: seed 2 12.2 -> 4.6), a closed-loop roll that adapts the wave to the terrain, and rolling as a way to get over steps (a rolling body climbs a step edge by pivoting over it).

## OWNER RULE (2026-11-30): rugged terrain has NO flat starting point; the whole ground is rugged
`generate_rugged(amp, seed, flat_start=False)`; the robot is lifted clear of the terrain, dropped and settles on rugged ground. All new rugged-terrain work (RL included) uses it; the earlier curriculum / rolling results used the flat start disk (relief only beyond 0.45 m) and are kept as the easier reference.
Baseline on the all-rugged terrain (`rugged_all_eval.py`, 24 terrains per cell, 2-D speed, stuck = below 2 cm/s; compare the flat-start numbers above):
| gait | flat | 4 cm | 8 cm | 12 cm |
|---|---|---|---|---|
| library forward | 21.2 | 4.4 (stuck 0.08) | 2.9 (0.21) | 2.5 (0.38) |
| rugged-curriculum forward | 11.5 | 6.7 (0) | 4.1 (0.04) | 3.4 (0.12) |
| roll-travel seed 0 | 12.2 | 5.5 (0) | 4.6 (0) | 3.7 (0.12) |
| roll-travel seed 2 | 11.0 | 7.7 (0) | 5.5 (0.04) | 3.1 (0.21) |
Starting on rugged ground costs the CMA-ES gaits 25-45 % of their speed (curriculum forward 8.8 / 6.4 / 5.9 -> 6.7 / 4.1 / 3.4); the best of them make 4-5.5 cm/s at 8 cm, 3-4 cm/s at 12 cm with 12-21 % stuck. This is the bar for the RL attempt below.
