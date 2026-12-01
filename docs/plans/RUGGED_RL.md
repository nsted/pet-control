# RL on rugged terrain (owner request 2026-11-30: "try RL for the rugged terrain instead of gait generation with CMA-ES"; no flat starting point)

Why: PET_PURPOSE.md names model-free RL as the framework for movement primitives; the CMA-ES gaits (ROUGH_TERRAIN_GAITS.md) are scaffolding and benchmarks. Closed loop (proprioceptive observations, joint-target deltas) can adapt to the terrain where an open-loop periodic gait cannot.

Set-up (reuses the RL restart's PetEnv; reward and task unchanged = the S3 command-following task `loco_cmd`, so no new reward design):
- Terrain: `generate_rugged(amp, seed, flat_start=False)` through the new task params `rugged_amp` / `rugged_amp_min` (petctl/rl/env.py); relief drawn per episode in [min, amp] for retention.
- Policy: PPO from the S3 student `data/rl/s3_student_s3d` (flat ground, upright: forward / back / left / right / turns; weak: 2.7 cm/s at a 10 cm/s forward command on flat ground, an inverted / side crawl); fine-tuning rules from the S3 runs (ent_coef 0, log-std start -2, learning rate 1e-4).
- Ladder (`scripts/rl/rugged_rl.py ladder`): relief 2, 3, 4, 5, 6, 8, 10, 12 cm; PROVE = 16 fresh terrains, forward command 10 cm/s, speed along the start heading >= 3 cm/s and < 15 % stuck; otherwise LEARN = 1 M PPO steps (about 12 minutes), two attempts per rung, then the ladder stops.
- Comparison with CMA-ES at matched all-rugged amplitudes (ROUGH_TERRAIN_GAITS.md, same terrains protocol): curriculum forward 6.7 / 4.1 / 3.4 cm/s and roll-travel seed 0 5.5 / 4.6 / 3.7 cm/s at 4 / 8 / 12 cm; the library 4.4 / 2.9 / 2.5.
- Zero-shot check of the student on all-rugged ground: flat 2.7 cm/s (stuck 0), 4 cm 1.3 cm/s with 75 % stuck.
Stop rules (CURRICULUM_STATE.md): watch the PPO std in the driver log at every rung start (entropy bonus is 0); a rung that fails twice ends the ladder. Videos: one of the best policy per ladder (docs/media/rugged_rl, rule in CLAUDE.md).

## First attempt (rung 2 cm, 1 M steps requested): COLLAPSED (diagnosed 17:05)
Fine-tuning the S3 student at lr 1e-4, 8 epochs: approx_kl 0.2-0.3 and clip fraction 0.56-0.61 per update (healthy: below 0.02), action std fine (0.135); the watchdog stopped the run at 868 k steps ("reward term T share moved 0.58 -> 0.96") and the policy stood still: 0.2 cm/s, 100 % stuck on 2 cm relief (the student itself: 2.3 cm/s, 31 % stuck). Fix: lr 3e-5, 4 epochs, `PETCTL_TARGET_KL` 0.02 (new env knob in petctl/rl/train.py, early-stops the epochs), `warm_copy_ret` (keep the student's reward normalisation). The collapsed run is kept as data/rl/rugged_rl/rung02_a1_collapsed_lr1e-4.

## Next experiment (owner idea 2026-11-30): the CPG gaits as INPUTS to the RL policy, with a learned blend / switch
Instead of driving the joints directly from a CPG or from RL alone: a policy that sees proprioception history, the IMU and the CPG PHASE, and outputs continuous BLEND WEIGHTS over a library of gaits (flat library, rugged-curriculum, rolling, dune; all run from one shared phase clock through the existing CPG smoothing) plus a small unbounded RESIDUAL added to the blended joint targets. A hard gait switch is the one-hot limit of the weights; continuous weights keep the action space a plain Box (PPO) and match the PET_PURPOSE.md picture of a network that blends primitives.
Evidence for it: (1) the S3 runs only learned to walk with a sin/cos clock input (arm B 0.40 / 0.47 vs arm A 0.19 / 0.01); (2) the sensed flat / hill switch already matched the oracle on mixed arenas (11.1 vs 10.8 cm/s vs 8.5 for the best single gait); (3) pure RL from the weak S3 student (2.7 cm/s flat) is the hard case, the gaits give 10-20 cm/s priors. Risks: transitions between gaits (smoothing is in the CPG), residual drift away from the prior (penalty on the residual), and the earlier CPG-PARAMETER RL pilots failed (a different, parameter-increment action design).
Comparison plan: same all-rugged amplitude ladder and bar as the pure-RL ladder above, versus the best single CMA-ES gaits and versus the pure-RL result. Implementation: an action wrapper around PetEnv (blend weights + residual -> joint-target delta), observation + the gaits' phases.

## Pure-RL ladder result (17:00-17:40): NEGATIVE at the first rung; stopped
Rung 2 cm of all-rugged terrain, PPO fine-tune of the S3 student (forward command 10 cm/s): the student alone 2.3 cm/s with 31 % stuck; after one learning attempt with the aggressive settings (lr 1e-4, 8 epochs, KL 0.2-0.3, clip 0.6) 0.2 cm/s, 100 % stuck; after one attempt with the stabilised settings (lr 3e-5, 4 epochs, target KL 0.02, KL 0.02-0.03, clip fraction 0.13) 0.4 cm/s, 100 % stuck. Both stopped by the watchdog (reward-term share jump), both at about 0.5 cm/s of real motion in training (segment displacements 2-8 cm per 10 s against commands of 6-15 cm/s). The return improved from -5.5 to +0.3 mostly by shedding penalties: with almost no tracking reward available (the student barely translates, 2.7 cm/s even on flat ground) the cheapest improvement is to stand still. Pure RL from the weak S3 student is therefore the wrong starting point for rugged terrain; the gait-prior design above is the next experiment. Collapsed runs kept: data/rl/rugged_rl/rung02_a1*.

## Gait-library + residual policy, first result (`scripts/rl/gait_blend.py`, run data/rl/gait_blend/run1; 3 M PPO steps in about 10 minutes, relief drawn uniformly in 2-12 cm, 24 fresh all-rugged terrains per cell, 2-D speed cm/s, stuck fraction in brackets; baselines = each gait forced, residual 0, same env and terrains)
| relief | RL policy | library forward | curriculum forward | roll-travel s0 | roll-travel s2 |
|---|---|---|---|---|---|
| 4 cm | 16.0 (0.00) | 3.9 (0.04) | 5.6 (0.04) | 5.3 (0.00) | 8.3 (0.00) |
| 8 cm | 5.5 (0.08) | 2.7 (0.33) | 4.0 (0.17) | 4.4 (0.00) | 4.2 (0.17) |
| 12 cm | 3.4 (0.17) | 2.2 (0.46) | 3.3 (0.17) | 3.2 (0.17) | 3.1 (0.21) |
Reading: the RL policy (K = 4 gaits + residual, started biased to the curriculum gait) is about 2x the best single gait at 4 cm (16.0 vs 8.3), +25 % at 8 cm (5.5 vs 4.4) and level at 12 cm (3.4 vs 3.3). It chose the curriculum gait 100 % of the time (no switching learned): the whole gain is the learned RESIDUAL (mean |residual| 0.24 rad, up to 0.6) acting closed-loop on top of that gait's rhythm. Sanity checks of the rollouts (3 terrains at 4 cm): COM height 0.23-0.29 m (terrain baseline 0.2 m, no flying), penetration 0.54 cm (curriculum gait alone 0.53), joint speed p99 16.9 rad/s (15.9), COM speed 0.62 m/s (0.51), path 4.4 m for 3.0 m of displacement: no sign of a physics exploit; speed 16.3 vs 3.4 cm/s for the curriculum gait alone on the same three terrains.
Compared with PURE RL (collapsed to standing still at 2 cm, see above), the gait prior makes the problem learnable: this supports the owner's idea (CPG as the rhythm, RL for the closed-loop part). Open: (a) the advantage shrinks with relief (2x, 1.25x, 1x): training drew relief uniformly, mostly easy episodes; the amplitude LADDER (warm start, raise the relief as the policy proves itself) is the next run; (b) switching is unused on terrain that is rugged everywhere, it should matter on MIXED ground (flat patches + rugged: library 20 cm/s on flat, curriculum 11) and in a task with directions; (c) the residual scale (0.3 x clip 2 = 0.6 rad) and the reward (outward speed) are first guesses; (d) the direction is free (outward speed): a goal / heading command must be added for navigation.

## Amplitude ladder result (gait-library + residual policy, `gait_blend_ladder.py`, 17:50-18:55; pass = policy speed >= 1.25 x the best single gait AND < 15 % stuck, 16 fresh all-rugged terrains per rung; the start policy = run1)
| relief | policy (cm/s) | best single gait in the same env (cm/s) | how |
|---|---|---|---|
| 2 cm | 25.2 | 11.5 (roll-travel s2) | passed as is |
| 3 cm | 23.0 | 9.1 (roll-travel s2) | passed as is |
| 4 cm | 15.3 | 7.1 (roll-travel s2) | passed as is |
| 5 cm | 11.1 | 6.2 (roll-travel s2) | passed as is |
| 6 cm | 9.3 | 4.8 (curriculum forward) | passed as is |
| 8 cm | 6.3 (stuck 0.06) | 4.1 (roll-travel s0) | 5.3 vs 4.7 failed, one learning attempt (1.5 M steps) |
| 10 cm | 5.1 (0.06) | 3.5 (roll-travel s0) | passed as is |
| 12 cm | 4.2 (0.06) | 3.2 (roll-travel s0) | 3.0 vs 2.9 failed, one learning attempt |
| 14 cm | 2.7 (0.31) | 2.2 (roll-travel s2) | two learning attempts failed (3.3 / 0.25 stuck, then 2.7 / 0.31): LIMIT |
Reading: the policy leads the best single CMA-ES gait by 1.3-2.2x up to 12 cm on ALL-rugged ground (2.2x at 4 cm, 1.9x at 6 cm, 1.5x at 8-10 cm, 1.3x at 12 cm); at 14 cm it is level and gets stuck in 25-31 % of episodes: the limit of this design (relief 14 cm = the module height class; slopes above 60 deg). Learning was needed on two rungs only (8 and 12 cm), one attempt each (about 12 minutes). Policies: data/rl/gait_blend/ladder_rung08_a1, ladder_rung12_a1 (the last passed).

## Mixed ground (flat + rugged patches of about 1 m; `gait_blend_mixed.py`, policy continued from the ladder's 12 cm run for 3 M steps on relief 4-12 cm; 24 fresh mixed terrains per cell; cm/s, stuck in brackets)
| relief | policy | library | curriculum | roll s0 | roll s2 | ORACLE library/curriculum | ORACLE library/roll s0 |
|---|---|---|---|---|---|---|---|
| 6 cm | 18.1 (0.00) | 5.0 (0.12) | 6.3 (0.00) | 6.1 (0.00) | 7.4 (0.00) | 6.3 (0.04) | 6.7 (0.00) |
| 10 cm | 7.6 (0.04) | 4.9 (0.29) | 5.9 (0.04) | 5.1 (0.12) | 6.2 (0.17) | 5.9 (0.04) | 5.6 (0.12) |
Reading: (1) SWITCHING HAS NO VALUE on this mixed terrain: even the privileged oracle (true local patch -> library on flat patches, curriculum or rolling gait on rugged patches; 2.6-3.3 switches per episode) never beats the best single gait (6.7 vs 7.4 at 6 cm; 5.9 / 5.6 vs 6.2 at 10 cm); the policy used the curriculum gait 100 % of the time with 0 switches, which is consistent: there was nothing to gain. (2) The whole gain is the learned RESIDUAL: 18.1 vs the best single 7.4 (2.4x) at 6 cm, 7.6 vs 6.2 (+23 %) at 10 cm. (3) Probable reason for (1): the library gait's flat-ground advantage needs long flat stretches (20 cm/s over 3 s warm-up), while patches here are about 1 m across (the robot is 0.66 m long) and transitions cost time. Check: oracle value versus patch size (`mixed_patch_probe.py`). The earlier switching gain (+27-31 %, sensed = oracle) was on GENTLE rolling hills with long flat sections.

Re-evaluation with the 3.6 m episode bound (the first mixed evaluation had 33 % of the 6 cm episodes reaching the terrain-patch edge, 4.0 m, beyond which the floor is 20 cm lower; the all-rugged ladder runs never got beyond 3.8 m): every cell is unchanged (policy 18.0 / 7.6 cm/s, best single gait 7.4 / 6.2, oracles 6.7 / 5.9), so the table above stands. `GaitBlendEnv` now ends episodes at 3.6 m from the start (BOUND_M).

## When does a gait switch pay? (`mixed_patch_probe.py`: oracle = library on flat patches, curriculum gait on rugged ones, vs the single gaits; mixed terrain, relief 6 cm, 24 terrains per cell, episodes ended at 3.6 m; cm/s, stuck in brackets)
| patch size | library | curriculum | ORACLE library/curriculum | oracle lead over the best single gait |
|---|---|---|---|---|
| 1 m | 5.2 (0.25) | 6.1 (0.08) | 6.5 (0.04) | +7 % |
| 2 m | 6.0 (0.08) | 6.2 (0.08) | 7.2 (0.04) | +16 % |
| 3 m | 7.8 (0.04) | 6.7 (0.00) | 8.5 (0.04) | +9 % (over the library) |
Reading: a perfect gait switch is worth 7-16 % on mixed ground whatever the patch size (the library gait is only 5-8 cm/s on mixed terrain because half of it is rugged), against 2.4x from the learned residual. Gait switching is therefore a minor lever on rugged ground; the RESIDUAL (closed-loop modulation of one gait's rhythm) is the lever. The owner's idea of the CPG as input worked through the residual path, not through the switch path. Next: use the same design (gait + learned residual) for the steps (periodic gait: 5 cm up; the residual may extend it), for goal-directed motion (a heading command), and with touch (obstacles / walls).
