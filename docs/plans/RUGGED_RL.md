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
