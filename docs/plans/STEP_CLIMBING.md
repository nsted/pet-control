# Step climbing, up and down (owner request 2026-11-30: "learn how to climb steps with increasing heights", then "and climbing down steps too")

Earlier attempts (PHASE7_CPG_RL.md, `scripts/rl/climb_robust.py`, `climb_keyframes.py`) went straight at a 12 cm platform: periodic CPG gaits reached 1/4 conditions, a 44-parameter keyframe climb 0/4. Statics (PHASE3) say the 11-module body can lift its head about 19 cm at the 0.5 N.m cap, so heights well above 12 cm are not excluded by torque. New here: a curriculum from 1 cm upwards, each height proved before the next, the previous solution seeding the next.

## Scene and success (`scripts/selfmodel/step_curriculum.py`)
Wide platform (x in [0.35, 1.35] for climbing up; x in [-0.65, 0.35] for climbing down), height H in 1, 2, 3, 4, 5, 6, 8, 10, 12, 15 cm, 25 s rollouts, open-loop CPG (11 parameters + start heading) at the 7 rad/s ramp.
- UP: success = ALL modules on the platform (module height above the floor-resting height by more than 0.7 H).
- DOWN: starts on the platform, success = ALL modules off the platform and no module moving downward faster than 0.9 m/s (gentle descent; the gait itself reaches 0.7-0.8 m/s on flat ground, a free drop of 15 cm 1.0-1.6 m/s: the library gait fails this at 8 cm and above in some starts).
- Stage: PROVE on 16 fresh starts (heading U(-0.2, 0.2) rad, friction x U(0.9, 1.3)), pass at >= 75 %; otherwise LEARN (CMA-ES warm start, sigma 0.1, 25 generations x 16 candidates x 4 starts, winner on 12 common starts) then PROVE again, 2 attempts, then the ladder stops (the limit).

## Baseline: the library forward gait (3 starts each)
UP: succeeds at 1 cm (2/3), fails at 3 cm and above (0/3). DOWN: all heights pass the footprint test; the gentleness test (0.9 m/s) is what makes it a task.

## Queue
Runs after the rugged-terrain curriculum (`night_steps.sh`): up ladder, then down ladder. Later: a learned closed-loop version (proprioceptive: the step edge is felt as a torque / tracking-error signature), combining climbing with the contact detector and the recurrent policy.

## Result: climbing UP with the periodic CPG family (`step_curriculum.py --mode up`, 13:44-13:58)
| step height | success on 16 fresh starts | how |
|---|---|---|
| 1 cm | 81 % | library 56 -> one learning attempt |
| 2 cm | 100 % | library-seeded gait 12 % -> one attempt |
| 3 cm | 88 % | 69 % -> one attempt |
| 4 cm | 88 % | passed without learning |
| 5 cm | 75 % | 0 % -> one attempt |
| 6 cm | 0 % | two attempts failed (selection scores 0.45 / 0.79, shaped score only): LIMIT |
So an open-loop periodic gait, learned step by step, climbs to 5 cm (the earlier single-shot searches could not even do 3 cm with this family and aimed at 12 cm); 6 cm and above need a different kind of movement. File: data/selfmodel/step_curriculum_up.json. Next lever: a STAGED primitive (approach with the CPG; when the head touches the step, switch to a learned lift pose for a learned time, then resume the CPG to pull the body over): genome = CPG 11 + start heading + lift pose 10 + lift time 1 = 23 parameters, warm-started from the 5 cm gait with a neutral (zero) lift pose, ladder 5, 6, 8, 10, 12, 15 cm. The head-lift statics (about 19 cm at the 0.5 N.m cap) say the pose exists.

## Result: climbing DOWN with the periodic CPG family (`--mode down`, 13:58-14:35; success = all modules off the platform AND no module moving downward faster than 0.9 m/s; 16 fresh starts)
1 cm 100 %, 2 cm 94 %, 3 cm 100 % (62 % before one learning attempt), 4 / 5 / 6 cm 100 % (no learning), 8 cm 81 % (31 % before learning), 10 cm 88 % (69 % before), 12 cm 100 % (44 % before), 15 cm 88 % (passed as is): every height of the ladder (up to 15 cm, the top rung) is solved by an open-loop periodic gait, with a gentle landing in 81-100 % of fresh starts. Descent is therefore not limited by the gait family within this ladder; heights above 15 cm (the statics bound the head lift at about 19 cm) and a sharper gentleness criterion are the next steps. File: data/selfmodel/step_curriculum_down.json.
Asymmetry worth noting: DOWN is solved to 15 cm, UP stops at 5 cm (the library gait at least does 1 cm): climbing needs the body to lift itself onto an edge, which a periodic wave cannot do beyond about a module's height.
