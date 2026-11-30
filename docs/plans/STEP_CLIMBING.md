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

## Staged lift-pose primitive (periodic CPG + a one-shot lift pose added when the head touches the step; `--family staged`): NO GAIN
Warm-started from the 5 cm periodic gait with a neutral lift pose: 1 cm 88 %, 2 cm 100 % (the seed gait scored 0 % there: ladder gaits specialise and lose lower-height skill), 3 cm 75 %, 4 cm 75 %, 5 cm 19 % after two learning attempts (50 % after the first): the staged primitive does not extend the climbing range beyond the periodic gait's 5 cm, so a lift pose bolted onto a gait is not the answer. The staged DESCENT ladder was cancelled (descent is solved to 15 cm by the periodic gait). Next: the explicit STRATEGY below (approach, feel the wall, hoist the head, pull), owner request 14:20.

## Strategy (`scripts/selfmodel/step_strategy.py`), running
Phase machine: APPROACH (library forward gait until contact) -> FEEL (stand, ramp the head-lift pose q_up while the head touches the wall face; the scale s* at which the head loses contact with the face is the step-height estimate) -> PLACE (reach pose over the edge at s* x q_up, then lower to s_hold x s*) -> PULL (CPG gait on top of the held pose). Genome 34 (CPG 11, start heading, q_up 10, q_reach 10, s_hold, t_place); curriculum 1-15 cm as before; the final table scores ONE parameter set on every height (including heights not used in learning): the test of whether a strategy generalises where a gait does not. Contact signal is the simulator's (privileged) for now: the obstacle detector's proprioceptive contact estimate is the next substitution, and the height estimate from joint-angle forward kinematics.

## Strategy v2 result (15:00-15:55; head-on start within +-0.5 rad; sensing = the front-most touching module receding during the lift; library forward gait as the pulling gait; 3 learning rungs): DOES NOT WORK YET
One parameter set (the last passed rung) on every height, 16 fresh starts: 1 cm 94 % (sensed lift scale s* 0.75), 2 cm 75 % (0.55), 3 cm 19 % (0.17), 4 cm 0 % (0.13), 5 cm 0 % (0.09), 6 cm 0 % (0.08), 8 cm 0 % (0.08), 10 cm 0 % (0.16), 12 cm 0 % (0.11), 15 cm 0 % (0.10). The ladder stopped at 3 cm (69 % after two attempts), worse than the periodic gait (5 cm). The sensed scale FALLS with height and sits near 0.1 from 4 cm on: the feel phase is not measuring the step.
Diagnosis (video docs/media/edge_sensing/steps/step_strategy.mp4, the 3 cm failure): after the approach the body is curled (the forward wave) and a MID-BODY module touches the wall first; standing straight (0.6 s) and the lift pose rearrange the body, so "the front-most touching module changed" fires within a fraction of a second whatever the wall height. The robot ends as a compact curled lump at the wall base. Versions tried: (1) contact of the head module (never touched at the start of the feel phase: s* stuck at 1.0), (2) front-most touching module (fires on the body's own rearrangement).
What the strategy still needs (next design): (a) an ALIGN phase, the exploration the owner described: after first contact, bump-and-turn (contact-driven: sidestep / turn towards the side with fewer touching modules) until BOTH front modules touch the wall face, so the robot is square to the wall with the head pressed on it; (b) a height sense that cannot be fooled by the body rearranging: lift the head while pressing, and read the torque / tracking-error signature of the lift joints (the load drops when the head clears the edge), or contact loss of the HEAD module only, after the body is square and held by the rest of the chain; (c) the hoist then reaches forward by a fixed amount beyond the sensed height; (d) contact must come from the proprioceptive detector, not the simulator mask. Until (a)-(b) work the periodic gait ladder (5 cm up / 15 cm down) remains the best result.
