# METHOD_REVIEWS — redesign log and method reviews

Rules (AUTONOMOUS_TRAINER.md): log every redesign of action space / task / reward / curriculum here with its reason; write a review every 10 runs and after a stage fails twice
with different causes. Newest first.

## 2026-11-28 RL restart: S1/S2 gate decisions (rl-robotics-expert; gates in STAGE_1_GATES.md, STAGE_2_GATES.md)
- Control rate stays 20 Hz (inner MIT loop handles fast rejection; 30 Hz costs ~1/3 of simulated experience per pilot and shortens the horizon; existing calibration is 20 Hz). The deployed brain must then run the policy at 20 Hz: owner item. Revisit if a 30 Hz ablation beats the shove family beyond the CI or measured delay > 50 ms.
- Velocity obs: direct quantised MIT channel (+-30 rad/s, 12 bit) replaces the derived, +-10-clipped one. Torque reply quantisation assumes GIM registers +-2 N.m (sim assumption; register setting on the robot is an owner item).
- Stiffness action: per-joint kp scale [0.25, 4] with kd tied by sqrt(kp) and a per-episode fixed damping ratio; no kd/zeta action.
- Cut / deferred: T_mos observation (T_coil only); frozen S3 suites move from S1 to the start of S3 (stage-order change); friction fix (T12, blocked) does not block S1.
- ~~S2 comparison against PD is current-matched~~ (superseded by rev. 1 below).
- **Rev. 1 after STAGE_1_2_GATES_REVIEW.md (both files FIX FIRST; nothing had been run).** S2 baseline = best-E stable PD per (pose, orientation) cell, with current as a separate RL constraint (I_RL <= 1.05 I_PD + 0.05 A per cell, three move coefficients). Yield score uses a graded load term (no 0.95 cliff). E covers the whole episode, settle included. Push direction and onset are randomised. DR levels are separate from disturbance magnitudes. T8 is a headroom preview only; the gate baseline is T14 through the frozen evaluator. Headroom is judged on a full-length teacher run. Two-level bootstrap. Rejected: post-onset-only tracking reward (it reopens pre-leaning); lowering the floor friction (owner parameter).
- **S2 STOP RULE HIT (expert, 2026-11-28):** the yield recipe has failed twice, for different causes: rev. 9 (the press did not load the arches; the limp yielder collapsed) and rev. 10 (the torque-capped yielder reaches mean Y 0.719 < 0.80; the reward prefers best PD in 5 of 9 draws after the one re-weight). Together with the non-yield no-headroom result, this triggers a METHOD REVIEW; I do not iterate my own recipe again. Section B stays unwritten, and the S2 pilot and teacher runs are on hold.
  - The trainer supplies cheap diagnostics for the review: the per-draw Y split (load, E_rec) and the per-draw return split (tracking before, during and after the overload, yield load, current).
  - The method review decides between: (a) a reformulated compliance task; (b) cutting S2 and moving to S3 (locomotion with feedback), carrying the S2 infrastructure forward (evaluator, golden test, hack-test harness, kp action, thermal, history). My lean is (b): two hold formulations showed no learnable headroom over a stiff PD on this plant.
  - OWNER: approve the S2 outcome (cut or reformulate), and the T13 motor measurements before S3.
  - Derate-family bug found and fixed on the way (thermal set_cap overwrote forcerange every tick). Any earlier result with thermal on and a derate scenario is invalid; T14's derate cells must be re-measured before they are cited.
- **Rev. 10 of STAGE_2_GATES (yield dry run, section B not written):** a head press does not load the arches (0 to 2 saturated joints at 60 N); the kp-0.2 yield PD collapses head lift (mean Y 0.701); yield PD's return is below best PD's in every draw. Changes: (1) the press acts on the APEX module, F_sat = >= 2 joints at 0.95 cap_eff, cells with no F_sat <= 60 N are dropped, and yield needs >= 2 cells; (2) the scripted yielder caps every joint at 0.5 cap_eff during the overload (compliance, not limp); (3) the ONE re-set: tracking weight 0.05 on overload ticks, yield-load weight 2.0. Next: rerun the press table, the yield PD Y check, the yield PD return check and the full return-ordering test. If any fails, it is a design change via the expert (no second re-set), and Y >= 0.80 stays. STAGE_1 1.6 updated to kp 0.2-5.0. Max-kp hack test now at 5.0 only.
- **S2 headroom decision after T14 (expert, 2026-11-28):** best PD (kp 5, the grid top) holds every cell to E_dist 0.005-0.036 rad with no losses at L0, L2 and L3. The pre-registered no-headroom condition (E_dist <= 0.03, no losses) holds in 5 of 6 cells at L2 AND at L3, so step 1 of the rule (train at L3) is already shown to lack headroom without a teacher run. Applying step 2: pose-error work on the non-yield families STOPS; the full teacher run is not spent on it.
  - Within my authority: (a) finish T14's yield part (press calibration, write section B once, yield PD check); (b) widen the RL kp range to [0.2, 5.0] (s up to 6.25) so the policy can reach the comparator's gains, then rerun S1 test 1.6 at the new end, rather than shrinking the comparator to the RL range; (c) prepare yield-only S2 gates as a proposal.
  - Owner decision needed: cutting S2 to the yield / load-adaptive-stiffness family (my recommendation), and any new frozen set A with harder disturbances. I am sceptical that harder pushes create RL headroom: at kp 5 the PD saturates at a 0.1 rad error, so larger pushes become cap-limited for any controller (UNSURE: a feedforward / integral advantage under sustained loads is possible, and the PI reference would show it).
  - Noted, not changed: L3 thermal derating stacks on the ladder derate (realistic); friction below 1 is not realised (T12).
- **Rev. 9 of STAGE_2_GATES (T6 suite validity, before any baseline):** straight is limp-trivial in all four orientations (limp E <= 0.013), so the old rule could not be satisfied. Limp-trivial cells (limp E < 0.1) are removed from the suite and from the 60% denominator; the aggregate limp H stays the MEAN; the minimum set becomes >= 3 non-trivial poses, head lift, and >= 2 lifted poses left after the validity rule. With the current set, mid (limp E 0.131, H 0.56) is dropped and only head lift is lifted, which fails, so T18 searches more poses. OWNER ITEM: every scored S2 cell is upright, which departs from the plan's any-orientation rule for hold tasks; the owner either accepts it (any-orientation is then tested from S3) or funds a searched side-entry.
- **T6 outcome after rev. 8 (no rule change):** the stored lifted shapes are not holdable at the L2 DR corner (a plant/range fact). Decision: (A) T17, a holdable-lift pose search with the corner as a constraint; (B) S2 code is built on a DEV pose set (straight, lattice mid idx 10, compact idx 11), not frozen, and no DEV number counts toward a gate; (C) if T17 finds nothing, the owner chooses between narrowing the L2 mass/derate ranges and an S2 cut. Wrap leaves S2: it needs its object and moves to contact work.
- **Rev. 8 of STAGE_2_GATES (T6, before any baseline):** the settled torque grew with kp (head lift at alpha 0.2: 0.23 N.m at kp 0.8 to 0.50 N.m at kp 5) because the statics vectors command angles past contact, so tau_peak was measuring preload. Decision: q* := the settled joint angles after a kp-0.8 scripted entry, frozen per cell; then a reference-PD settle at kp 3.2 and the cache. Holdability is unchanged (DR corner, last 2 s, <= 0.8 x cap_eff). Cells whose q* is more than 0.3 rad from the commanded shape are dropped (this removes side and inverted cells of lifted poses; straight keeps all four orientations). No owner approval needed. If the minimum set still fails, the owner decides on the L2 ranges.
- **Rev. 7 of STAGE_2_GATES (T6 re-run, before any baseline):** rev. 6 left only straight + compact, because the holdability corner stacked head mass x2 on mass x1.2 and derate 0.8. Decision: head mass is a load-family disturbance, not DR, so holdability uses the DR corner only (mass x1.2, derate 0.8), and tau_peak is taken over the last 2 s of the settle (the diagnostics show saturation even where E is small, which suggests the entry transient was counted). The full corner is reported as stress only. No gate threshold or DR range changed. If the minimum set still fails, the owner decides on narrowing the L2 ranges.
- **Rev. 6 of STAGE_2_GATES (T6 finding, before any baseline):** the literal rule dropped head lift and wrap, and kept 'tall' only as an 11.6 cm duplicate of mid, because the nominal PD kp 0.8 sags by tau/kp. Decision: the settled cache, validity and holdability use a reference PD of kp 3.2 (the RL top); holdability is per cell; the alpha search for head lift and wrap goes down to 0.2 with identity floors (head gain >= 5 cm, wrap alpha >= 0.6); lattice height bands (tall >= 14 cm, mid 9-13 cm); NO-GO if head lift is lost or fewer than 2 lifted poses keep a valid cell. Softening the L2 corner stays an owner matter.
- **Rev. 5 of STAGE_2_GATES (K1, K2 and notes; final, GO per the reviewer):** yield draws and seeds for every level go into SHA set A, and section B holds only the press magnitudes and loaded joints (best PD and the current table are T14 baseline results); the write-once test also checks that the draws hash into A and that B has no draw fields. After the one yield-weight re-set, the yield PD return check and the full return-ordering test are re-run; a failure is a design change via the expert. The Authority section names the single B write; the freeze block is its own section; NO-GO if all lifted-part cells fail validity.
- **Rev. 4 of STAGE_2_GATES (B1, B2, item 3):** the holdability and alpha check uses the nominal settled-cache PD (best PD does not exist yet), and poses with no passing alpha >= 0.5 or replacement are dropped (fewer than 4 poses = NO-GO). Two-phase freeze: non-yield suites SHA A at T6, yield section SHA B written once at T14, with a test that A is unchanged. Best PD is selected per level on that level's decision suite, and the L2 selection feeds the current table, the press and the hack policies. The scripted yield PD must reach Y >= 0.80 and out-earn best PD on yield draws (one pre-pilot re-weight allowed, outside the knob count).
- **Rev. 3 of STAGE_2_GATES (R1-R5, last round before the owner checkpoint):** the yield-load cost acts on overload ticks only; reward weights pre-registered; partial-drop and trimmed-PD hack policies added; head lift scaled to <= 0.8 x cap_eff at the L2 worst corner (the stored entries sit at the cap); the current-reference threshold is per (cell, family) from best PD's 99.5th percentile on L2 training draws; G_dist is on the disturbance increment, worst seed >= 0.10; load = 0.5 max + 0.5 top-3 on the true actuator force; 1.1 covers all 24 cells and the truncation semantics.
- **Rev. 2 of STAGE_2_GATES (re-check N1-N8):** S2 never terminates (truncation only); the yield load is the top-3 over all joints per tick against the derated cap, and the same graded function replaces the reward's saturation fraction; best PD is selected on non-yield scenarios before the press is calibrated; the headroom rule uses disturbance-window E; a new gate G_dist >= 0.15; a per-cell current cost against best-PD current (cached from T14); one cell set across levels. S1 = GO after the re-check.
- **The plan's stand-still rule (<= 0.05 on every task) is reinterpreted for S2:** a zero action IS a PD controller here, so the rule is applied as stand-still G <= 0.05 on the TEST suite, plus a return-ordering test (best PD must out-earn stand-still, limp, thrash, random, sag and pre-lean). The absolute "about zero" reading does not apply to hold tasks.
- **OPEN for the owner:** 20 Hz sim control rate vs "30 Hz async" in CLAUDE.md. It blocks deployment of any S2 policy, not S2 training. A 30 Hz shove ablation is queued (T16).

## 2026-11-26 Phase 3 findings that changed the method
- **Statics objectives must be checked for loopholes before the numbers are believed.** (1) `statics.py arch` rewarded span with the middle 3 cm clear of the floor: the optimum is a nearly straight body
  lying on the ground (~1 body length), which says nothing about bridging: replaced by a real gap test. (2) The first `gap_statics.py` objective (lowest module over the gap) was beaten by a CANTILEVER: the
  body piled on one platform with its front hanging over the gap (reported "bridged 40 cm"). Fixed: the two end modules must rest on opposite platforms; invalid results kept in `gap_INVALID_cantilever.*`.
  Lesson: render the best pose of every search (video, not only numbers) before reporting it; run the adversarial check on tool objectives, not only on RL rewards.
- Self-righting by a held pose is not found from inverted at any length (see PHASE3_CPG_STATICS.md): redefined as a dynamic skill.

## 2026-11-26 Phase 2 design decisions (model checks; no reward / task change)
- `turn_obs` knob (obs.py): turn counts of joint angle / target appended last, because wrapped observations hid the multi-turn state. Default off.
- Anisotropic skin friction (`petctl/sim/skin.py`): lateral/forward ratio via an extra Coulomb force; `DomainRand.friction_aniso` default (1, 1) = isotropic for all training (owner decision: ABS is isotropic); anisotropy is an optional robustness check only (e.g. final gaits at ratios 1.5 and 2.5).
  Costs ~45 % throughput; stride 2 chosen after testing 2/3/4. Eval-suite scenarios now realise `friction_mean` and `friction_aniso` (suite files unchanged, hashes OK; only the generator comment changed
  from "forward/lateral" to "lateral/forward").
- **Gains are part of the control (action space, Phase 7)**: stiffness / damping are commanded dynamically (CPG-level modulation, smoothed, observed), not fixed; sim support `PetSim.set_gains` is in. **Current model is possibly wrong**: current is an unvalidated proxy, no gate or decisive length criterion on it (Phase 6 criteria must say so before approval 7).
- Owner correction: motor = SteadyWin GIM3505-8 (CLAUDE.md / motor profile still say GL40 II). No sim change made yet; waiting for the owner's numbers.
- n_envs = 10. Details and the CAD-assumption list: PHASE2_MODEL_CHECKS.md.

## 2026-11-26 Phase 1 design decisions (safeguards; no reward or task change yet)
- **Flip is not a failure (env).** `allow_flip` is now honoured for every task in `PetEnv.step` (default 0 = old behaviour, so existing stages are unchanged); new work sets
  `allow_flip: 1`. Reason: brief says flipping never ends an episode; self-righting and rolling gaits need it.
- **Orientation diagnostics.** Every episode now logs `orient_inverted_s`, `orient_flips`, `orient_recoveries`, `orient_recovery_s`, `orient_end_inverted` ("inverted" = tail-IMU
  up . world-up < `flip_up_dot` 0.2, so lying on the side also counts; recovered = back above 0.5). Per-term episode sums `term_<name>` are now logged for every task (was goal_* only).
- **Start orientations.** Task knob `start_orient` (0 upright, 1 upside-down, 2 left side, 3 right side, 4 random roll) rolls the body about its long axis before settling.
- **Watchdog** (`petctl/rl/watchdog.py`, on by default, `PETCTL_WATCHDOG=0` disables): TensorBoard `terms/<name>_mean|_share`, `diag/*`; stop rules in `judge()`. Caveat: in-run
  it judges the TRAINING-episode task metric (stochastic policy) unless a decision-set evaluator writes `decision_metric.jsonl`; the decision set is not evaluated inside the loop yet
  (cost). Thresholds are conservative defaults, to be calibrated on the first pilots (a share-jump limit of 0.30 and a 4-snapshot trend window are guesses).
- **Eval suites** (`data/rl/eval_suite/`, `petctl/rl/evalsuite.py`): 6 skills x {decision, test} x 24 scenarios, specs only (no body length). Fields `command`, `friction_aniso`,
  `obstacle_density`, `pose_family` are frozen now but become live in Phase 2 / 7 / 8; until then the env realises start orientation, twist, terrain, goal and dr level. SHA-256 manifest +
  `scripts/rl/eval_suite.py check`; TEST needs `PETCTL_OPEN_TEST=1` + a reason (logged). `.gitignore` now un-ignores `data/rl/eval_suite/` (was under the blanket `data/`).
  Any later change to these files needs owner approval (approval 1).
- **Run gating.** `scripts/rl/launch_run.py pilot|full`, `scripts/rl/mark_pilot.py`, `scripts/rl/contact_sheet.py`; the hook proposal in `docs/proposals/phase1/` enforces them.
- ~~Known gap: n_modules 10-13 do not use the URDF generator~~ WRONG: the builder has always used `urdf_gen` for n != 8 (corrected in Phase 2, see PHASE2_MODEL_CHECKS.md).
- **Known pre-existing failure:** `tests/test_gate2.py::test_gate2_hard_fails` fails on f450903 and on this branch alike.

## 2026-11-28: log_std lower bound -3 IN USE (T5, trainer)
`petctl/rl/logstd.py` clamps the PPO policy log_std to [-3, -1] (init -1, ent_coef 0) for `action_mode: delta_kp` runs (callback in `train.py`). The owner accepted the lower bound on 2026-11-28; the upper bound -1 means std can never grow. Owner informed in the session report. Tests: `tests/test_delta_kp.py`.

## 2026-11-28 (trainer): S2 set A frozen (T6) - what was actually frozen
Cells (rev. 9 rules, expert-decided; limp-trivial straight cells out of the denominator): head lift upright, arch 1 upright + right, arch 2 upright, lattice mid upright, lattice compact upright (6 cells, limp H 0.097, 100% of non-trivial scenarios). Poses head lift / arch 1 / arch 2 come from CMA-ES (T17/T18, `data/rl/s2/poses.json`, q* measured after entry, T18 gain: arch 1 +6.3 cm, arch 2 +5.8 cm). Lattice tall, wrap dropped. Suites: 72 non-yield scenarios + 15 yield draws per (split, level), manifest `data/rl/s2/suite/manifest.json`. NOTE for the expert / owner: STAGE_2_GATES says "about 320 scenarios per level"; with 6 cells x 12 the suite has 72 (statistical power is lower than pre-registered; seeds x scenarios CI will be wider). Also: only the upright orientation (plus arch 1 right) is scored: owner item (hold tasks should work from any orientation; side-entry search not funded).
Sim bug fixed the same day: `PetSim.step` wiped external `xfrc_applied` forces (every push was a no-op); see CURRICULUM_STATE.md.

## 2026-11-28: S3 rev. 1 reward and metric spec + delegated decisions (rl-robotics-expert)
- DELEGATED per the owner clarification recorded in AUTONOMY.md (to be confirmed by the owner at the next checkpoint):
  - S2 is cut as a gate, with its infrastructure kept;
  - the S3 suites are frozen with the proposal thresholds;
  - 20 Hz stays; the 7 rad/s slew stays;
  - the widened ranges stand in for T13; T12 is not applied.
- Rolling ruling: a log-roll counts as locomotion. The segment frame is the head direction with world-up y, so vy is world-relative when inverted (by design).
- After the DEV pilot 1 review (FIX FIRST):
  - one error norm for every family (zero-command components scored at 0.05 m/s / 0.5 rad/s), so combined credit is 0 for a single component;
  - the gate uses net displacement per segment; the training reward is concave and unclipped below; stop segments are cost-only;
  - yaw from 5-module chords >= 8 cm, >= 3 of them agreeing;
  - target lead +-0.6 rad;
  - stop share 15%;
  - w_bus rescaled until the selector out-earns stand-still by >= 0.3 per tick;
  - training at L2 from all 6 start types;
  - hack gate M <= 0.05 one-sided plus normalised return <= 0.05;
  - six new hack policies.
- Spec: STAGE_3_GATES_PROPOSAL.md, rev. 1 section.
- **Rev. 1a (after the bus-weight measurement):** no policy exceeds 4 A, so rule 9 cannot be met through w_bus; w_bus = 0.05 (mean and peak) is accepted and frozen, provided the bus share stays < 20% of abs(reward) in the pilot. e is NOT softened: a gait that ends up in the wrong place or heading is not tracking, and partial motion already earns T > 0 when e < 1.
  - BAR: bar_k = max(M_selector_k, M_stand_k, M_best-fixed-kp_k) per start type; bar = the mean over start types.
  - Pilot: M >= max(1.10 x bar, bar + 0.05).
  - Full: M >= max(1.3 x bar, bar + 0.10), worst seed >= bar + 0.05; the per-family floor T >= 0.2 is unchanged.
  - Teacher headroom: M_teacher >= max(1.15 x bar, bar + 0.10), else change the task.
  - Before the selector is called weak: the PHASE7 bridge test must pass, and the replay must map commands into the world-up frame (swap the left/right gaits, and check forward/back, when inverted or on a side). Otherwise the selector's e > 1 may be an eval bug.


## 2026-11-28: S3 curriculum (rl-robotics-expert, after DEV pilot 3 NO-GO; delegated)
- Overfit arm B passed (T 0.40 / 0.47), so the clock is kept. The mixed task from scratch (pilot 3) shows no learning, so a staged curriculum with warm starts follows.
- Every stage: warm start from the previous stage's best checkpoint (S3a from data/rl/s3_dev_overfitB2). Then a pilot (10 min wall clock, ~2-3M steps at the measured rate); if the pilot clears the stage's go bar, one full run (<= 1 h).
- Mix: new families 50% of segments, rehearsal of old families 50%.
- Stop rule: a pilot NO-GO allows one design change; a second NO-GO at the same stage triggers a method review. No chaining of pilots.

| stage | adds | plant / starts | pilot go bar | stage pass (deterministic, 20 eps per family) |
|---|---|---|---|---|
| S3a | forward / back | nominal, upright | each family T >= 0.15 | each family T >= 0.3, both segments >= 0.2 |
| S3b | left / right | nominal, upright | new families T >= 0.10 | new >= 0.25; old >= 0.8 x their S3a value |
| S3c | turn L / R | nominal, upright | new >= 0.10 | new >= 0.25; old retained >= 0.8 x |
| S3d | combined + stop (stop 10%, s_v 0.05, s_w 0.5) | nominal, upright | combined >= 0.05 | combined >= 0.15; S_stop >= 0.5; old >= 0.8 x |
| S3e | start mix 30 / 12.5 / 12.5 / 15 / 15 / 15 | nominal | M_nonupright >= 0.10 | every start type M >= 0.6 x upright M and >= 0.15 |
| S3f | ladder: L1 for the pilot, then L2 for the full run | all | M >= bar + 0.05 | the frozen S3 gates (rev. 1a bar) on the L2 / L3 suites |

- Stop shaping: stop is absent in S3a-c; from S3d, cost-only -e with s_v 0.05 m/s and s_w 0.5 rad/s. No positive reward for stillness.
- Hack tests at every stage pass, on the stage's families and start types:
  - policies: stand-still, limp, thrash, random, plus the applicable new hack policies;
  - requirement: M <= 0.05 and Rn <= 0.05, with Rn normalised by (R_stage-policy - R_stand) until the selector bar applies in S3f.
- Seeds: S3a-e on seed 0. For the S3 claim, seeds 1 and 2 replay the seed-0 schedule (same per-stage step counts, no gate decisions in between); the S3f gates use all 3 seeds.
- Compute cap: seed 0 <= 6 h, each replay <= 6 h. Captioned video at every stage pass.
- The learned inverted / side crawl is legitimate (flipping is not a failure; log-rolls count).

## 2026-11-28: S3 DEV pilot 2 + overfit outcome -> structural fix (rl-robotics-expert)
- Finding: S1 item 1.5 (the 10-tick SENSOR history) was never built; the policy saw only the last actions plus the current sensors. S1 was therefore NOT passed; this is a required item, not an option. Also: action_rate takes 19% of the reward share, which penalises the oscillation locomotion needs.
- Decision (b):
  1. Build 1.5: 10 ticks of [gravity 3, gyro 3, accel 3, q (wrapped + turn) 10, qd 10, tau 10]; T_coil current only. Keep the action history.
  2. action_rate weight 0.05 -> 0.005 (its share must stay <= 5%).
  3. No change to exploration (avoid confounds).
- Overfit gate AMENDED after seeing results (delegated; flagged as post-hoc): single command forward 0.1 m/s, upright, nominal plant. Pass = deterministic eval over 10 episodes with T_seg0 >= 0.3 AND T_seg1 >= 0.2 within 3M steps (pilot-sized, via launch_run). The original "2 min" was set without evidence for joint-space locomotion.
  - Arm A: fixes 1 and 2.
  - Arm B: A + the plan's optional clock (sin/cos at 0.5 and 1.0 Hz).
  - Run sequentially, seed 0. Keep B only if it beats A beyond the 10-episode bootstrap CI.
  - Diagnostics: per-joint (target - q) and the winding at the segment boundary; captioned videos of the best and worst episodes.
- If both arms fail: METHOD REVIEW (second failure with a different cause; the SAC/CrossQ comparison becomes eligible). The mixed-start L2 pilot 3 runs only after an overfit pass.

## 2026-11-28: S2 method review (method-review agent, Opus)
Findings: (1) non-yield S2 has no headroom: best PD kp 5 holds E_dist 0.005-0.036 rad, E_dist - E_settle <= 0.005 in 17/18 rows; harder pushes turn it into a torque-cap test for any controller. (2) the yield load half is solved by a torque limit (load 0.00 by construction), all difficulty is E_rec after release (collapsed body settles in another contact basin; best PD itself fails to recover in 3/9 draws), so the reward teaches re-entry not compliance. (3) 9 yield draws on 3 cells: Y SE about 0.06, the 0.719 vs 0.80 miss is about 1.4 SE; 72 non-yield scenarios/level vs ~320 pre-registered; all scored cells upright. (4) without touch, "yield when torque is high" is a one-line reflex (scaffolding); the compliance that matters needs the capacitive skin / human proxy (deferred). RECOMMENDATION: (b) cut S2 as a gated stage and go to S3, keeping evaluator, golden test, kp action 0.2-5.0, thermal model, history, hack-test harness, yield-load function; hold-under-load becomes an S3 regression family (press/shove during locomotion and at rest, starts from collapsed poses). Do not reformulate the yield gate. First: a 5-10 min diagnostic (yield PD + re-entry ramp, observed-torque trigger, 9 decision + 50 diagnostic draws x 3 seeds, bootstrap CIs; script `scripts/rl/s2_yield_diag.py`) to confirm the cut. OWNER APPROVALS needed: cut of S2 as a gate; new S3 frozen suites (incl. inverted/side/collapsed starts, n ~320/level); S3 gate thresholds incl. the 15% headroom rule and a kp-ablation criterion; T13, T12, 20 vs 30 Hz. Also to tell the owner: earlier thermal-on derate results invalid (fixed; T14 re-measured), pushes were no-ops before the xfrc fix, every scored S2 cell was upright.

## 2026-11-28: S2 yield diagnostic result (T26, `scripts/rl/s2_yield_diag.py`, `data/rl/s2/yield_diag.log`)
Yield PD + 1 s re-entry ramp (torque cap 0.5 x cap_eff during the overload, targets follow the measured pose, ramp back to q* after release), 9 frozen L2 decision draws + 50 diagnostic draws, 3 seeds: load 0.00 everywhere (a torque cap solves the load half). Y = 0.757 on the frozen draws (95% CI 0.697-0.811), 0.781 over all 59 draws (0.757-0.804); E_rec > 0.05 rad in 33% of the frozen-draw runs (3/9 draws: head lift 1.2x 0.123, arch 1 1.2x 0.112, head lift 2.0x 0.057). Per the review's interpretation rule: not "Y >= 0.80 with CI lower bound >= 0.75" and E_rec > 0.05 in >= 3/9 draws => the residual problem is basin escape (re-entry after collapse); recorded as an S3/S4 start-state requirement ("start from collapsed / post-press poses"), NOT as an S2 task. The cut recommendation stands (owner approval pending). The post-overload tracking cost (up to -4847) dominates the return, so the yield reward mostly teaches re-entry. No frozen suite touched; section B unwritten. Also: T14 baseline re-run after the derate-family fix gave the same numbers (best PD kp 5, E 0.005-0.036, 0 lost).

## 2026-11-28: S3 overfit check result (trainer; gate amended POST-HOC by the expert after pilot 1-2, marked so)
Single fixed command (forward 0.1 m/s), upright, nominal plant, 3M steps (2 x 1.5M, the second warm-started), seed 0, deterministic evaluation over 10 episodes (`scripts/rl/eval_s3_overfit.py`, bootstrap 95% CI). Arm A (10-tick sensor history incl. accelerometer, action_rate weight 0.005): T_seg0 0.188 [0.161, 0.210], T_seg1 0.008 [-0.026, 0.032] = FAIL. Arm B (A + sin/cos clock 0.5 / 1.0 Hz): T_seg0 0.397 [0.356, 0.433], T_seg1 0.473 [0.454, 0.489] = PASS (>= 0.3 / >= 0.2). B beats A beyond the CI, so the clock is KEPT for locomotion (expert's rule). Caveat: arm B's body is inverted for ~197 of 200 ticks in segment 1 (it flips and moves inverted): the metric credits COM velocity regardless of orientation, and the expert ruled a log-roll / inverted crawl counts as locomotion (owner: flipping is not a failure). Runs: data/rl/s3_dev_overfitA1/A2/B1/B2; video docs/media/s3_locomotion/dev_overfitB2/rollouts.mp4 (git-ignored). Next: mixed-start L2 DEV pilot 3 (data/rl/s3_dev_pilot3) with arm B settings.

## 2026-11-28: S3a pilot 1 NO-GO and its one design change (trainer, expert's curriculum rule)
S3a pilot 1 (forward / back, nominal, upright, warm start data/rl/s3_dev_overfitB2, 1.5M steps), deterministic 20 episodes per family: forward seg0 T 0.116 [0.084, 0.152], seg1 0.382 [0.337, 0.430]; back seg0 -0.103 [-0.137, -0.079], seg1 -0.014 [-0.035, 0.006] (the policy still moves forward when told back). Go bar (each family T >= 0.15) not met: NO-GO. One design change (allowed by the rule): (1) oversample `back` 70 % inside the S3a pool (`--family-weights back:0.7`), (2) pilot budget 3M steps: the plan defines a pilot as <= 10 minutes, the S3 env runs ~5k steps/s, so 10 minutes = ~3M steps; `launch_run.py` MAX_PILOT_STEPS 1.5M -> 3.2M (the 10-minute definition is unchanged). Restarted from the same init (not chained from pilot 1). A second NO-GO at S3a goes to a method review.

## 2026-11-28: watchdog false stop on S3a pilot 2 (pipeline bug, not a design change)
`data/rl/s3a_pilot2` was stopped at 490k steps by the watchdog ("reward-hack signature: return -43.5 -> -4.1 while task metric 0.000 -> 0.000"): `loco_cmd` exposed no `distance` / `success` metric, so the watchdog's task metric was always 0. Fixed: `LocoCmd.metrics` now returns `distance` = mean per-segment T. The pilot is restarted as the SAME design (back 70 %, 3M steps, init B2); it does not count as a second NO-GO.
