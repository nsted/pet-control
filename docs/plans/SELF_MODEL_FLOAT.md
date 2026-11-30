# Self-model in free space (SSL, floating plant)

Branch `feat/self-model-float` (from `feat/rl-restart`). Status: DESIGN, nothing built. Written 2026-11-29 after the owner Q&A; every row of "Decisions" is the owner's answer unless marked proposal.

## Goal
The sim robot floats (no ground, no gravity), moves its actuators, and learns a **self-model** from proprioception only: how its actions change its own state, and, if identifiable, its own shape (in the spirit of Bongard et al. 2006 and Kwiatkowski & Lipson 2019). This is the first non-RL paradigm on the learner-agnostic foundation, so it is also the test of that foundation's Predictor interface.

## Decisions (owner, 2026-11-29)
| Topic | Decision |
|---|---|
| Training input | Proprioception only: measured joint position / velocity / torque (MIT reply), commanded targets, tail IMU gyro and accelerometer. No external view. Self-contact is NOT sensed capacitively (the skin responds to humans only); it can only show up in the motor reply. |
| Shape ground truth | Privileged sim truth (link poses, occupancy), used for **evaluation only**, never as training input. |
| Data collection | Random babbling first (baseline), then Bongard-style active selection (ensemble of competing models, act where they disagree). |
| Physics | Self-collision on, no joint angle limits, 0.5 N.m torque cap and thermal model kept. |
| Repo | New branch off `feat/rl-restart`; minimal foundation slice only. |
| Robot | Fixed: 11 modules, 10 joints (owner, 2026-11-26). |

## Physics facts that shape the design
- **No gravity means no "down".** The accelerometer reads about zero away from contact and actuation reactions. Orientation is only available by integrating the gyro (drifts) or from privileged truth. Self-model targets must therefore be **in the body frame** (e.g. link poses relative to the head), never world frame.
- **Free body, momentum conserved.** Joint motion rotates and translates the whole body (the base is not held). The IMU and the reaction on the other links carry information about link inertias and geometry; this is the main route to shape without contact.
- **Twist chain.** Axes at 45 deg to the chain, neighbours 90 deg apart: shape is fixed by 10 joint angles plus the link geometry. A kinematic self-model from joint angles to body-frame link poses is a well-posed target. Whether the geometry can be recovered from proprioception alone is the open scientific question; self-contact (curling into itself) is the likely strongest signal.
- Joint angles are multi-turn and unbounded: represent angles as sin/cos plus wrapped value; do not assume a range.

## Layering (owner, 2026-11-29)
The SSL self-model is **layer 1**. Later RL layers observe **the SSL output plus raw motor feedback** (MIT reply: position, velocity, torque, temperatures). Consequences:
- **`features()` is a first-class contract**, not a side output: fixed dimension, documented channels, version number, body-frame only. RL layers depend on it by `predictor_run_id` recorded in their manifest (never by copying files).
- **Frozen by default.** An RL layer consumes a frozen layer 1 (stable observation distribution, comparable runs). Fine-tuning layer 1 under RL loss is a separate, explicitly named experiment.
- **Raw feedback stays visible to the RL layer**, so a layer-1 failure cannot hide information the policy would otherwise have. Ablation required for every RL layer: raw feedback only vs raw + SSL features, at equal budget. This is the test that the self-model earns its place.
- **Plant mismatch is the main risk.** Layer 1 is trained floating (no gravity, no ground); RL layers will run with gravity and ground contact. Kinematic outputs (body-frame link poses, joint-to-pose map, self-contact) should transfer; dynamic predictions (accelerations, momentum coupling) will not. So `features()` must be split into **gravity-independent** and **plant-dependent** groups, and the manifest records the layer-1 fingerprint next to the layer-N fingerprint. Plan: first RL layer uses only the gravity-independent group; measure the transfer gap (layer-1 pose error on logged ground data) before relying on the rest. Possible fix if the gap is large: continue layer-1 training on logged data from the target plant, as a new run.
- **Layer 1 runs on policy data from later layers too.** The on-by-default transition log (with behaviour-policy id) lets layer 1 be retrained on the data RL layers generate, which also covers the ground plant.
- Which RL task is layer 2 is not decided; its gates are written over metrics and baselines per the foundation contract, independent of SSL.

## Swap rule: sim self-model now, real-robot self-model later (owner, 2026-11-29)
Scope for now: sim only. Later a new SSL is trained on the real robot and replaces the sim one. For that swap to work:
- RL layers consume only **grounded `features()`** (body-frame module poses in cm, self-contact flags, predicted joint response), never the model's hidden latent: latents of separately trained networks are unrelated.
- Layer 1 inputs are limited to channels the real robot has (motor reply, commanded targets, IMU; the capacitive skin senses humans only and is not a layer-1 input). No privileged sim signal may enter the model; the manifest lists the input channels and a test checks them.
- Real-robot labels for the pose head come from the CAD forward-kinematics function applied to the real joint angles (no sim truth exists there); a wrong CAD would mislead them, so check it by photo or mocap.
- RL layers are trained with noise and bias on the features and are expected to need a short fine-tune after the swap; a new layer-1 run is a new `predictor_run_id`.
- Deferred, not dropped: variants (exact CAD, perturbed CAD, from-scratch, CAD plus learned residual) and the wrong-CAD test.

## Visible output: the estimated 3D body (owner, 2026-11-29)
Layer 1 must emit a **3D model of its own body estimate** that can be compared by eye with the truth. Design:
- **Output head ("body decoder"):** from the model's latent or features, predict, in the **head body frame**, (a) a 6-DoF pose for each of the 11 modules and (b) a shape estimate. Proposal: shape as per-module prism parameters (the modules are triangular prisms, so a few numbers each) plus a fallback point cloud / occupancy grid for anything the parametric form cannot express. The decoder is trained only from what the model can know; the sim truth is never an input.
- **Truth is for display and scoring only.** The same decoder head is the thing scored in E2 (cm error per module), so the picture and the number cannot disagree. Training labels for this head are an open question and must stay honest: either it is a probe trained on privileged labels AFTER the model is frozen (the model itself never sees shape), or it is trained self-supervised (e.g. through prediction of self-contact and IMU response). Both versions get rendered, labelled which is which.
- **Viewer:** Rerun (already a project dependency). One scene with the true body as a solid mesh and the estimate as a translucent ghost (or wireframe), per-module error colour, a time slider over training checkpoints, and a panel of the uncertainty (ensemble spread from E3) as blur or colour. Static, replayable `.rrd` per run saved in the run directory, so it can be opened later without re-running anything.
- **Cadence:** rendered at every evaluation checkpoint of a run and at the end, from held-out configurations (not the babbling distribution), plus a few hand-picked poses: straight, curled with self-contact, twisted. Early checkpoints should look wrong; that trajectory is the interesting figure.
- **Honesty rule:** the viewer shows the estimate even when it is bad, and the same figure is generated for the baselines (E0), so "it learned shape" is judged against "mean body shape" and "forward kinematics from joint angles only".

## Foundation pieces this needs (minimal slice)
1. **Plant profile `float_v1`** (provisional): `BuildParams.floating=True` (no floor geom, gravity zero), n_modules 11, self_collide on, caps and thermal as now, 20 Hz control as now. Named immutable profile file plus fingerprint stored with every run.
2. **Run directory** `data/rl/runs/<date>_<name>/` with `manifest.json` (profile name + fingerprint, git commit, seeds, interface versions).
3. **Transition logger** (env wrapper): one row per tick: raw proprioception, action, privileged truth, episode id, behaviour-policy id (and log-prob when it has one), fingerprint. On by default, compressed shards, with a retention rule.
4. **Predictor protocol**: `predict(raw_obs_history) -> {target, horizon: value}` and `features()`; scored on held-out transition logs, not in closed loop.
5. **Body viewer:** Rerun script `scripts/rl/view_self_model.py <run dir>` rendering truth vs estimate (see Visible output), writing `<run dir>/viewer/*.rrd`.
6. **Evaluator** entry point `evaluate(artifact, suite, profile)`; golden test that reproduces a known number so the harness is trusted.

Out of scope until a second paradigm needs it: plugin registry, overnight chain runner, Archive protocol, the repo-wide legacy archive.

## Self-model experiments (proposed, owner to approve before running)
- **E0 baselines:** predict-no-change; linear model; per-joint independent model. A learned model must beat all three on held-out data.
- **E1 forward model:** (state history, action) -> next proprioception, multi-step rollout error at horizons 1, 5, 20 ticks.
- **E2 shape readout:** from the E1 latent (or features), predict body-frame link poses and self-contact. Metric: link position error in cm on held-out joint configurations, plus contact-event AUC. Privileged truth is used only for scoring (and for a probe trained after the model is frozen, so the model itself never saw shape labels).
- **E3 active selection (Bongard):** ensemble of K models; choose each babbling segment to maximise ensemble disagreement. Compared with E1 at an equal data budget.
- **E4 damage (later):** change a link (mass, length, a locked joint) mid-run and measure how fast the model detects and recovers.
- Holdouts: held-out joint configurations AND held-out motion types, so success is not memorising the babbling distribution.

## Open items
- Which sensor channels `PetSim` exposes today (names in `PetSim.sensor`) versus what the real robot has; the floating profile must not leak privileged channels into the input.
- The motor model is still the GL40 profile (T13: GIM3505-8 delay, friction, inertia unmeasured). Free-space data will encode that wrong plant; treat results as provisional and re-run on the corrected profile.
- 20 vs 30 Hz and the joint-rate limit are owner decisions; `float_v1` uses today's values.
- Decided: the self-model feeds RL layers as observation features (see Layering). Open: the `features()` dimension and its gravity-independent / plant-dependent split, to be fixed after E1/E2 show what the model can represent.
- Streaming `observe(transition)` hook for online learning (lifelong learning-progress rewards): not in the slice; add if E3 needs online updates.

## Risks
- Shape may be unidentifiable from proprioception alone; the honest result may be "kinematics yes, geometry only with self-contact". Report that, don't tune until it looks good.
- Babbling in free space may rarely produce self-contact; track contact rate as a data-quality metric.
- Random actions at the torque cap heat the motors; the thermal model will throttle data collection.

## Status (2026-11-29, first slice built)
Built: `floating` plant option, profile `config/plants/float_v1.json` (locked, fingerprinted), run directories with manifests, babbling collector, transition logger, raw-channel featuriser, self-model + probes, Predictor protocol, one evaluator, Rerun-free MuJoCo videos with an estimate ghost, tests (`tests/test_selfmodel.py`). Deviation from the expert's plan: a thin `FloatEnv` over `PetSim`, not an adapter over `PetEnv` (PetEnv is task/reward-bound; nothing to adapt for a no-reward floating plant).

First findings (run `ssl1`, babble1, held-out motion type, position error of module COMs in the head frame; rotation numbers of that run are invalid, see manifest):
- Mean body shape 14.2 cm; probe on the SSL encoder (next-state prediction only) 11.9 cm; MLP probe on joint angles 3.6 cm; raw-history probe 3.6 cm.
- Conclusion: a latent trained only to predict the next proprioceptive state does not retain body shape (the prediction does not need it). Shape is recovered by a labelled probe on the joint angles, not from that latent.
- A structured chain probe (single-axis joints, 15 numbers per joint, fitted to poses) reached 0.01-0.7 cm on a quick training-sample check; held-out result is in the ssl2 run.
- Self-contact: 36 % of babbling ticks have at least one module in contact, so the label is informative; AUC from the SSL latent 0.84 held-out vs 0.93 from raw history.

### Results, run `ssl2` (babble2, valid rotation), 2026-11-29
Held-out motion type (pose-hold jumps, never trained on); position = mean module COM error in the head frame, rotation in degrees, contact = AUC.

| Readout | Val pos (cm) | Held-out pos (cm) | Held-out rot (deg) | Held-out contact AUC |
|---|---|---|---|---|
| Mean body shape (baseline) | 14.5 | 14.2 | 104.8 | 0.68 |
| Probe on the SSL latent (next-state prediction only) | 11.7 | 12.0 | 94.7 | 0.84 |
| MLP probe on raw history | 1.9 | 3.7 | 46.3 | 0.93 |
| MLP probe on joint angles | 1.9 | 3.6 | 47.1 | 0.90 |
| **Fitted joint chain (15 numbers per joint, from joint angles)** | **0.19** | **0.09** | **1.9** | (contact: separate head, 0.93) |

- Forward model (E1), one step ahead, normalised MSE (1 = predicting the mean): beats no-change on every channel; roughly ties ridge regression (q 0.063 vs 0.059, accel 0.75 vs 0.74 held-out). Next-state prediction is not hard enough to separate a network from a linear model at this horizon; multi-step rollouts and contact events are where it should matter.
- The chain recovers the body geometry from poses with ~150 numbers and generalises across motion types (the MLP does not: 1.9 -> 3.7 cm). The chain needs LABELLED poses; label-free identification of the geometry from proprioception alone (e.g. via momentum conservation and the tail gyro in free space) is the open research question and is not done.
- `SelfModelPredictor` (chain poses + contact head) scored through `evaluate()` reproduces the training script's numbers (golden test).

### Run `ssl3_recon` (same data, plus a sin/cos(q) reconstruction term, weight 1.0)
| Readout (held-out) | ssl2 (pure next-state) | ssl3_recon |
|---|---|---|
| Probe on the SSL latent, position (cm) | 12.0 | 4.5 |
| Probe on the SSL latent, contact AUC | 0.84 | 0.90 |
| One-step accel NMSE (model; no-change = 1.01) | 0.75 | 1.08 (worse than no-change) |

Forcing the latent to keep the joint configuration makes the shape probe work (4.5 cm, about as good as the raw-history MLP at 3.7 cm) but it reconstructs part of the input, so it is a weak form of self-supervision, and it costs forward-prediction quality on held-out motion. It does not beat the fitted chain (0.09 cm). Decision pending: which latent, if any, RL layers should see; for now `features()` uses the chain poses and contact head (grounded, body frame, gravity-independent).

## Label-free identification (E2b, 2026-11-29)
Goal: recover the body (shape) from proprioception alone, no pose labels. Method (`petctl/selfmodel/ident.py`, `scripts/selfmodel/ident_label_free.py`): a free-floating body starting at rest has total angular momentum 0, so for a candidate body (the joint-chain geometry from `ChainProbe` plus one shared module inertia) the head's angular velocity follows from the measured joint angles and rates (Theta w_h = -sum(I_k w_k_rel + m r_k x v_k_rel)), hence the tail gyro. Fit the geometry so the predicted gyro matches the measured one; truth is used only to score.

**Plant finding: `float_v1` does not conserve momentum.** Its `implicitfast` integrator at dt = 2 ms leaks angular momentum (|L| up to 0.43, COM drifting at 0.37 m/s in fast babbling) although nothing external acts; the error shrinks with dt, is not from collisions, armature, friction or delay, and vanishes with RK4. New immutable profile `float_v2` = v1 + RK4 (about half the speed, 970 ticks/s); `BuildParams.integrator` added (default unchanged; fingerprints of older profiles stay valid via `LATE_DEFAULTS`). Anything that depends on momentum or dynamics should use v2. This probably affects the ground sims' fidelity in fast motion too (not checked).

**Physics oracle (validates the model before any fitting):** with the labelled chain and the true module inertia, the L = 0 model explains 99.9 % of the tail-gyro variance on `float_v2` (NMSE 0.0008 sine, 0.0015 walk, 0.0011 holds); on `float_v1` only 79-97 % because of the integrator leak. Test: `test_physics_oracle_known_geometry_explains_gyro`.

**Known gauges of the gyro signal** (scoring aligns for them): the orientation of the head frame, mirror chirality, and the overall length scale (it cancels out of w_h). Scoring = similarity alignment (rotation / reflection / scale fitted on validation poses) plus gauge-free pairwise joint-axis angles. The accelerometer (units of m/s^2) or the motor torque would fix the scale; not used yet.

### Result: label-free identification works (run `ident1`, babble3 on `float_v2`, 2026-11-29)
Fit on 510 training episodes (10 joint-chain geometries x 15 numbers plus one shared module inertia), loss = tail-gyro error only, 4 random restarts x 3000 steps, restart chosen by validation gyro error (no labels).

| | Value |
|---|---|
| Validation gyro error (fraction of signal energy), all 4 restarts | 0.0010, 0.0010, 0.0013, 0.0010 |
| Body-model position error vs truth, after similarity alignment (validation poses) | 1.00 cm mean (per module 0.75-1.37 cm) |
| Same on HELD-OUT motion type (pose-hold jumps) | 1.08 cm |
| Pairwise joint-axis angle error (gauge-free) | 0.7 deg |
| Recovered length scale | 0.195 (the fit is 5.1x too large; the gyro cannot see absolute length, as predicted) |
| Labelled chain for comparison (`ssl2`) | 0.09 cm |

Caveats, all of which matter: (1) alignment (rotation, reflection, scale: 7 numbers) is fitted on validation poses, so truth sets the gauge but not the shape; (2) only the selected restart was scored (the others were not saved, so I cannot yet say all restarts find the same shape, only that all reach the same gyro error); (3) sim only, `float_v2`: exact momentum conservation is what makes this work, and the real robot has contacts with air, cables, imperfect IMU timing and unmodelled rotor coupling; (4) the fit assumes identical module masses and one shared diagonal inertia; (5) module orientation was not scored; (6) absolute scale needs another signal (accelerometer or motor torque) or one known length; (7) the head frame's orientation relative to the tail IMU comes from the fit and is not checked against the real IMU mounting. Video: `docs/media/self_model/float_v2/20261129_ident1/learning_own_body_ident1.mp4`.

Next candidates: score all restarts; fit scale from the accelerometer; recover module masses and inertia separately; noise and IMU timing realism; then feed `features()` from the label-free chain (it has the same interface: poses in the head frame up to the gauge).

## What was given vs learned (clarification, 2026-11-29)
The label-free run (`ident1`) learns VALUES inside a structure I supplied: a serial chain of 11 rigid bodies joined by 10 single-axis hinges, joint k between module k-1 and k (the data's joint numbering), identical modules with one shared inertia, rigid-body physics with zero total angular momentum, IMU on the tail. The model has no surface or prism shape (the boxes in earlier videos were drawn at the sim's size, not learned; the "equivalent inertia box" 3.4 x 3.2 x 2.4 cm vs the sim's 2.9 x 3.5 x 1.75 cm is all it holds about extent) and no contact geometry. Model-only renders: `scripts/selfmodel/view_learned_model.py`, outputs `learned_model_only.mp4`, `learned_vs_truth.png`, `equivalent_box.png`.

Ladder of what could be learned instead of given: (1) geometry values [done, 1.0 cm]; (2) joint ORDER; (3) branching / which modules a joint moves, and hinge-ness; (4) no assumed structure, competing models, active experiment selection.

### Rung 2 result: the joint order is identifiable from the tail gyro (runs `perm_*`, 1 restart x 1200 steps each)
| Order told to the model | Validation gyro error |
|---|---|
| correct | 0.12 % |
| swap joints 4 and 5 | 13.7 % |
| swap joints 8 and 9 | 36 % |
| 3 random orders | 72-85 % |
Caveat: single short fit per order; a longer fit might narrow the gap for wrong orders, but a 100x gap for one swap says the data carries the order.

### Rung 4 experiment 1: Bongard-style structure search (`scripts/selfmodel/structure_search.py`)
Population of 6 candidate bodies (joint order + geometry), each predicting the tail gyro under L = 0. Each round: pick the next movement ('active': the one among 24 candidate babbles where the candidates disagree most about the gyro; 'random': control), run it in the sim, refit all candidates on all data, try 2 swap mutations each. 12 rounds, 160-tick segments, same starting data for both arms, 2 seeds. Reported: gyro error and how many chain positions hold the right joint (truth used only to report). Still assumed: hinge joints, serial chain, tail IMU, the physics.

### Rung 4 results (2026-11-29): the joint order was NOT discovered by either search; honest negatives
Both were run on `float_v2`, truth used only to report positions right. For reference the correct order reaches 0.12 % gyro error.

**(a) Swap-search population, active vs random experiment choice** (`structure_search.py`, 12 rounds, 2370 ticks, 6 candidates, 2 seeds per arm):
| arm / seed | gyro error start -> end | positions right start -> end (best ever) |
|---|---|---|
| active 0 | 61 % -> 28 % | 0 -> 5 (5) |
| active 1 | 45 % -> 40 % | 1 -> 1 (4) |
| random 0 | 61 % -> 24 % | 0 -> 2 (3) |
| random 1 | 45 % -> 34 % | 1 -> 2 (4) |
No arm found the order. Active selection showed no reliable advantage (2 seeds; better on positions in one seed, worse on gyro error in both). Candidates ended near the diagonal with locally swapped pairs, so the search was the bottleneck: 24 random swap trials of 120 refit steps cannot cover the order space, and a single swap costs ~100x in error, which makes the signal sharp but the search hard. Video: `docs/media/self_model/float_v2/20261129_ss_active0/structure_search_swap12.mp4`.

**(b) Soft permutation (Sinkhorn) learned jointly with the geometry** (`learn_order_soft.py`, 4000 steps, 200k ticks, 3 seeds): 0/10 positions right in all seeds, hardened-order gyro error 68-87 %. While the assignment is soft the fit looks good (soft error 3-20 %) because blending joint angles imitates a geometry without choosing an order; hardening destroys it. Needs an entropy / permutation penalty from the start (untested).

Open options: steepest-descent over the full 45-swap neighbourhood with short refits (about 3 min per step), a hard-permutation penalty in the relaxation, a richer signal (accelerometer or torque) to sharpen the order, or constructing the order position by position. Not decided.
