# Rough-terrain gaits (hills and valleys, no large flat sections)

Owner request 2026-11-30 (after the contour-following run finishes): augment the gaits to handle difficult settings, including rough terrain such as hills and valleys without large flat sections.
Terrain generator: `petctl/sim/terrain.py` (`generate_terrain(level, seed, rolling=True)`: signed three-octave relief, slopes up to 20 deg x level, peak +-9 cm x level, only the 0.45 m start disk flat;
also ridges, rings, dunes). Deployable limits as before (7 rad/s joint-target ramp, 0.5 N.m cap, n = 11). Gaits stay scaffolding (search), see `docs/PET_PURPOSE.md`; the sensing-and-selection step is where
action-perception inseparability comes in.

## Stages
- [x] 0. Baseline (done 09:50): the r7 library on rolling terrain at levels 0 / 0.35 / 0.7 / 1.0 (`scripts/selfmodel/terrain_baseline.py`, 12 unseen terrains per level). Flipping is not a failure (rolling gaits flip by design): read speed and stuck rate.
- [ ] 1. Terrain-robust gaits: CMA-ES per objective (forward, reverse, left, right; turns first if the baseline shows they degrade) on a mixture of rolling terrains (levels 0.5 / 0.8 / 1.0, fresh terrains each generation, warm start from the library), score = mean speed along the heading with a stuck penalty; compare with the library on 24 fresh terrains per level (`scripts/selfmodel/terrain_gait_search.py`).
- [ ] 2. Harder families beyond hills and valleys: dunes (loose sand, low friction), ridge rings, mixed friction tiles; same search, same fresh-terrain protocol.
- [ ] 3. Sensing and selection: proprioceptive roughness / tilt features (IMU gravity direction, torque variance, tracking error) decide between the flat gait and the terrain gait; end-to-end measure on mixed arenas (flat patches + hills).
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
