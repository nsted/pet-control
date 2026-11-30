# Rough-terrain gaits (hills and valleys, no large flat sections)

Owner request 2026-11-30 (after the contour-following run finishes): augment the gaits to handle difficult settings, including rough terrain such as hills and valleys without large flat sections.
Terrain generator: `petctl/sim/terrain.py` (`generate_terrain(level, seed, rolling=True)`: signed three-octave relief, slopes up to 20 deg x level, peak +-9 cm x level, only the 0.45 m start disk flat;
also ridges, rings, dunes). Deployable limits as before (7 rad/s joint-target ramp, 0.5 N.m cap, n = 11). Gaits stay scaffolding (search), see `docs/PET_PURPOSE.md`; the sensing-and-selection step is where
action-perception inseparability comes in.

## Stages
- [ ] 0. Baseline: the r7 library on rolling terrain at levels 0 / 0.35 / 0.7 / 1.0 (`scripts/selfmodel/terrain_baseline.py`, 12 unseen terrains per level). Flipping is not a failure (rolling gaits flip by design): read speed and stuck rate.
- [ ] 1. Terrain-robust gaits: CMA-ES per objective (forward, reverse, left, right; turns first if the baseline shows they degrade) on a mixture of rolling terrains (levels 0.5 / 0.8 / 1.0, fresh terrains each generation, warm start from the library), score = mean speed along the heading with a stuck penalty; compare with the library on 24 fresh terrains per level (`scripts/selfmodel/terrain_gait_search.py`).
- [ ] 2. Harder families beyond hills and valleys: dunes (loose sand, low friction), ridge rings, mixed friction tiles; same search, same fresh-terrain protocol.
- [ ] 3. Sensing and selection: proprioceptive roughness / tilt features (IMU gravity direction, torque variance, tracking error) decide between the flat gait and the terrain gait; end-to-end measure on mixed arenas (flat patches + hills).
- [ ] 4. Integrate into the runtime layer (`R7Gaits`: terrain variants and a selector) and the videos.
