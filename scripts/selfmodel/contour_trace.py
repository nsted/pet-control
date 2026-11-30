"""Diagnostic: distance from the head to the cylinder surface over time in contour-following episodes (balanced hand timings, arc gaits), to see HOW contact is lost."""
import math, sys
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
import contour_follow_arc as CA  # noqa: E402
from obstacle_sim_r7 import ObstacleSceneR7  # noqa: E402
from r7_gaits import R7Gaits  # noqa: E402
from retreat_search import bearing_side  # noqa: E402

DT = 0.05
for r, seed in ((0.12, 1), (0.12, 2), (0.18, 3), (0.06, 4)):
    sc = ObstacleSceneR7(0, obs=(("cyl", 0.0, 0.0, 0.0, r, r),), walls=())
    sc.gaits = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sim, d, g = sc.sim, sc.sim.data, sc.gaits
    rng = np.random.default_rng(seed)
    sim.reset(); phi = float(rng.uniform(0, 2 * math.pi)); rr = r + 0.10
    hd = phi + math.pi + math.radians(40.0); d.qpos[0], d.qpos[1] = rr * math.cos(phi) - 0.095 * math.cos(hd), rr * math.sin(phi) - 0.095 * math.sin(hd)
    d.qpos[3:7] = [math.cos(hd / 2), 0, 0, math.sin(hd / 2)]
    sim.step(np.zeros(10), 0.8); g.reset(sim.joint_pos())
    for _ in range(200):
        sim.step(g.step_named("forward"), DT)
        if sc.contacts()[0] >= 1: break
    side = bearing_side(sc)
    t_fc, t_ta, t_ff, t_tt = 1.0, 0.8, 1.0, 0.8
    t_in, mode_c, row = 0.0, True, []
    for i in range(int(40 / DT)):
        c = sc.contacts()[0] > 0
        if c != mode_c: mode_c, t_in = c, 0.0
        tf, tt = (t_fc, t_ta) if c else (t_ff, t_tt)
        away, toward = ("arc_right" if side > 0 else "arc_left"), ("arc_left" if side > 0 else "arc_right")
        name = "forward" if (t_in % (tf + tt)) < tf else (away if c else toward)
        sim.step(g.step_named(name), DT); t_in += DT
        if i % 40 == 0:
            h = d.xipos[sim.m0_id][:2]; row.append(f"{math.hypot(*h) - r:+.2f}")
    print(f"r={r} side={side:+.0f} head-to-surface distance (m) every 2 s from first contact:", " ".join(row))
