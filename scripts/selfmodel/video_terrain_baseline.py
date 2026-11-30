"""Video: the deployable gaits on ROLLING terrain (hills and valleys), each 14 s from the flat start disk: forward at levels 0.35 / 0.7 / 1.0 and sidestep left at 1.0 (the baseline's worst cases).
Caption = gait, terrain level, distance covered along the start heading. docs/media/edge_sensing/terrain/terrain_baseline.mp4
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from r7_gaits import R7Gaits  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402
from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402
from petctl.sim.terrain import generate_terrain  # noqa: E402

DT = 0.05
OUT = Path("docs/media/edge_sensing/terrain/terrain_baseline.mp4")
PLAN = (("forward", 0.35), ("forward", 0.7), ("forward", 1.0), ("left", 1.0))


def main() -> None:
    g = R7Gaits(["data/rl/gait_search/r7", "data/rl/gait_search/r7b"])
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_terrain(0.0, 0, rolling=True)))
    m, d = sim.model, sim.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld)       # low sun: slopes show as light and dark faces (relief of a few cm is invisible under a high sun)
    m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation = 2.4, -28.0
    vw = VideoWriter(OUT, (W, H), 20)
    for name, level in PLAN:
        sim.set_terrain(generate_terrain(level, 5000, rolling=True))
        rend = mujoco.Renderer(m, height=H, width=W)                       # created AFTER the terrain is written: the renderer uploads the heightfield once, at creation
        sim.step(np.zeros(10), 0.8)
        g.reset(sim.joint_pos())
        com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
        fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
        left0 = np.array([-fwd0[1], fwd0[0]])
        cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
        for i in range(280):
            sim.step(g.step_named(name), DT)
            com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
            cam.lookat[:] = com
            rend.update_scene(d, camera=cam)
            disp = (com - com0)[:2]
            along = float(disp @ (fwd0 if name == "forward" else left0)) * 100
            cap = (f"Rolling terrain (hills and valleys), deployable gait library | gait: {'FORWARD' if name == 'forward' else 'SIDESTEP LEFT'} | terrain level {level:.2f} "
                   f"(slopes up to {20 * level:.0f} deg, relief +-{9 * level:.0f} cm) | covered along the gait direction: {along:+.0f} cm | t = {(i + 1) * DT:4.1f} s")
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
        rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
