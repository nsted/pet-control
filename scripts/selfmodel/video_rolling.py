"""Video: the searched ROLLING gaits (roll_travel objective under the 7 rad/s ramp, data/rl/gait_search/r7c/) on flat ground (8 s) and on rugged terrain (relief 8 cm, 10 s), next to the rugged-curriculum forward gait (which also rolls).
Caption: gait, terrain, distance covered (straight-line from the start), t. docs/media/edge_sensing/terrain/rolling_gaits.mp4
"""

from __future__ import annotations

import glob
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from petctl.rl.cpg import CPG
from petctl.rl.video import burn_caption_wrapped
from petctl.selfmodel.render import VideoWriter
from petctl.sim.model_builder import BuildParams, PetSim
from petctl.sim.terrain import generate_rugged

DT, SEED = 0.05, 700000
OUT = Path("docs/media/edge_sensing/terrain/rolling_gaits.mp4")


def main() -> None:
    gaits = {}
    for f in sorted(glob.glob("data/rl/gait_search/r7c/roll_travel_n11_s*.json")):
        gaits[f"ROLLING gait, seed {Path(f).stem[-1]}"] = json.load(open(f))["params"]
    gaits["CURRICULUM forward gait (also rolls)"] = json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_rugged(0.0, 0)))
    m, d = sim.model, sim.data
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld); m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera(); cam.distance, cam.elevation = 2.0, -30.0
    vw = VideoWriter(OUT, (1280, 720), 20)
    for label, p in gaits.items():
        for amp, secs in ((0.0, 8.0), (0.08, 10.0)):
            sim.set_terrain(generate_rugged(amp, SEED))
            rend = mujoco.Renderer(m, height=720, width=1280)
            sim.step(np.zeros(10), 0.8)
            cpg = CPG(10, smooth_hz=0.0); cpg.reset(np.array(p), 0.0)
            fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
            com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
            cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
            prev = sim.joint_pos().copy()
            for i in range(int(secs / DT)):
                prev = prev + np.clip(cpg.step(DT, np.array(p)) - prev, -7.0 * DT, 7.0 * DT)
                sim.step(prev, DT)
                com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
                cam.lookat[:] = com
                rend.update_scene(d, camera=cam)
                cap = (f"{label} | terrain: {'flat' if amp == 0 else f'rugged, relief {amp * 100:.0f} cm'} | straight-line distance from the start: {float(np.linalg.norm((com - com0)[:2])) * 100:3.0f} cm | t = {(i + 1) * DT:4.1f} s")
                vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
            rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
