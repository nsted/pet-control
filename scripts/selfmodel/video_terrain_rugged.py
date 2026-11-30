"""Video: the flat-tuned LIBRARY gait versus the CURRICULUM gait on the same rugged terrain (dense hills, valleys, flats; `generate_rugged`), 14 s each, from the flat start disk:
forward at 4 / 8 / 12 cm of relief and the right sidestep at 8 cm. Driven exactly as the evaluation (open-loop CPG, 7 rad/s ramp). Caption: gait, relief, distance covered along the gait direction.
docs/media/edge_sensing/terrain/terrain_rugged.mp4
"""

from __future__ import annotations

import glob
import json
import math
import sys
from pathlib import Path

import mujoco
import numpy as np

from petctl.rl.cpg import CPG
from petctl.rl.video import burn_caption_wrapped
from petctl.selfmodel.render import VideoWriter
from petctl.sim.model_builder import BuildParams, PetSim
from petctl.sim.terrain import generate_rugged

DT = 0.05
OUT = Path("docs/media/edge_sensing/terrain/terrain_rugged.mp4")
PLAN = (("forward", 0.04), ("forward", 0.08), ("forward", 0.12), ("right", 0.08))
SEED = 300000


def params(obj: str) -> tuple[list[float], list[float]]:
    lib = max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{obj}_n11_s*.json")), key=lambda d: d["score"])["params"]
    lad = json.loads(Path(f"data/selfmodel/terrain_curriculum_{obj}.json").read_text())["ladder"][-1]["params"]
    return lib, lad


def main() -> None:
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_rugged(0.0, 0)))
    m, d = sim.model, sim.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld)
    m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation = 2.0, -35.0
    vw = VideoWriter(OUT, (W, H), 20)
    for obj, amp in PLAN:
        lib, lad = params(obj)
        for label, p in (("LIBRARY gait (flat-tuned)", lib), ("CURRICULUM gait (learned on rugged terrain)", lad)):
            sim.set_terrain(generate_rugged(amp, SEED))
            rend = mujoco.Renderer(m, height=H, width=W)                     # after the terrain is written (the heightfield is uploaded at creation)
            sim.step(np.zeros(10), 0.8)
            cpg = CPG(10, smooth_hz=0.0); cpg.reset(np.array(p), 0.0)
            fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
            left0 = np.array([-fwd0[1], fwd0[0]])
            direction = fwd0 if obj == "forward" else -left0
            com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
            cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
            prev = sim.joint_pos().copy()
            for i in range(int(14.0 / DT)):
                prev = prev + np.clip(cpg.step(DT, np.array(p)) - prev, -7.0 * DT, 7.0 * DT)
                sim.step(prev, DT)
                com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
                cam.lookat[:] = com
                rend.update_scene(d, camera=cam)
                along = float((com - com0)[:2] @ direction) * 100
                cap = (f"Rugged terrain: dense hills, valleys and flats, relief {amp * 100:.0f} cm | gait: {'FORWARD' if obj == 'forward' else 'SIDESTEP RIGHT'} | {label} | "
                       f"covered along the gait direction: {along:+.0f} cm | t = {(i + 1) * DT:4.1f} s")
                vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
            rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
