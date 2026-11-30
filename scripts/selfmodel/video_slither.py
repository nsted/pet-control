"""Video: slither versus the library and curriculum forward gaits on the same rugged terrain (relief 6 cm, 12 s each): the library gait, the rugged-curriculum gait, the pure planar slither searched on rugged 6 cm
(parameters as printed by slither_search.py, rounded to 2 decimals, twist amplitude 0). docs/media/edge_sensing/terrain/slither_vs_library.mp4
"""

from __future__ import annotations

import glob
import json
import math
from pathlib import Path

import mujoco
import numpy as np

from petctl.rl.cpg import CPG, PARAM_NAMES
from petctl.rl.video import burn_caption_wrapped
from petctl.selfmodel.render import VideoWriter
from petctl.sim.model_builder import BuildParams, PetSim
from petctl.sim.terrain import generate_rugged

DT, SEED, AMP = 0.05, 300000, 0.06
OUT = Path("docs/media/edge_sensing/terrain/slither_vs_library.mp4")
SLITHER = {"f": 1.72, "dphi": -1.1, "a_yaw": 1.47, "taper_yaw": 0.61, "b_yaw0": -1.3, "b_yaw1": 3.73, "b_twist0": -0.03, "b_twist1": 2.8}


def main() -> None:
    lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    lad = json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]
    sl = [SLITHER.get(k, 0.0) for k in PARAM_NAMES]
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=generate_rugged(0.0, 0)))
    m, d = sim.model, sim.data
    m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld); m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera(); cam.distance, cam.elevation = 2.0, -35.0
    vw = VideoWriter(OUT, (1280, 720), 20)
    for label, p in (("LIBRARY gait (flat-tuned)", lib), ("RUGGED-CURRICULUM gait", lad), ("PURE SLITHER (planar wave, twist amplitude 0) searched on rugged terrain", sl)):
        sim.set_terrain(generate_rugged(AMP, SEED))
        rend = mujoco.Renderer(m, height=720, width=1280)
        sim.step(np.zeros(10), 0.8)
        cpg = CPG(10, smooth_hz=0.0); cpg.reset(np.array(p), 0.0)
        fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
        com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
        cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
        prev = sim.joint_pos().copy()
        for i in range(int(12.0 / DT)):
            prev = prev + np.clip(cpg.step(DT, np.array(p)) - prev, -7.0 * DT, 7.0 * DT)
            sim.step(prev, DT)
            com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
            cam.lookat[:] = com
            rend.update_scene(d, camera=cam)
            cap = f"Rugged terrain, relief {AMP * 100:.0f} cm | forward gait: {label} | covered along the heading: {float((com - com0)[:2] @ fwd0) * 100:+.0f} cm | t = {(i + 1) * DT:4.1f} s"
            vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
        rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
