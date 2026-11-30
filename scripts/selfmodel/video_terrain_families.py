"""Videos of the terrain gait searches: for each translating gait, the flat-tuned LIBRARY gait versus the terrain SPECIALIST on the same terrain (10 s each, same seed), driven exactly as the evaluation (open-loop
CPG, 7 rad/s ramp). Families:
  rolling : generate_terrain(1.0, seed, rolling=True) hills and valleys; specialists data/selfmodel/terrain_gait_<gait>[_spec].json (forward: the hills-only specialist)
  dunes   : generate_terrain(1.0, seed, ridges=3.0) loose sand; specialists terrain_gait_<gait>_dunes.json
  rugged_lr : generate_rugged: left at 6 cm and reverse at 8 cm (each gait at its ladder's limit region); curriculum gaits terrain_curriculum_<gait>.json
    python scripts/selfmodel/video_terrain_families.py rolling|dunes|rugged_lr
docs/media/edge_sensing/terrain/terrain_<family>.mp4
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
from petctl.sim.terrain import generate_rugged, generate_terrain

DT, SEED = 0.05, 300000
FAMILY = sys.argv[1] if len(sys.argv) > 1 else "rolling"
PLAN = {"rolling": [("forward", 1.0), ("reverse", 1.0), ("left", 1.0), ("right", 1.0)], "dunes": [("forward", 1.0), ("reverse", 1.0), ("left", 1.0), ("right", 1.0)],
        "rugged_lr": [("left", 0.06), ("reverse", 0.08)]}[FAMILY]
OUT = Path(f"docs/media/edge_sensing/terrain/terrain_{FAMILY}.mp4")


def lib(obj: str) -> list[float]:
    return max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{obj}_n11_s*.json")), key=lambda d: d["score"])["params"]


def special(obj: str) -> list[float]:
    if FAMILY == "rugged_lr":
        return json.loads(Path(f"data/selfmodel/terrain_curriculum_{obj}.json").read_text())["ladder"][-1]["params"]
    if FAMILY == "dunes":
        return json.loads(Path(f"data/selfmodel/terrain_gait_{obj}_dunes.json").read_text())["params"]
    f = Path(f"data/selfmodel/terrain_gait_{obj}_spec.json") if obj == "forward" else Path(f"data/selfmodel/terrain_gait_{obj}.json")
    return json.loads(f.read_text())["params"]


def terrain(level: float):
    if FAMILY == "rolling":
        return generate_terrain(level, SEED, rolling=True)
    if FAMILY == "dunes":
        return generate_terrain(level, SEED, rolling=False, ridges=3.0)
    return generate_rugged(level, SEED)


def main() -> None:
    sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * 10, dt=0.004, terrain=terrain(0.0 if FAMILY != "rugged_lr" else 0.0)))
    m, d = sim.model, sim.data
    W, H = 1280, 720
    m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld)
    m.vis.headlight.ambient[:] = 0.25
    cam = mujoco.MjvCamera()
    cam.distance, cam.elevation = 2.0, -35.0
    vw = VideoWriter(OUT, (W, H), 20)
    names = {"rolling": "Rolling hills and valleys", "dunes": "Dunes (loose sand)", "rugged_lr": "Rugged terrain"}
    for obj, level in PLAN:
        for label, p in (("LIBRARY gait (flat-tuned)", lib(obj)), ("TERRAIN SPECIALIST gait", special(obj))):
            sim.set_terrain(terrain(level))
            rend = mujoco.Renderer(m, height=H, width=W)                     # after the terrain is written (the heightfield is uploaded at creation)
            sim.step(np.zeros(10), 0.8)
            cpg = CPG(10, smooth_hz=0.0); cpg.reset(np.array(p), 0.0)
            fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2]; fwd0 /= np.linalg.norm(fwd0)
            left0 = np.array([-fwd0[1], fwd0[0]])
            direction = {"forward": fwd0, "reverse": -fwd0, "left": left0, "right": -left0}[obj]
            com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
            cam.azimuth = math.degrees(math.atan2(fwd0[1], fwd0[0])) + 140.0
            prev = sim.joint_pos().copy()
            for i in range(int(10.0 / DT)):
                prev = prev + np.clip(cpg.step(DT, np.array(p)) - prev, -7.0 * DT, 7.0 * DT)
                sim.step(prev, DT)
                com = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
                cam.lookat[:] = com
                rend.update_scene(d, camera=cam)
                along = float((com - com0)[:2] @ direction) * 100
                lvl = f"relief {level * 100:.0f} cm" if FAMILY == "rugged_lr" else f"level {level:.1f}"
                cap = (f"{names[FAMILY]}, {lvl} | gait: {obj.upper()} | {label} | covered along the gait direction: {along:+.0f} cm | t = {(i + 1) * DT:4.1f} s")
                vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
            rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
