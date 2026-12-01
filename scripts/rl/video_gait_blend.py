"""Video: the gait-library + residual RL policy (data/rl/gait_blend/run1) on all-rugged terrain next to the best single CMA-ES gait on the SAME terrain (relief 4 cm: roll-travel seed 2; relief 8 cm: roll-travel seed 0),
12 s each from the settled start; caption: policy, gait in force, relief, straight-line distance covered since 3 s. docs/media/rugged_rl/gait_blend_policy.mp4
"""

from __future__ import annotations

import os
import sys
from pathlib import Path

import mujoco
import numpy as np

sys.path.insert(0, "scripts/rl")
sys.path.insert(0, ".")
import gait_blend as G  # noqa: E402
from stable_baselines3 import PPO  # noqa: E402
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize  # noqa: E402

from petctl.rl.video import burn_caption_wrapped  # noqa: E402
from petctl.selfmodel.render import VideoWriter  # noqa: E402

RUN = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("data/rl/gait_blend/run1")
OUT = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("docs/media/rugged_rl/gait_blend_policy.mp4")
PLAN = [tuple(int(v) for v in x.split(":")) for x in (sys.argv[3] if len(sys.argv) > 3 else "4:3,8:2").split(",")]      # relief cm : index of the best single gait at that relief


def main() -> None:
    OUT.parent.mkdir(parents=True, exist_ok=True)
    model = PPO.load(str(RUN / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(RUN / "vecnormalize.pkl"), DummyVecEnv([lambda: G.GaitBlendEnv()]))
    vn.training = False
    vw = VideoWriter(OUT, (1280, 720), 20)
    for amp, single in PLAN:
        for label, force in (("RL POLICY (gait library + residual)", None), (f"best single gait: {G.GAIT_NAMES[single]}", single)):
            env = G.GaitBlendEnv(force_gait=force, mixed=os.environ.get("BLEND_MIXED") == "1")
            env.fixed_amp, env.fixed_seed = amp / 100, 800000
            obs, _ = env.reset()
            m = env.sim.model
            m.vis.global_.offwidth, m.vis.global_.offheight = 1280, 720
            ld = np.array([-0.9, 0.15, -0.45]); m.light_dir[0] = ld / np.linalg.norm(ld); m.vis.headlight.ambient[:] = 0.25
            rend = mujoco.Renderer(m, height=720, width=1280)                            # after the terrain is written (reset)
            cam = mujoco.MjvCamera(); cam.distance, cam.elevation, cam.azimuth = 2.2, -35.0, 140.0
            com3 = None
            for t in range(int(12.0 / G.DT)):
                if force is None:
                    act, _ = vn.normalize_obs(obs[None]), None
                    act, _ = model.predict(act, deterministic=True); a = act[0]
                else:
                    a = np.zeros(env.action_space.shape, np.float32)
                obs, r, d_, tr, info = env.step(a)
                com = env.sim.data.xipos[env.sim.m0_id:env.sim.m0_id + 11].mean(0)
                if t == int(3.0 / G.DT):
                    com3 = com[:2].copy()
                cam.lookat[:] = com
                rend.update_scene(env.sim.data, camera=cam)
                dist = 0.0 if com3 is None else float(np.linalg.norm(com[:2] - com3)) * 100
                cap = (f"{"Mixed flat + rugged" if os.environ.get("BLEND_MIXED") == "1" else "All-rugged"} terrain, relief {amp} cm | {label} | gait in force: {G.GAIT_NAMES[env.gait]} | distance covered since 3 s: {dist:4.0f} cm | t = {(t + 1) * G.DT:4.1f} s")
                vw.write(burn_caption_wrapped(np.array(rend.render(), copy=True), cap))
            rend.close()
    vw.close()
    print(OUT)


if __name__ == "__main__":
    main()
