"""Captioned video of a trained S3 policy (sim only): deterministic rollouts on DEV scenarios from several start types, caption = command family, current window T, start type, up-dot.

    PYTHONPATH=. python scripts/rl/render_s3.py --run data/rl/s3_dev_pilot2 --out docs/media/s3_locomotion/dev_pilot2/rollouts.mp4
"""

from __future__ import annotations

import argparse
import subprocess
from pathlib import Path

import mujoco
import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from petctl.rl.config import EnvConfig
from petctl.rl.asym import PrivilegedObsWrapper
from petctl.rl.env import PetEnv
from petctl.rl.s3.evaluator import TP, dev_suite
from petctl.rl.video import burn_caption, downscale

CLIPS = [("upright", 0), ("upright", 4), ("left", 2), ("inverted", 6)]


def main() -> int:
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--run", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--label", default="DEV pilot")
    ap.add_argument("--fixed", default="", help="comma list of families: one clip per family (both segments the same family, upright, nominal)")
    a = ap.parse_args()
    cfg = EnvConfig.from_dict(__import__("json").loads((a.run / "config.json").read_text()))
    model = PPO.load(str(a.run / "model.zip"), device="cpu")
    w, h, fps = 1280, 720, 20
    a.out.parent.mkdir(parents=True, exist_ok=True)
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-r", str(fps), "-i", "-", "-an", "-c:v", "libx264", "-pix_fmt", "yuv420p", str(a.out)],
                          stdin=subprocess.PIPE)
    vn = VecNormalize.load(str(a.run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    suites = {st: dev_suite(8, starts=(st,), seed=11) for st, _ in CLIPS}
    clips = CLIPS
    if a.fixed:
        from petctl.rl.tasks.loco_cmd import command_of
        rng0 = np.random.default_rng(5)
        suites = {"upright": [{"id": f"fx-{f}", "start": "upright", "seed": 77 + k, "segments": [{"family": f, "cmd": command_of(f, rng0).tolist()} for _ in range(2)]} for k, f in enumerate(a.fixed.split(","))]}
        clips = [("upright", k) for k in range(len(a.fixed.split(",")))]
    for st, i in clips:
        sc = suites[st][i]
        env = PetEnv(EnvConfig.from_dict({**cfg.to_dict(), "task_params": {**cfg.task_params, "train_mix": 0.0, "start_orient": {"upright": 0, "inverted": 1, "left": 2, "right": 3}[st]}}))
        env.cfg.dr.scale = 0.0
        obs, _ = env.reset(seed=sc["seed"], options={"scenario": {"segments": sc["segments"]}})
        m = env.sim.model
        m.vis.global_.offwidth, m.vis.global_.offheight = w, h
        rend = mujoco.Renderer(m, height=h, width=w)
        cam = mujoco.MjvCamera()
        cam.distance, cam.elevation = 1.4, -25
        Ts = []
        for t in range(env.max_steps):
            o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
            act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
            obs, r, te, tr, info = env.step(act[0])
            L = env.task.log[-1]
            Ts.append(L["T"] if L["T"] is not None else (L["stop"] if L["stop"] is not None else 0.0))
            cam.azimuth, cam.lookat[:] = 140.0 + 5.0 * t * env.dt, env.sim.data.subtree_com[1]
            rend.update_scene(env.sim.data, camera=cam)
            fam = sc["segments"][env.task.seg]["family"]
            cap = f"S3 locomotion ({a.label}, sim, NOT a gate) | start {st} | segment {env.task.seg + 1}: {fam} | window T {np.mean(Ts[-20:]):+.2f} | up {env._up_dot():+.2f} | t={t * env.dt:4.1f}s"
            ff.stdin.write(burn_caption(downscale(rend.render(), (w, h)), cap).tobytes())
        rend.close()                                                                   # one GL context at a time (a second renderer corrupted the later clips)
    ff.stdin.close()
    ff.wait()
    print("wrote", a.out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
