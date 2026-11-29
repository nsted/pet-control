"""S3a method-review diagnostic (a): time-reversal playback of the learned forward crawl (no training).

Run the overfit-B2 policy on forward 0.1 m/s for 20 s (deterministic), record the absolute joint targets and kp channels of t = 10..20 s, then from the t = 20 s state replay them in REVERSE order, open loop, for 10 s. Report the displacement
along the segment frame (tail-to-head chord at the start of each phase): original forward dx (t 10..20) and reversed dx. dx <= -0.5 m over 10 s (<= -0.05 m/s) = a backward gait is one step from the forward one.

    PYTHONPATH=. python scripts/rl/s3_reverse_playback.py data/rl/s3_dev_overfitB2
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from petctl.rl.asym import PrivilegedObsWrapper
from petctl.rl.config import DELTA_STEP_RAD, EnvConfig
from petctl.rl.env import PetEnv
from petctl.rl.s3 import metrics as M


def proj(env: PetEnv, p0: np.ndarray, p1: np.ndarray, h: float) -> float:
    """Displacement of the module-mean position along heading ``h``."""
    d = (p1 - p0)[:2]
    return float(np.cos(h) * d[0] + np.sin(h) * d[1])


def main() -> int:
    """Run 5 seeds and print the table."""
    run = Path(sys.argv[1])
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    cfg.dr.scale = 0.0
    cfg.episode_s = 40.0
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    res = []
    for seed in range(5):
        env = PetEnv(cfg)
        obs, _ = env.reset(seed=3000 + seed)
        n10, n20 = int(10 / env.dt), int(20 / env.dt)
        tg, kp = [], []
        com = lambda: env.sim.data.xipos[env.sim.m0_id:env.sim.m0_id + 11]  # noqa: E731
        for t in range(n20):
            o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
            act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
            obs, *_ = env.step(act[0])
            if t == n10 - 1:
                p10, h10 = com().mean(axis=0).copy(), M.frame_heading(com())
            if t >= n10:
                tg.append(env._tgt.copy())
                kp.append(np.asarray(act[0])[10:].copy())
        p20, h20 = com().mean(axis=0).copy(), M.frame_heading(com())
        fwd = proj(env, p10, p20, h10)
        up_end = float(env._up_dot())
        # reverse playback, open loop
        for k in range(len(tg) - 1, -1, -1):
            a = np.zeros(20)
            a[:10] = (tg[k] - env._tgt) / DELTA_STEP_RAD
            a[10:] = kp[k]
            env.step(a)
        p30 = com().mean(axis=0).copy()
        rev = proj(env, p20, p30, h20)
        res.append((fwd, rev, up_end))
        print(f"seed {seed}: original forward dx {fwd:+.3f} m / 10 s | reversed playback dx {rev:+.3f} m / 10 s | up_dot at the start of playback {up_end:+.2f}", flush=True)
    r = np.array(res)
    print("mean original %.3f  mean reversed %.3f  (go if reversed <= -0.5 m)" % (r[:, 0].mean(), r[:, 1].mean()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
