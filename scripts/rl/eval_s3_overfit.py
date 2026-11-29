"""Deterministic evaluation of an S3 overfit run: 10 episodes of the single fixed command (forward 0.1 m/s, upright, nominal plant); per-segment T with a bootstrap CI; flip ticks.

    PYTHONPATH=. python scripts/rl/eval_s3_overfit.py data/rl/s3_dev_overfitA2 data/rl/s3_dev_overfitB2
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from petctl.rl.asym import PrivilegedObsWrapper
from petctl.rl.config import EnvConfig
from petctl.rl.env import PetEnv


def boot(x: np.ndarray, n: int = 5000) -> tuple[float, float, float]:
    """Mean and 95% bootstrap interval."""
    rng = np.random.default_rng(0)
    m = np.array([rng.choice(x, len(x)).mean() for _ in range(n)])
    return float(x.mean()), float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))


def evaluate(run: Path, episodes: int = 10) -> dict:
    """Deterministic rollouts; returns per-episode seg T and the aggregate."""
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    cfg.dr.scale = 0.0
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    rows = []
    for ep in range(episodes):
        env = PetEnv(cfg)
        obs, _ = env.reset(seed=900 + ep)
        for _ in range(env.max_steps):
            o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
            act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
            obs, r, te, tr, info = env.step(act[0])
        m = info["metrics"]
        rows.append({"seg0_T": m["seg0_T"], "seg1_T": m["seg1_T"], "dx0": m["seg0_dx"], "dx1": m["seg1_dx"], "flip1": m["seg1_flip_ticks"]})
    return {"rows": rows, "seg0_T": boot(np.array([r["seg0_T"] for r in rows])), "seg1_T": boot(np.array([r["seg1_T"] for r in rows])), "flip1": float(np.mean([r["flip1"] for r in rows]))}


def main() -> int:
    """Evaluate each run given on the command line."""
    for p in sys.argv[1:]:
        r = evaluate(Path(p))
        print(p, "seg0_T mean/CI", [round(x, 3) for x in r["seg0_T"]], "seg1_T mean/CI", [round(x, 3) for x in r["seg1_T"]], "flip ticks seg1", round(r["flip1"], 1), flush=True)
        (Path(p) / "eval_overfit.json").write_text(json.dumps(r))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
