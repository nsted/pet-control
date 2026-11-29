"""Deterministic per-family evaluation of an S3 curriculum run: 20 episodes per family (both segments the same family, nominal plant, upright), T per segment with a bootstrap CI; stop segments report S_stop.

    PYTHONPATH=. python scripts/rl/eval_s3_stage.py data/rl/s3a_pilot1 forward back [left right ...]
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
from petctl.rl.tasks.loco_cmd import command_of


def boot(x: np.ndarray, n: int = 5000) -> tuple[float, float, float]:
    """Mean and 95% bootstrap interval."""
    rng = np.random.default_rng(0)
    m = np.array([rng.choice(x, len(x)).mean() for _ in range(n)])
    return float(x.mean()), float(np.percentile(m, 2.5)), float(np.percentile(m, 97.5))


def evaluate(run: Path, families: list[str], episodes: int = 20) -> dict:
    """Deterministic rollouts per family; returns {family: {seg0, seg1 (mean, lo, hi), flip}}."""
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    cfg.dr.scale = 0.0
    cfg.task_params = {**cfg.task_params, "families_new": "", "families_old": "", "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0}
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    out = {}
    for fam in families:
        rng = np.random.default_rng(7)
        t0, t1, fl = [], [], []
        for ep in range(episodes):
            env = PetEnv(cfg)
            sc = {"segments": [{"family": fam, "cmd": command_of(fam, rng).tolist()} for _ in range(2)]}
            obs, _ = env.reset(seed=2000 + ep, options={"scenario": sc})
            for _ in range(env.max_steps):
                o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
                act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
                obs, r, te, tr, info = env.step(act[0])
            m = info["metrics"]
            if fam == "stop":                                                              # stop segments: S_stop = mean of the logged stop scores (-e, 0 = still), reported as seg0 / seg1
                for sg, store in ((0, t0), (1, t1)):
                    v = [L["stop"] for L in env.task.log if L["seg"] == sg and L["stop"] is not None]
                    store.append(float(np.mean(v)) if v else 0.0)
                fl.append(m["seg1_flip_ticks"])
                continue
            t0.append(m["seg0_T"]), t1.append(m["seg1_T"]), fl.append(m["seg1_flip_ticks"])
        out[fam] = {"seg0": boot(np.array(t0)), "seg1": boot(np.array(t1)), "flip1": float(np.mean(fl))}
        print(run.name, fam, "seg0 T %.3f [%.3f, %.3f]  seg1 T %.3f [%.3f, %.3f]  flip ticks seg1 %.0f" % (*out[fam]["seg0"], *out[fam]["seg1"], out[fam]["flip1"]), flush=True)
    (run / "eval_stage.json").write_text(json.dumps(out))
    return out


def main() -> int:
    """CLI entry point."""
    evaluate(Path(sys.argv[1]), sys.argv[2:])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
