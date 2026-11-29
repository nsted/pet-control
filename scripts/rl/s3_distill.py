"""S3a distillation (method review): DAgger of two single-command experts (forward = overfit B2, an inverted crawl; back = backexpert2, an upright gait) into ONE command-conditioned student.

Labels: the expert of the commanded sign acts on the student's observation with the command entries replaced by that expert's own training command. The student starts as a copy of the forward expert and is trained
by MSE on the actor's action mean over the aggregated dataset; rollouts mix expert and student actions (beta decays). Sim only.

    PYTHONPATH=. python scripts/rl/s3_distill.py --fwd data/rl/s3_dev_overfitB2 --back data/rl/s3_dev_backexpert2 --out data/rl/s3a_student1
"""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import PPO
from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize

from petctl.rl.asym import PrivilegedObsWrapper
from petctl.rl.config import EnvConfig
from petctl.rl.env import PetEnv
from petctl.rl.tasks.loco_cmd import command_of

CMD_IDX = slice(236, 239)                    # command block of the observation (grav 3, gyro 3, pos 10, vel 10, cap 10, 10 x 20 action history)


def load(run: Path):
    """(model, normaliser, config) of a run."""
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    return model, vn, cfg


def main() -> int:
    """Run the DAgger loop and save the student as a run directory."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--fwd", type=Path, required=True)
    ap.add_argument("--back", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--iters", type=int, default=12)
    ap.add_argument("--eps", type=int, default=16)
    a = ap.parse_args()
    fm, fvn, fcfg = load(a.fwd)
    bm, bvn, bcfg = load(a.back)
    student, svn, scfg = load(a.fwd)
    cfg = EnvConfig.from_dict(fcfg.to_dict())
    cfg.dr.scale = 0.0
    cfg.task_params = {**cfg.task_params, "cmd_fixed": 0.0, "families_new": "forward,back", "families_old": "", "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0}
    cmd_f = np.array([0.1 / 0.15, 0.0, 0.0], np.float32)
    n_pol = student.observation_space.shape[0]
    opt = torch.optim.Adam(student.policy.parameters(), lr=3e-4)
    O, Y = [], []
    rng = np.random.default_rng(0)

    def expert_action(raw_obs: np.ndarray, sign: float) -> np.ndarray:
        o = raw_obs.copy()
        o[CMD_IDX] = cmd_f * sign
        model, vn = (fm, fvn) if sign > 0 else (bm, bvn)
        return model.predict(vn.normalize_obs(o[None]), deterministic=True)[0][0]

    for it in range(a.iters):
        beta = max(0.0, 1.0 - it / max(a.iters - 3, 1))
        for ep in range(a.eps):
            env = PetEnv(cfg)
            obs, _ = env.reset(seed=int(rng.integers(1_000_000)))
            use_exp = rng.random() < beta
            for t in range(env.max_steps):
                full = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
                sign = 1.0 if env.task.cmd[0] >= 0 else -1.0
                lab = expert_action(full, sign)
                O.append(svn.normalize_obs(full[None])[0])
                Y.append(lab)
                act = lab if use_exp else student.predict(svn.normalize_obs(full[None]), deterministic=True)[0][0]
                obs, *_ = env.step(np.asarray(act) + (rng.normal(0, 0.05, act.shape) if not use_exp else 0.0))
        X, Yt = torch.tensor(np.array(O), dtype=torch.float32), torch.tensor(np.array(Y), dtype=torch.float32)
        losses = []
        for epoch in range(6):
            perm = torch.randperm(len(X))
            for i in range(0, len(X), 2048):
                idx = perm[i:i + 2048]
                mean = student.policy.get_distribution(X[idx]).distribution.mean
                loss = ((mean - Yt[idx]) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
                losses.append(float(loss))
        print(f"iter {it}: beta {beta:.2f} data {len(X)} loss {np.mean(losses):.4f}", flush=True)
    a.out.mkdir(parents=True, exist_ok=True)
    student.save(str(a.out / "model.zip"))
    svn.save(str(a.out / "vecnormalize.pkl"))
    cfg2 = EnvConfig.from_dict(scfg.to_dict())
    cfg2.task_params = {**cfg2.task_params, "families_new": "forward,back", "families_old": "", "cmd_fixed": 0.0, "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0}
    (a.out / "config.json").write_text(json.dumps(cfg2.to_dict(), indent=1))
    shutil.copy(a.fwd / "meta.json", a.out / "meta.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
