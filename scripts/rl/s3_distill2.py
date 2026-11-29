"""N-expert DAgger distillation (generalises s3_distill.py): one single-command expert per family -> one command-conditioned student.

    PYTHONPATH=. python scripts/rl/s3_distill2.py --init data/rl/s3a_student2 --experts forward=run1,back=run2,left=run3,right=run4 --out data/rl/s3b_student1
Each expert acts on the student's observation with the command entries replaced by that expert's own training command (CANON). The teacher for a command = the family with the largest normalised component.
"""

from __future__ import annotations

import argparse
import json
import shutil
from pathlib import Path

import numpy as np
import torch

from petctl.rl.config import EnvConfig
from petctl.rl.env import PetEnv
from s3_distill import CMD_IDX, load

CANON = {"stop": (0, 0, 0), "combined_left": (0.1, 0, 0.6), "combined_right": (0.1, 0, -0.6), "forward": (0.1, 0, 0), "back": (-0.1, 0, 0), "left": (0, 0.1, 0), "right": (0, -0.1, 0), "turn_left": (0, 0, 0.6), "turn_right": (0, 0, -0.6)}


def obs_cmd(c: tuple[float, float, float]) -> np.ndarray:
    """Observation entries of a command (vx / 0.15, vy / 0.15, wz / 1.0)."""
    return np.array([c[0] / 0.15, c[1] / 0.15, c[2] / 1.0], np.float32)


def family_of(cmd: np.ndarray) -> str:
    """The expert family for a command: the largest normalised component (translation / 0.15, turn / 1.0)."""
    v = np.array([cmd[0] / 0.15, cmd[1] / 0.15, cmd[2] / 1.0])
    if float(np.abs(v).max()) < 0.05:
        return "stop"
    if float(np.hypot(v[0], v[1])) > 0.3 and abs(v[2]) > 0.25:                       # forward + turn combos only (S3d)
        return "combined_left" if v[2] > 0 else "combined_right"
    i = int(np.argmax(np.abs(v)))
    return [("forward", "back"), ("left", "right"), ("turn_left", "turn_right")][i][0 if v[i] >= 0 else 1]


def main() -> int:
    """Run the DAgger loop."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--init", type=Path, required=True)
    ap.add_argument("--experts", required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--iters", type=int, default=14)
    ap.add_argument("--eps", type=int, default=16)
    a = ap.parse_args()
    experts = {k: (load(Path(v)) if v != "ZERO" else None) for k, v in (kv.split("=") for kv in a.experts.split(","))}       # ZERO = the stop teacher (hold the targets)
    fams = list(experts)
    student, svn, scfg = load(a.init)
    cfg = EnvConfig.from_dict(scfg.to_dict())
    cfg.dr.scale = 0.0
    cfg.task_params = {**cfg.task_params, "cmd_fixed": 0.0, "families_new": ",".join(fams), "families_old": "", "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0, **({"stop_share": 0.10} if "stop" in experts else {})}
    opt = torch.optim.Adam(student.policy.parameters(), lr=3e-4)
    rng = np.random.default_rng(0)
    O, Y = [], []

    def teacher(full: np.ndarray, cmd: np.ndarray) -> np.ndarray:
        fam = family_of(cmd)
        if fam not in experts:
            fam = fams[0]
        if experts[fam] is None:
            return np.zeros(20, np.float32)
        model, vn, _ = experts[fam]
        o = full.copy()
        o[CMD_IDX] = obs_cmd(CANON[fam])
        return model.predict(vn.normalize_obs(o[None]), deterministic=True)[0][0]

    for it in range(a.iters):
        beta = max(0.0, 1.0 - it / max(a.iters - 4, 1))
        for ep in range(a.eps):
            env = PetEnv(cfg)
            obs, _ = env.reset(seed=int(rng.integers(1_000_000)))
            use_exp = rng.random() < beta
            for t in range(env.max_steps):
                full = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
                lab = teacher(full, env.task.cmd)
                O.append(svn.normalize_obs(full[None])[0])
                Y.append(lab)
                act = lab if use_exp else student.predict(svn.normalize_obs(full[None]), deterministic=True)[0][0]
                obs, *_ = env.step(np.asarray(act) + (0.0 if use_exp else rng.normal(0, 0.05, act.shape)))
        X, Yt = torch.tensor(np.array(O), dtype=torch.float32), torch.tensor(np.array(Y), dtype=torch.float32)
        losses = []
        for epoch in range(6):
            perm = torch.randperm(len(X))
            for i in range(0, len(X), 2048):
                idx = perm[i:i + 2048]
                loss = ((student.policy.get_distribution(X[idx]).distribution.mean - Yt[idx]) ** 2).mean()
                opt.zero_grad()
                loss.backward()
                opt.step()
                losses.append(float(loss))
        print(f"iter {it}: beta {beta:.2f} data {len(X)} loss {np.mean(losses):.4f}", flush=True)
    a.out.mkdir(parents=True, exist_ok=True)
    student.save(str(a.out / "model.zip"))
    svn.save(str(a.out / "vecnormalize.pkl"))
    cfg2 = EnvConfig.from_dict(scfg.to_dict())
    cfg2.task_params = {**cfg2.task_params, "families_new": ",".join(fams), "families_old": "", "cmd_fixed": 0.0, "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0}
    (a.out / "config.json").write_text(json.dumps(cfg2.to_dict(), indent=1))
    shutil.copy(a.init / "meta.json", a.out / "meta.json")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
