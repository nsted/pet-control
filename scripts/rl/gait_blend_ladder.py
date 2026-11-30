"""Amplitude LADDER for the gait-library + residual RL policy (owner 2026-11-30: raise the relief only as the robot proves itself).

Start: data/rl/gait_blend/run1 (trained on relief drawn in 2-12 cm). Rungs (relief, cm): 2, 3, 4, 5, 6, 8, 10, 12, 14, 16 on ALL-rugged terrain.
PROVE: 16 fresh terrains per rung: the deterministic policy and each single gait forced (residual 0, same env) -> pass = policy speed >= 1.25 x the best single gait AND < 15 % stuck (speed < 2 cm/s).
LEARN (if not proved): continue PPO from the current policy (same observation normalisation) for 1.5 M steps on relief drawn uniformly in [0.5 x rung, rung] (retention of easier terrain), then PROVE on new terrains; two attempts per rung, then the ladder stops.
Output: LADDER lines; runs data/rl/gait_blend/ladder_rung<cm>_a<n>; summary data/rl/gait_blend/ladder.json.
    python scripts/rl/gait_blend_ladder.py
"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, "scripts/rl")
sys.path.insert(0, ".")
import gait_blend as G  # noqa: E402

RUNGS_CM = (2, 3, 4, 5, 6, 8, 10, 12, 14, 16)
LEAD, STUCK_MAX = 1.25, 0.15


def rollout_speeds(model, vn, amp_cm: float, force, n: int, seed0: int) -> np.ndarray:
    sp = []
    for k in range(n):
        env = G.GaitBlendEnv(force_gait=force)
        env.fixed_amp, env.fixed_seed = amp_cm / 100, seed0 + 17 * k
        obs, _ = env.reset()
        info = {}
        for _ in range(env.max_steps):
            if force is None:
                act, _ = model.predict(vn.normalize_obs(obs[None]), deterministic=True)
                a = act[0]
            else:
                a = np.zeros(env.action_space.shape, np.float32)
            obs, r, d, tr, info = env.step(a)
            if tr or d:
                break
        sp.append(info.get("speed", 0.0))
    return np.array(sp) * 100


def load(run: Path):
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: G.GaitBlendEnv()]))
    vn.training = False
    return model, vn


def prove(run: Path, amp_cm: float, seed0: int, n: int = 16) -> dict:
    model, vn = load(run)
    pol = rollout_speeds(model, vn, amp_cm, None, n, seed0)
    singles = {G.GAIT_NAMES[k]: rollout_speeds(model, vn, amp_cm, k, n, seed0) for k in range(4)}
    best_name = max(singles, key=lambda k: singles[k].mean())
    ok = bool(pol.mean() >= LEAD * singles[best_name].mean() and np.mean(pol < 2.0) < STUCK_MAX)
    return {"policy": float(pol.mean()), "stuck": float(np.mean(pol < 2.0)), "best_single": best_name, "best_single_speed": float(singles[best_name].mean()), "ok": ok}


def learn(prev: Path, out: Path, amp_cm: float, steps: int) -> None:
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
    torch.set_num_threads(1)
    out.mkdir(parents=True, exist_ok=True)
    venv = VecNormalize(SubprocVecEnv([G.make_env(i, 0.5 * amp_cm / 100, amp_cm / 100) for i in range(10)]), norm_obs=True, norm_reward=True, clip_obs=10.0)
    old = VecNormalize.load(str(prev / "vecnormalize.pkl"), venv)                      # keep the observation statistics of the policy being continued
    venv.obs_rms, venv.ret_rms = old.obs_rms, old.ret_rms
    model = PPO.load(str(prev / "model.zip"), env=venv, device="cpu", custom_objects={"learning_rate": 2e-4, "target_kl": 0.03})
    model.learn(total_timesteps=steps, progress_bar=False, reset_num_timesteps=False)
    model.save(str(out / "model.zip")); venv.save(str(out / "vecnormalize.pkl"))
    venv.close()


def main() -> None:
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    cur, rows, t0 = Path("data/rl/gait_blend/run1"), [], time.time()
    for si, a in enumerate(RUNGS_CM):
        pr = prove(cur, a, 5000 + 100 * si)
        print(f"LADDER rung {a} cm: prove policy {pr['policy']:.1f} cm/s (stuck {pr['stuck']:.2f}) vs best single {pr['best_single']} {pr['best_single_speed']:.1f} -> {'PASS' if pr['ok'] else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
        att = 0
        while not pr["ok"] and att < 2:
            att += 1
            out = Path(f"data/rl/gait_blend/ladder_rung{a:02d}_a{att}")
            learn(cur, out, a, 1_500_000)
            cur = out
            pr = prove(cur, a, 9000 + 100 * si + att)
            print(f"LADDER rung {a} cm: learning attempt {att} -> fresh policy {pr['policy']:.1f} cm/s (stuck {pr['stuck']:.2f}) vs best single {pr['best_single']} {pr['best_single_speed']:.1f} -> {'PASS' if pr['ok'] else 'fail'} [{time.time() - t0:.0f}s] run {cur}", flush=True)
        rows.append({"rung_cm": a, "run": str(cur), **pr})
        Path("data/rl/gait_blend/ladder.json").write_text(json.dumps(rows, indent=1))
        if not pr["ok"]:
            print(f"LADDER: LIMIT reached at {a} cm", flush=True)
            break
    print("LADDER_DONE " + "; ".join(f"{r['rung_cm']} cm {r['policy']:.1f} vs {r['best_single_speed']:.1f}" for r in rows), flush=True)


if __name__ == "__main__":
    main()
