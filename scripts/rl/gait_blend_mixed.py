"""MIXED ground (flat patches + rugged patches, `generate_rugged_mixed`) for the gait-library + residual policy: does it learn to SWITCH gaits? (owner 2026-11-30: after the amplitude ladder.)

  train : continue PPO from a previous policy (the ladder's last passed run) on mixed terrain, relief drawn in 4-12 cm, 3 M steps
  eval  : 24 fresh mixed terrains at relief 6 and 10 cm: the policy (deterministic), each single gait forced, and two ORACLE switches that read the true local patch (library on flat patches, then the curriculum gait / the
          roll-travel s0 gait on rugged patches; privileged, residual 0): speed (2-D, cm/s), stuck, the policy's gait use and the number of switches
    python scripts/rl/gait_blend_mixed.py train PREV_RUN OUT [STEPS]
    python scripts/rl/gait_blend_mixed.py eval  RUN
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, "scripts/rl")
sys.path.insert(0, ".")
import gait_blend as G  # noqa: E402


def train(prev: Path, out: Path, steps: int) -> None:
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
    torch.set_num_threads(1)
    out.mkdir(parents=True, exist_ok=True)
    venv = VecNormalize(SubprocVecEnv([G.make_env(i, 0.04, 0.12, mixed=True) for i in range(10)]), norm_obs=True, norm_reward=True, clip_obs=10.0)
    old = VecNormalize.load(str(prev / "vecnormalize.pkl"), venv)
    venv.obs_rms, venv.ret_rms = old.obs_rms, old.ret_rms
    model = PPO.load(str(prev / "model.zip"), env=venv, device="cpu", custom_objects={"learning_rate": 2e-4, "target_kl": 0.03})
    with torch.no_grad():
        model.policy.log_std.data.fill_(-0.2)                                     # more exploration on the gait logits: switching must be discovered
    model.learn(total_timesteps=steps, progress_bar=False, reset_num_timesteps=False)
    model.save(str(out / "model.zip")); venv.save(str(out / "vecnormalize.pkl"))
    venv.close()
    print(f"MIXED trained {steps} steps -> {out}", flush=True)


def run_cell(model, vn, amp_cm: float, n: int, kw: dict, use_policy: bool):
    sp, use, sw = [], np.zeros(4), []
    for k in range(n):
        env = G.GaitBlendEnv(mixed=True, **kw)
        env.fixed_amp, env.fixed_seed = amp_cm / 100, 820000 + 17 * k
        obs, _ = env.reset()
        info, last, nsw = {}, env.gait, 0
        for _ in range(env.max_steps):
            if use_policy:
                act, _ = model.predict(vn.normalize_obs(obs[None]), deterministic=True)
                a = act[0]
            else:
                a = np.zeros(env.action_space.shape, np.float32)
            obs, r, d, tr, info = env.step(a)
            use[env.gait] += 1
            nsw += int(env.gait != last); last = env.gait
            if tr or d:
                break
        sp.append(info.get("speed", 0.0)); sw.append(nsw)
    sp = np.array(sp) * 100
    return float(sp.mean()), float(np.mean(sp < 2.0)), (use / use.sum()).round(2).tolist(), float(np.mean(sw))


def evaluate(run: Path, n: int = 24) -> None:
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: G.GaitBlendEnv(mixed=True)]))
    vn.training = False
    res = {}
    for amp in (6, 10):
        cells = [("policy", {}, True)] + [(G.GAIT_NAMES[k], {"force_gait": k}, False) for k in range(4)] + [("ORACLE library/curriculum", {"oracle": (0, 1)}, False), ("ORACLE library/roll s0", {"oracle": (0, 2)}, False)]
        for label, kw, usep in cells:
            sp, stuck, use, nsw = run_cell(model, vn, amp, n, kw, usep)
            res[f"{amp}:{label}"] = (sp, stuck, use, nsw)
            print(f"MIXED {amp:2d} cm {label:28s}: {sp:5.1f} cm/s (stuck {stuck:.2f}) gait use {use} switches/episode {nsw:.1f}", flush=True)
    (run / "mixed_eval.json").write_text(json.dumps(res))
    print("MIXED_DONE", flush=True)


if __name__ == "__main__":
    if sys.argv[1] == "train":
        train(Path(sys.argv[2]), Path(sys.argv[3]), int(float(sys.argv[4])) if len(sys.argv) > 4 else 3_000_000)
    else:
        evaluate(Path(sys.argv[2]))
