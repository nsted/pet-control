"""RL policy over a LIBRARY OF CPG GAITS with a learned residual (owner idea 2026-11-30: "use the cpg as a set of inputs to an rl along with sensors ... one of the rl outputs could be a behavior/gait switch").

Env `GaitBlendEnv` (all-rugged terrain, `generate_rugged(amp, seed, flat_start=False)`, 20 Hz, the 7 rad/s joint-target ramp, 20 s episodes):
  library : K gaits (library forward, rugged-curriculum forward, roll-travel seed 0, roll-travel seed 2), each its own CPG running every tick (phases stay continuous)
  action  : K gait logits + 10 joint residuals (Box). The gait in force = argmax of the logits, a switch is allowed at most once per second; the joint target = the gait's CPG target + 0.3 rad x clip(residual, -2, 2)
  obs     : 4-tick stack of [joint pos, joint vel x 0.3, tracking error, IMU gravity direction, gyro x 0.3] (144), the gait in force (one-hot), sin / cos of its CPG phase, seconds since the last switch / 5; NO terrain height, NO world position
  reward  : outward speed from the start point (m/s) / 0.1 per tick (rolling gaits move sideways, so the direction is free), - 0.05 x mean(clip(residual)^2), - 0.2 per switch
  metric  : 2-D speed over [3 s, 20 s] (the same measure as the CMA-ES rugged evaluation); baselines = each gait forced, residual 0, same terrains

    python scripts/rl/gait_blend.py train OUT STEPS AMP_MIN_CM AMP_MAX_CM
    python scripts/rl/gait_blend.py eval  OUT [N]
"""

from __future__ import annotations

import glob
import json
import math
import os
import sys
from pathlib import Path

import gymnasium as gym
import numpy as np

sys.path.insert(0, ".")
from petctl.rl.cpg import CPG  # noqa: E402
from petctl.sim.model_builder import BuildParams, PetSim  # noqa: E402
from petctl.sim.terrain import CELL_M, HALF_M, generate_rugged, generate_rugged_mixed  # noqa: E402

DT, NJ, RATE = 0.05, 10, 7.0
BOUND_M = 3.6                                   # episodes end when the body is this far from the start along x or y (added 2026-11-30 after 33 % of the mixed-ground episodes reached the patch edge)
GAIT_NAMES = ("library forward", "curriculum forward", "roll-travel s0", "roll-travel s2")


def library() -> list[np.ndarray]:
    lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    cur = json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]
    r0 = json.load(open("data/rl/gait_search/r7c/roll_travel_n11_s0.json"))["params"]
    r2 = json.load(open("data/rl/gait_search/r7c/roll_travel_n11_s2.json"))["params"]
    return [np.array(p, float) for p in (lib, cur, r0, r2)]


class GaitBlendEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, amp_min: float = 0.02, amp_max: float = 0.12, seconds: float = 20.0, force_gait: int | None = None, seed: int = 0, mixed: bool = False, oracle: tuple[int, int] | None = None, patch_m: float = 1.0) -> None:
        super().__init__()
        self.lib = library()
        self.K = len(self.lib)
        self.amp_min, self.amp_max, self.force = amp_min, amp_max, force_gait
        self.max_steps = int(seconds / DT)
        self.sim = PetSim(BuildParams(n_modules=11, cap_nm=(0.5,) * NJ, dt=0.004, terrain=generate_rugged(0.0, 0, flat_start=False)))
        self.action_space = gym.spaces.Box(-5.0, 5.0, (self.K + NJ,), np.float32)
        self.obs_dim = 36 * 4 + self.K + 3
        self.observation_space = gym.spaces.Box(-10.0, 10.0, (self.obs_dim,), np.float32)
        self.patch_m = patch_m
        self.mixed, self.oracle, self.mask = mixed, oracle, None            # mixed: flat + rugged patches; oracle = (gait on flat patches, gait on rugged patches), chosen from the TRUE local patch mask (a privileged upper bound, never an input of the policy)
        self.rng = np.random.default_rng(seed)
        self.fixed_amp: float | None = None
        self.fixed_seed: int | None = None

    def _sense(self) -> np.ndarray:
        s, d = self.sim, self.sim.data
        q, qd = s.joint_pos(), s.joint_vel()
        up = d.site_xmat[s.imu_id].reshape(3, 3)[2, :]
        gyro = d.sensor("gyro").data
        return np.concatenate([q, qd * 0.3, self.prev - q, up, gyro * 0.3]).astype(np.float32)

    def _obs(self) -> np.ndarray:
        oh = np.zeros(self.K); oh[self.gait] = 1.0
        ph = self.cpgs[self.gait].phase
        o = np.concatenate([np.concatenate(list(self.hist)), oh, [math.sin(ph), math.cos(ph), min(self.since / 5.0, 2.0)]]).astype(np.float32)
        return np.clip(o, -10, 10)

    def reset(self, *, seed: int | None = None, options: dict | None = None):
        if seed is not None:
            self.rng = np.random.default_rng(seed)
        amp = self.fixed_amp if self.fixed_amp is not None else float(self.rng.uniform(self.amp_min, self.amp_max))
        tseed = self.fixed_seed if self.fixed_seed is not None else int(self.rng.integers(2 ** 31 - 1))
        if self.mixed:
            terr, self.mask = generate_rugged_mixed(amp, tseed, self.patch_m)
            self.sim.set_terrain(terr)
        else:
            self.sim.set_terrain(generate_rugged(amp, tseed, flat_start=False))
        self.sim.step(np.zeros(NJ), 1.5)                                          # drop and settle on the rugged ground
        self.cpgs = []
        for p in self.lib:
            c = CPG(NJ, smooth_hz=0.0); c.reset(p, 0.0); self.cpgs.append(c)
        self.gait = self.force if self.force is not None else 1
        self.since, self.t, self.prev = 10.0, 0, self.sim.joint_pos().copy()
        from collections import deque
        self.hist = deque([self._sense() for _ in range(4)], maxlen=4)
        self.com0 = self.sim.data.xipos[self.sim.m0_id:self.sim.m0_id + 11].mean(0)[:2].copy()
        self.dist_prev, self.com_3s = 0.0, None
        return self._obs(), {}

    def step(self, action):
        a = np.asarray(action, np.float64)
        switched = 0
        if self.oracle is not None:
            c = self.sim.data.xipos[self.sim.m0_id:self.sim.m0_id + 11].mean(0)
            ix = int(np.clip(round((c[0] + HALF_M) / CELL_M), 0, self.mask.shape[1] - 1)); iy = int(np.clip(round((c[1] + HALF_M) / CELL_M), 0, self.mask.shape[0] - 1))
            g = self.oracle[1] if self.mask[iy, ix] > 0.5 else self.oracle[0]
            if g != self.gait and self.since >= 1.0:
                self.gait, self.since = g, 0.0
        elif self.force is None and self.since >= 1.0:
            g = int(np.argmax(a[:self.K]))
            if g != self.gait:
                self.gait, self.since, switched = g, 0.0, 1
        res = 0.0 if (self.force is not None or self.oracle is not None) else 0.3 * np.clip(a[self.K:], -2.0, 2.0)
        tgts = [c.step(DT, p) for c, p in zip(self.cpgs, self.lib)]
        tgt = tgts[self.gait] + res
        self.prev = self.prev + np.clip(tgt - self.prev, -RATE * DT, RATE * DT)
        self.sim.step(self.prev, DT)
        self.since += DT; self.t += 1
        d = self.sim.data
        com = d.xipos[self.sim.m0_id:self.sim.m0_id + 11].mean(0)[:2]
        dist = float(np.linalg.norm(com - self.com0))
        progress = (dist - self.dist_prev) / DT
        self.dist_prev = dist
        if self.t == int(3.0 / DT):
            self.com_3s = com.copy()
        pen = 0.05 * float(np.mean(np.clip(a[self.K:], -2, 2) ** 2)) if (self.force is None and self.oracle is None) else 0.0
        r = progress / 0.1 - pen - 0.2 * switched
        self.hist.append(self._sense())
        done = bool(not np.isfinite(d.qpos).all())
        out_of_bounds = float(max(abs(com[0]), abs(com[1]))) > BOUND_M                      # the terrain patch is 8 m wide; beyond it the floor is 20 cm lower: end the episode at 3.6 m so the speed is measured on the terrain only
        trunc = self.t >= self.max_steps or out_of_bounds
        info = {}
        if trunc or done:
            c3 = self.com_3s if self.com_3s is not None else self.com0
            info["speed"] = float(np.linalg.norm(com - c3) / max((self.t - int(3.0 / DT)) * DT, 1e-6))
        return self._obs(), float(r), done, trunc, info


def make_env(i: int, amin: float, amax: float, mixed: bool = False):
    def f():
        return GaitBlendEnv(amin, amax, seed=1000 + i, mixed=mixed)
    return f


def train(out: Path, steps: int, amin_cm: float, amax_cm: float) -> None:
    for var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS"):
        os.environ.setdefault(var, "1")
    import torch
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import SubprocVecEnv, VecNormalize
    torch.set_num_threads(1)
    out.mkdir(parents=True, exist_ok=True)
    venv = VecNormalize(SubprocVecEnv([make_env(i, amin_cm / 100, amax_cm / 100) for i in range(10)]), norm_obs=True, norm_reward=True, clip_obs=10.0)
    model = PPO("MlpPolicy", venv, n_steps=256, batch_size=1280, n_epochs=6, gamma=0.99, gae_lambda=0.95, learning_rate=2e-4, clip_range=0.2, ent_coef=0.0, target_kl=0.03, seed=0, verbose=1,
                policy_kwargs={"net_arch": {"pi": [256, 256], "vf": [256, 256]}, "log_std_init": -0.7})
    with torch.no_grad():                                                        # start by choosing the rugged-curriculum gait (index 1) with no residual: the start policy = the best single gait
        model.policy.action_net.bias.data[:] = 0.0
        model.policy.action_net.bias.data[1] = 2.0
        model.policy.action_net.weight.data *= 0.1
    model.learn(total_timesteps=steps, progress_bar=False)
    model.save(str(out / "model.zip")); venv.save(str(out / "vecnormalize.pkl"))
    print(f"BLEND trained {steps} steps -> {out}", flush=True)


def evaluate(out: Path, n: int = 24, amps_cm=(4, 8, 12)) -> dict:
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    model = PPO.load(str(out / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(out / "vecnormalize.pkl"), DummyVecEnv([lambda: GaitBlendEnv()]))
    vn.training = False
    res = {}
    for amp in amps_cm:
        row = {}
        for label, force in [("policy", None)] + [(GAIT_NAMES[k], k) for k in range(4)]:
            sp, use = [], np.zeros(4)
            for k in range(n):
                env = GaitBlendEnv(force_gait=force)
                env.fixed_amp, env.fixed_seed = amp / 100, 800000 + 17 * k
                obs, _ = env.reset()
                info = {}
                for _ in range(env.max_steps):
                    if force is None:
                        act, _ = model.predict(vn.normalize_obs(obs[None]), deterministic=True)
                        a = act[0]
                    else:
                        a = np.zeros(env.action_space.shape, np.float32)
                    obs, r, d_, tr, info = env.step(a)
                    use[env.gait] += 1
                    if tr or d_:
                        break
                sp.append(info.get("speed", 0.0))
            row[label] = (float(np.mean(sp)) * 100, float(np.mean(np.array(sp) * 100 < 2.0)), (use / use.sum()).round(2).tolist() if force is None else None)
            print(f"BLEND {amp:2d} cm {label:20s}: {row[label][0]:5.1f} cm/s (stuck {row[label][1]:.2f})" + (f" gait use {row[label][2]}" if force is None else ""), flush=True)
        res[amp] = row
    (out / "eval.json").write_text(json.dumps(res))
    return res


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "train":
        train(Path(sys.argv[2]), int(float(sys.argv[3])), float(sys.argv[4]), float(sys.argv[5]))
    else:
        evaluate(Path(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 24)
