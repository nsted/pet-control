"""RL on ALL-RUGGED terrain (owner 2026-11-30: "try RL for the rugged terrain instead of gait generation with CMA-ES"; no flat start). Model-free PPO on the existing PetEnv (joint-target deltas through the 7 rad/s-class slew limit, the S3
command-following task 'loco_cmd', proprioceptive observations only) fine-tuned from the S3 student (`data/rl/s3_student_s3d`: forward / back / left / right / turns on flat ground) on `generate_rugged(amp, seed, flat_start=False)`.

  python scripts/rl/rugged_rl.py eval  RUN AMP_CM [N]            deterministic forward-command evaluation on N fresh terrains (speed along the start heading, stuck fraction)
  python scripts/rl/rugged_rl.py train RUN_OUT INIT_RUN AMP_CM AMP_MIN_CM STEPS     PPO fine-tune (relief drawn per episode in [AMP_MIN, AMP])
  python scripts/rl/rugged_rl.py ladder                           the amplitude ladder: prove / learn (below)

Ladder (relief 2, 3, 4, 5, 6, 8, 10, 12 cm): PROVE = the current policy on 16 fresh terrains at the rung: forward-command speed >= 3 cm/s (the S3 student makes 2.7 cm/s on flat ground at a 10 cm/s command) with < 15 % stuck (speed < 2 cm/s); otherwise LEARN = 1.0 M PPO steps from the current policy on relief drawn in
[previous rung, this rung] (retention), then PROVE again; two learning attempts per rung, then the ladder stops. Fine-tuning rules from the S3 runs: ent_coef 0, log-std start -2 (action noise 0.14 rad), learning rate 1e-4 (else PPO destroys a good student).
"""

from __future__ import annotations

import json
import os
import sys
import time
from pathlib import Path

import numpy as np

STUDENT = Path("data/rl/s3_student_s3d")
LADDER_CM = (2, 3, 4, 5, 6, 8, 10, 12)
BAR_CMS, STUCK_MAX = 3.0, 0.15
CMD = 0.10                                                                   # commanded forward speed (m/s)


def base_cfg(amp_cm: float, amp_min_cm: float = -1.0):
    from petctl.rl.config import EnvConfig
    tp = {"mit_frame": 1.0, "thermal": 1.0, "action_unbounded": 1.0, "bus_model": 1.0, "bus_motor": 1.0, "bus_clamp": 0.0, "reply_dr": 1.0, "sensor_hist": 10.0, "start_orient": 0.0, "train_mix": 0.0,
          "plant_nominal": 1.0, "families_new": "forward", "families_old": "", "train_level": "L0", "rugged_amp": amp_cm / 100.0, "rugged_amp_min": amp_min_cm / 100.0}
    cfg = EnvConfig(task="loco_cmd", n_modules=11, episode_s=20.0, action_mode="delta_kp", history=10, task_params=tp, seed=0)
    cfg.dr.scale = 0.0
    return cfg


def evaluate(run: Path, amp_cm: float, n: int = 16, seed0: int = 5000) -> dict:
    from stable_baselines3 import PPO
    from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
    from petctl.rl.asym import PrivilegedObsWrapper
    from petctl.rl.config import EnvConfig
    from petctl.rl.env import PetEnv
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    cfg.dr.scale = 0.0
    cfg.task_params = {**cfg.task_params, "families_new": "", "families_old": "", "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0, "rugged_amp": amp_cm / 100.0, "rugged_amp_min": -1.0}
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    sp = []
    for ep in range(n):
        env = PetEnv(cfg)
        sc = {"segments": [{"family": "forward", "cmd": [CMD, 0.0, 0.0]} for _ in range(2)]}
        obs, _ = env.reset(seed=seed0 + ep, options={"scenario": sc})
        d, sim = env.sim.data, env.sim
        fwd0 = (d.xipos[sim.m0_id] - d.xipos[sim.m0_id + 10])[:2].copy(); fwd0 /= np.linalg.norm(fwd0) + 1e-9
        k0, com0 = int(3.0 * env.cfg.control_hz), None
        for k in range(env.max_steps):
            o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
            act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
            obs, r, te, tr, info = env.step(act[0])
            if k == k0:
                com0 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0).copy()
        com1 = d.xipos[sim.m0_id:sim.m0_id + 11].mean(0)
        sp.append(float(((com1 - com0)[:2] @ fwd0) / ((env.max_steps - k0) / env.cfg.control_hz)))
    sp = np.array(sp) * 100
    return {"speed_cms": float(sp.mean()), "stuck": float(np.mean(sp < 2.0)), "speeds": sp.round(1).tolist()}


def train_stage(out: Path, init: Path, amp_cm: float, amp_min_cm: float, steps: int) -> None:
    os.environ["PETCTL_LR"], os.environ["PETCTL_TARGET_KL"], os.environ["PETCTL_NEPOCHS"] = "3e-5", "0.02", "4"            # first attempt (lr 1e-4, 8 epochs): approx_kl 0.2-0.3, clip fraction 0.6, the policy collapsed to standing still
    from petctl.rl.train import train
    train(base_cfg(amp_cm, amp_min_cm), steps, 10, out, seed=0, ent_coef=0.0, video=False, asymmetric=True, log_std_init=-2.0, init_from=init, warm_copy_ret=True)


def ladder() -> None:
    cur, prev, rows, t0 = STUDENT, LADDER_CM[0], [], time.time()
    for si, a in enumerate(LADDER_CM):
        ev = evaluate(cur, a, 16, seed0=5000 + 100 * si)
        ok = ev["speed_cms"] >= BAR_CMS and ev["stuck"] < STUCK_MAX
        print(f"RUGRL rung {a} cm: prove {ev['speed_cms']:.1f} cm/s, stuck {ev['stuck']:.2f} -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
        att = 0
        while not ok and att < 2:
            att += 1
            out = Path(f"data/rl/rugged_rl/rung{a:02d}_a{att}")
            train_stage(out, cur, a, prev if si else -1.0, 1_000_000)
            cur = out
            ev = evaluate(cur, a, 16, seed0=9000 + 100 * si + att)
            ok = ev["speed_cms"] >= BAR_CMS and ev["stuck"] < STUCK_MAX
            print(f"RUGRL rung {a} cm: learning attempt {att} -> fresh {ev['speed_cms']:.1f} cm/s, stuck {ev['stuck']:.2f} -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s] run {cur}", flush=True)
        rows.append({"amp_cm": a, "run": str(cur), **ev, "passed": ok})
        Path("data/rl/rugged_rl/ladder.json").write_text(json.dumps(rows, indent=1))
        if not ok:
            print(f"RUGRL: LIMIT reached at {a} cm", flush=True)
            break
        prev = a
    print("RUGRL_DONE " + "; ".join(f"{r['amp_cm']} cm {r['speed_cms']:.1f} cm/s" for r in rows), flush=True)


if __name__ == "__main__":
    sys.path.insert(0, ".")
    cmd = sys.argv[1]
    if cmd == "eval":
        print(json.dumps(evaluate(Path(sys.argv[2]), float(sys.argv[3]), int(sys.argv[4]) if len(sys.argv) > 4 else 16)))
    elif cmd == "train":
        train_stage(Path(sys.argv[2]), Path(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5]), int(float(sys.argv[6])))
    else:
        Path("data/rl/rugged_rl").mkdir(parents=True, exist_ok=True)
        ladder()
