"""Deterministic robustness evaluation of an S3 student: (1) per START type (upright / left / right / inverted, nominal plant): mean T over all six translation / turn families; (2) per LADDER level (L0 / L2 / L3,
random command pairs, upright start, plant + slope + push + head mass from the ladder). Sim only.

    PYTHONPATH=. python scripts/rl/eval_s3_robust.py starts data/rl/s3_student_s3d
    PYTHONPATH=. python scripts/rl/eval_s3_robust.py ladder data/rl/s3_student_s3d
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
from petctl.rl.s3 import ladder
from petctl.rl.tasks.loco_cmd import command_of

FAMS = ["forward", "back", "left", "right", "turn_left", "turn_right"]
STARTS = {"upright": 0, "inverted": 1, "left": 2, "right": 3}


def load(run: Path):
    """(config, model, normaliser)."""
    cfg = EnvConfig.from_dict(json.loads((run / "config.json").read_text()))
    model = PPO.load(str(run / "model.zip"), device="cpu")
    vn = VecNormalize.load(str(run / "vecnormalize.pkl"), DummyVecEnv([lambda: PrivilegedObsWrapper(PetEnv(cfg))]))
    vn.training = False
    return cfg, model, vn


def episode(cfg: EnvConfig, model, vn, sc: dict, seed: int, extra_tp: dict | None = None) -> float:
    """One deterministic episode; returns the mean of the two segment T values."""
    c = EnvConfig.from_dict(cfg.to_dict())
    c.task_params = {**c.task_params, "families_new": "", "families_old": "", "train_mix": 0.0, "cmd_fixed": 0.0, **(extra_tp or {})}
    pl = sc.get("plant")
    if pl:
        c.task_params.update({"floor_friction": float(pl["friction"]), "reply_delay_ticks": float(pl["delay_ticks"]), "reply_noise_mult": float(pl["noise_mult"]), "zeta_m": float(pl["zeta_m"]),
                              "thermal_start_c": float(pl["start_t_coil"]), "plant_nominal": 1.0})
    env = PetEnv(c)
    opts = {"scenario": {k: sc[k] for k in ("segments", "plant", "push") if k in sc}}
    obs, _ = env.reset(seed=seed, options=opts)
    for _ in range(env.max_steps):
        o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
        act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
        obs, *_ = env.step(act[0])
    m = env.task.metrics(env.sim)
    return float((m["seg0_T"] + m["seg1_T"]) / 2)


def main() -> int:
    """Entry point: ``starts`` or ``ladder``."""
    mode, run = sys.argv[1], Path(sys.argv[2])
    cfg, model, vn = load(run)
    rng = np.random.default_rng(11)
    out: dict = {}
    if mode == "starts":
        for st, code in STARTS.items():
            vals = []
            for k, fam in enumerate(FAMS * 2):
                sc = {"segments": [{"family": fam, "cmd": command_of(fam, rng).tolist()} for _ in range(2)]}
                vals.append(episode(cfg, model, vn, sc, 5000 + k, {"start_orient": float(code), "plant_nominal": 1.0}))
            out[st] = float(np.mean(vals))
            print(run.name, "start", st, "M %.3f" % out[st], flush=True)
        up = out["upright"]
        out["pass"] = bool(all(v >= max(0.6 * up, 0.15) for v in out.values() if isinstance(v, float)))
    else:
        for lv in ("L0", "L2", "L3"):
            vals = []
            for k in range(18):
                fams = [str(rng.choice(FAMS)), str(rng.choice(FAMS))]
                pl = ladder.sample(lv, rng)
                az = float(rng.uniform(0, 2 * np.pi))
                sc = {"segments": [{"family": f, "cmd": command_of(f, rng).tolist()} for f in fams], "plant": pl,
                      "push": {"t": float(rng.uniform(3, 15)), "dur": float(rng.uniform(0.5, 2.0)), "body": "mid", "f": [pl["push_n"] * np.cos(az), pl["push_n"] * np.sin(az), 0.0]}}
                extra = {"terrain_level": pl["ridge_level"], "terrain_ridges": 1.0} if pl["ridge_level"] > 0 else {}
                vals.append(episode(cfg, model, vn, sc, 6000 + k, {"plant_nominal": 1.0, "start_orient": 0.0, **extra}))
            out[lv] = float(np.mean(vals))
            print(run.name, "ladder", lv, "M %.3f" % out[lv], flush=True)
        out["retained_L3_over_L0"] = out["L3"] / max(out["L0"], 1e-6)
        out["pass"] = bool(out["retained_L3_over_L0"] >= 0.6 and out["L3"] >= 0.15)
    (run / f"eval_{mode}.json").write_text(json.dumps(out))
    print(run.name, mode, json.dumps(out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
