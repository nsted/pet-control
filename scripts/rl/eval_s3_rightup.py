"""Self-righting skill evaluation: 12 deterministic episodes from each of left / right / inverted; success = final up_dot >= 0.7 (20 s episode), plus the time to first reach up_dot >= 0.8 for 1 s.

    PYTHONPATH=scripts/rl:. python scripts/rl/eval_s3_rightup.py data/rl/s3r_right0
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from eval_s3_robust import load
from petctl.rl.env import PetEnv


def main() -> int:
    """Evaluate the run given on the command line."""
    run = Path(sys.argv[1])
    cfg, model, vn = load(run)
    out = {}
    for st, code in (("left", 2), ("right", 3), ("inverted", 1)):
        ok, tt = [], []
        for ep in range(12):
            c = type(cfg).from_dict(cfg.to_dict())
            c.task_params = {**c.task_params, "train_mix": 0.0, "start_orient": float(code), "plant_nominal": 1.0}
            env = PetEnv(c)
            obs, _ = env.reset(seed=7000 + ep)
            held, first = 0, None
            for t in range(env.max_steps):
                o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
                act, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
                obs, *_ = env.step(act[0])
                held = held + 1 if env._up_dot() >= 0.8 else 0
                if held >= int(1.0 / env.dt) and first is None:
                    first = t * env.dt
            ok.append(env._up_dot() >= 0.7)
            tt.append(first if first is not None else 20.0)
        out[st] = {"success": float(np.mean(ok)), "median_time_s": float(np.median(tt))}
        print(run.name, st, out[st], flush=True)
    out["pass"] = bool(all(v["success"] >= 0.8 for k, v in out.items() if k != "pass"))
    (run / "eval_rightup.json").write_text(json.dumps(out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
