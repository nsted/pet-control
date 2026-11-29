"""Composite policy evaluation: the self-righting skill acts while up_dot < 0.5, the locomotion student while up_dot >= 0.8 (hysteresis, a skill SWITCH, not a blend). Per start type (upright / left / right / inverted):
mean T over the six families (20 s episodes, nominal plant), counting the time spent righting. Pass: every start >= max(0.6 x upright, 0.15).

    PYTHONPATH=scripts/rl:. python scripts/rl/eval_s3_composite.py data/rl/s3_student_s3d data/rl/s3r_right0
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

from eval_s3_robust import FAMS, STARTS, load
from petctl.rl.env import PetEnv
from petctl.rl.tasks.loco_cmd import command_of


def main() -> int:
    """Evaluate ``loco_run`` + ``right_run``."""
    loco, right = Path(sys.argv[1]), Path(sys.argv[2])
    cfg, m_loco, vn_loco = load(loco)
    _, m_right, vn_right = load(right)
    rng = np.random.default_rng(11)
    out = {}
    for st, code in STARTS.items():
        vals = []
        for k, fam in enumerate(FAMS * 2):
            c = type(cfg).from_dict(cfg.to_dict())
            c.task_params = {**c.task_params, "families_new": "", "families_old": "", "train_mix": 0.0, "cmd_fixed": 0.0, "start_orient": float(code), "plant_nominal": 1.0}
            env = PetEnv(c)
            sc = {"segments": [{"family": fam, "cmd": command_of(fam, rng).tolist()} for _ in range(2)]}
            obs, _ = env.reset(seed=8000 + k, options={"scenario": sc})
            mode = "loco" if env._up_dot() >= 0.8 else "right"
            for t in range(env.max_steps):
                up = env._up_dot()
                mode = "right" if up < 0.5 else ("loco" if up >= 0.8 else mode)
                o = np.concatenate([np.asarray(obs, np.float32), env.privileged_vector()]).astype(np.float32)
                m, vn = (m_loco, vn_loco) if mode == "loco" else (m_right, vn_right)
                act, _ = m.predict(vn.normalize_obs(o[None]), deterministic=True)
                obs, *_ = env.step(act[0])
            met = env.task.metrics(env.sim)
            vals.append((met["seg0_T"] + met["seg1_T"]) / 2)
        out[st] = float(np.mean(vals))
        print("composite start", st, "M %.3f" % out[st], flush=True)
    out["pass"] = bool(all(v >= max(0.6 * out["upright"], 0.15) for k, v in out.items() if k != "pass"))
    (loco / "eval_composite.json").write_text(json.dumps(out))
    print(json.dumps(out))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
