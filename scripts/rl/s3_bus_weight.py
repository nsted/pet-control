"""Rev. 1 item 8: measure the bus terms of the library selector (relaxed slew, the only setting where it moves) and of standing still on the DEV suite with the rev. 1 reward; pick w_bus.

    PYTHONPATH=. python scripts/rl/s3_bus_weight.py
"""

from __future__ import annotations

import numpy as np

from petctl.rl.s3.evaluator import dev_suite, env_for
from petctl.rl.s3.selector import Selector


def run(sc, policy, slew):
    """One episode; returns per-tick mean of every reward term and the return per tick."""
    env = env_for(sc, slew_rad=slew)
    obs, _ = env.reset(seed=int(sc["seed"]), options={"scenario": {"segments": sc["segments"]}})
    sums: dict[str, float] = {}
    n = env.max_steps
    i2 = []
    for t in range(n):
        obs, r, te, tr, info = env.step(policy(obs, env, t))
        for k, v in info["terms"].items():
            sums[k] = sums.get(k, 0.0) + float(v)
        i2.append(float(np.mean(env._bus_win)))
    return {k: v / n for k, v in sums.items()} | {"I_2s_max": max(i2)}


def main() -> int:
    """Selector vs stand-still."""
    scs = dev_suite(8)
    for name, mk, slew in (("stand", lambda: (lambda o, e, t: np.zeros(20)), None), ("selector relaxed", lambda: Selector(11, kp_action=-0.139, unclipped=True), 10.0),
                           ("selector deployable", lambda: Selector(11, kp_action=-0.139), None)):
        rows = [run(sc, mk(), slew) for sc in scs]
        keys = sorted({k for r in rows for k in r})
        print(name, {k: round(float(np.mean([r.get(k, 0.0) for r in rows])), 4) for k in keys})
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
