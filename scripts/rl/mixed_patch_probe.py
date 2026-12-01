"""When does a gait SWITCH pay? Oracle (library on flat patches, curriculum gait on rugged patches) versus the single gaits on mixed terrain of increasing PATCH SIZE (1 / 2 / 3 m), relief 6 cm, 24 fresh terrains per cell,
episodes ended at 3.6 m. The oracle reads the true local patch (privileged upper bound)."""

import sys
from multiprocessing import get_context

import numpy as np

sys.path.insert(0, "scripts/rl")
sys.path.insert(0, ".")
import gait_blend as G  # noqa: E402


def cell(job):
    kw, patch, k = job
    env = G.GaitBlendEnv(mixed=True, patch_m=patch, **kw)
    env.fixed_amp, env.fixed_seed = 0.06, 830000 + 17 * k
    obs, _ = env.reset()
    info = {}
    for _ in range(env.max_steps):
        obs, r, d, tr, info = env.step(np.zeros(env.action_space.shape, np.float32))
        if tr or d:
            break
    return info.get("speed", 0.0) * 100


if __name__ == "__main__":
    with get_context("spawn").Pool(8) as pool:
        for patch in (1.0, 2.0, 3.0):
            row = {}
            for label, kw in (("library", {"force_gait": 0}), ("curriculum", {"force_gait": 1}), ("ORACLE lib/curr", {"oracle": (0, 1)})):
                sp = np.array(pool.map(cell, [(kw, patch, k) for k in range(24)]))
                row[label] = (sp.mean(), float(np.mean(sp < 2.0)))
            print(f"PATCH {patch:.0f} m: " + " | ".join(f"{k} {v[0]:5.1f} cm/s (stuck {v[1]:.2f})" for k, v in row.items()), flush=True)
    print("PATCH_DONE", flush=True)
