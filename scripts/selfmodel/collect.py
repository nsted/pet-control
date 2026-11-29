"""Collect babbling transitions in the floating sim into a new run directory.

    python scripts/selfmodel/collect.py --name babble --episodes 600 --profile float_v1
"""

from __future__ import annotations

import argparse
import time

import numpy as np

from petctl.selfmodel.babble import MODES, Babbler
from petctl.selfmodel.env import FloatEnv
from petctl.selfmodel.logger import TransitionLogger
from petctl.selfmodel.profiles import load_profile, lock_profile
from petctl.selfmodel.runs import new_run, update_manifest


def main() -> None:
    """CLI entry point."""
    ap = argparse.ArgumentParser()
    ap.add_argument("--name", default="babble")
    ap.add_argument("--profile", default="float_v1")
    ap.add_argument("--episodes", type=int, default=600)
    ap.add_argument("--ticks", type=int, default=400)
    ap.add_argument("--seed", type=int, default=0)
    a = ap.parse_args()
    prof = load_profile(a.profile)
    lock_profile(a.profile)
    run = new_run(a.name, "transition_data", prof.name, prof.fingerprint(), a.seed, {"episodes": a.episodes, "ticks": a.ticks, "modes": list(MODES)})
    log = TransitionLogger(run, policy_id="babble_v1")
    env = FloatEnv(prof, a.seed)
    rng = np.random.default_rng(a.seed)
    t0, contact_rate = time.time(), []
    for ep in range(a.episodes):
        mode = MODES[ep % len(MODES)]
        b = Babbler(mode, env.nj, rng, prof.control_hz)
        env.reset()
        buf = {k: [] for k in ("obs", "act", "pose", "contact", "q_true", "head_world")}
        for k in range(a.ticks):
            obs, cmd, tr = env.step(b.target(k))
            for key, v in (("obs", obs), ("act", cmd), ("pose", tr.pose), ("contact", tr.contact), ("q_true", tr.q), ("head_world", tr.head_world)):
                buf[key].append(v)
        arr = {k: np.stack(v).astype(np.float32) for k, v in buf.items()}
        contact_rate.append(float(arr["contact"].max(axis=1).mean()))
        log.add_episode(**arr, mode=mode, episode_id=ep)
        if ep % 50 == 0:
            print(f"ep {ep}/{a.episodes} {time.time() - t0:.0f}s contact_rate(any module) {np.mean(contact_rate):.3f}", flush=True)
    log.flush()
    update_manifest(run, seconds=round(time.time() - t0, 1), contact_rate_any_module=float(np.mean(contact_rate)))
    print("run", run)


if __name__ == "__main__":
    main()
