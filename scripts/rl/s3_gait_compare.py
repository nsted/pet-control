"""How good is the learned gait? Same body, same plant, same forward command (0.15 m/s, 10 s): the RL student vs the CMA-ES / MAP-Elites library selector (deployable slew 0.35 rad/tick and relaxed slew), reporting the achieved
speed (net COM displacement along the heading), the bus current, the joint-target rate (rad/s) and torque use, plus the library's OWN best gaits (max speed over the elites at each slew). Sim only.

    PYTHONPATH=scripts/rl:. python scripts/rl/s3_gait_compare.py data/rl/s3_student_s3c
"""

from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

from eval_s3_robust import load
from petctl.rl.s3 import metrics as M
from petctl.rl.s3.evaluator import env_for
from petctl.rl.s3.selector import Selector
from petctl.rl.config import DELTA_STEP_RAD

CMD = [0.15, 0.0, 0.0]


def rollout(env, act_fn, seconds: float = 10.0) -> dict:
    """Run ``seconds`` after a 2 s warm-up; returns speed (m/s along the start heading), mean bus A, mean / max joint-target rate (rad/s), mean |torque| (N.m)."""
    n = int(seconds / env.dt)
    warm = int(2.0 / env.dt)
    q_prev, cur, tq, rate = None, [], [], []
    p0 = h0 = None
    for t in range(n + warm):
        env.step(act_fn(env, t))
        if t == warm - 1:
            pos = env.sim.data.xipos[env.sim.m0_id:env.sim.m0_id + 11]
            p0, h0 = pos.mean(axis=0).copy(), M.frame_heading(pos)
        if t >= warm:
            cur.append(env._bus_means[-1])
            tq.append(float(np.abs(env.sim.joint_torque()).mean()))
            q = env._tgt.copy()
            if q_prev is not None:
                rate.append(np.abs(q - q_prev) / env.dt)
            q_prev = q
    pos = env.sim.data.xipos[env.sim.m0_id:env.sim.m0_id + 11]
    d = (pos.mean(axis=0) - p0)[:2]
    fwd = float(np.cos(h0) * d[0] + np.sin(h0) * d[1]) / seconds
    r = np.array(rate)
    return {"speed_cm_s": 100 * fwd, "bus_A": float(np.mean(cur)), "rate_mean": float(r.mean()), "rate_p95": float(np.percentile(r, 95)), "torque_mean": float(np.mean(tq)), "up": float(env._up_dot())}


def main() -> int:
    """Compare."""
    run = Path(sys.argv[1])
    cfg, model, vn = load(run)
    sc = {"id": "cmp", "start": "upright", "seed": 5, "segments": [{"family": "forward", "cmd": CMD}, {"family": "forward", "cmd": CMD}]}
    out = {}
    from petctl.rl.env import PetEnv
    c = type(cfg).from_dict(cfg.to_dict())
    c.task_params = {**c.task_params, "families_new": "", "families_old": "", "train_mix": 0.0, "plant_nominal": 1.0, "start_orient": 0.0}
    env = PetEnv(c)
    obs, _ = env.reset(seed=5, options={"scenario": {"segments": sc["segments"]}})
    state = {"obs": obs}

    def student(env, t):
        o = np.concatenate([np.asarray(state["obs"], np.float32), env.privileged_vector()]).astype(np.float32)
        a, _ = model.predict(vn.normalize_obs(o[None]), deterministic=True)
        return a[0]
    orig = env.step

    def step(a):
        r = orig(a)
        state["obs"] = r[0]
        return r
    env.step = step
    out["RL student (deployable ramp)"] = rollout(env, student)
    for name, slew in (("library selector, deployable ramp", None), ("library selector, RELAXED ramp (no limit)", 10.0)):
        e = env_for(sc, slew_rad=slew)
        e.reset(seed=5, options={"scenario": {"segments": sc["segments"]}})
        sel = Selector(11, kp_action=-0.139, unclipped=slew is not None)
        out[name] = rollout(e, lambda env, t, s=sel: s(None, env, t))
    for k, v in out.items():
        print(f"{k:45s} speed {v['speed_cm_s']:+6.1f} cm/s | bus {v['bus_A']:.2f} A | target rate mean {v['rate_mean']:.1f} p95 {v['rate_p95']:.1f} rad/s | mean |tau| {v['torque_mean']:.3f} N.m | up {v['up']:+.2f}")
    # the library's own best gaits (max forward speed over elites), at both slews
    for name, slew in (("deployable", None), ("relaxed", 10.0)):
        best = []
        sel0 = Selector(11, kp_action=-0.139, unclipped=slew is not None)
        order = np.argsort(-sel0.v[:, 0])[:12]
        for i in order:
            e = env_for(sc, slew_rad=slew)
            e.reset(seed=5, options={"scenario": {"segments": sc["segments"]}})
            s = Selector(11, kp_action=-0.139, unclipped=slew is not None)
            s.params_for = lambda cmd, p=sel0.elites[i]: p
            best.append(rollout(e, lambda env, t, s=s: s(None, env, t)))
        sp = [b["speed_cm_s"] for b in best]
        j = int(np.argmax(sp))
        print(f"library's 12 fastest gaits, {name} ramp: best speed {sp[j]:+.1f} cm/s (bus {best[j]['bus_A']:.2f} A, target rate p95 {best[j]['rate_p95']:.1f} rad/s); median {np.median(sp):+.1f} cm/s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
