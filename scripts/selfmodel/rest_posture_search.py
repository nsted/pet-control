"""CMA-ES search for a REST POSTURE (10 joint angles, held still) that reveals a ledge overhang of 1-2 modules at EVERY resting roll (0 / 120 / 240 deg) on the 25 cm platform of edge_rest_test.py.

The straight posture is blind at roll 0 (every joint axis lies in the vertical plane through the chain: AUC 0.30 / 0.22 for 1 / 2 modules). Objective per candidate posture q:
  score = min over rolls of mean(AUC_k1, AUC_k2)  -  0.5 * tip_rate(k <= 2)  -  penalty if the supported hold needs > 0.3 N.m
with AUC = how well the loudest joint torque separates k overhanging modules from the supported case of the SAME posture and roll (16 random headings / frictions per cell).

    python scripts/selfmodel/rest_posture_search.py --gens 40 --workers 8
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import cma
import mujoco
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import edge_rest_test as E  # noqa: E402

from petctl.rl.config import MIT_TORQUE_Q_NM  # noqa: E402

ROLLS = (0.0, 120.0, 240.0)
QMAX = 1.4
N_PER = 16


def hold_trial(q_hold: np.ndarray, k: int, roll_deg: float, seed: int) -> tuple[float, bool]:
    """(loudest joint torque, held) for one placement."""
    s, rng = E.sim(), np.random.default_rng(seed)
    d = s.data
    s.model.geom_friction[E._S["obs"], 0] = E._S["mu0"] * rng.uniform(0.9, 1.3)
    for _ in range(40):
        s.reset(q_hold)
        yaw, roll = rng.uniform(-math.pi, math.pi), math.radians(roll_deg)
        qyaw, qroll, qh = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), np.array([math.cos(roll / 2), math.sin(roll / 2), 0, 0]), np.zeros(4)
        mujoco.mju_mulQuat(qh, qyaw, qroll)
        d.qpos[3:7] = qh
        d.qpos[0:3] = [0.0, 0.0, s.z0 + E.H + 0.03]
        mujoco.mj_forward(s.model, d)
        p = E.positions(s)
        y = rng.uniform(-0.3, 0.3)
        x = rng.uniform(-0.3, 0.3) if k == 0 else E.HALF + 0.004 - np.sort(p[:, 0])[::-1][k - 1]
        d.qpos[0], d.qpos[1] = x, y
        mujoco.mj_forward(s.model, d)
        p = E.positions(s)
        if int(((np.abs(p[:, 0]) > E.HALF) | (np.abs(p[:, 1]) > E.HALF)).sum()) == k:
            break
    else:
        return float("nan"), True
    s.step(q_hold, 2.0)
    loud = []
    for _ in range(20):
        s.step(q_hold, 0.05)
        if E.positions(s)[:, 2].min() < E.H - 0.08:
            return float("nan"), False
        loud.append(np.abs(np.round(s.joint_torque() / MIT_TORQUE_Q_NM) * MIT_TORQUE_Q_NM).max())
    return float(np.mean(loud)), True


def auc(pos: np.ndarray, neg: np.ndarray) -> float:
    if len(pos) == 0 or len(neg) == 0:
        return 0.5
    return float(np.mean([(p > n) + 0.5 * (p == n) for p in pos for n in neg]))


def evaluate(q: np.ndarray, seed0: int = 0) -> dict:
    """Score one posture."""
    loud, tips, per_roll = {}, [], []
    for ri, roll in enumerate(ROLLS):
        for k in (0, 1, 2):
            vals = []
            for j in range(N_PER):
                v, held = hold_trial(q, k, roll, seed0 + 1000 * ri + 100 * k + j)
                if k > 0:
                    tips.append(not held)
                if held and np.isfinite(v):
                    vals.append(v)
            loud[(ri, k)] = np.array(vals)
        a1, a2 = auc(loud[(ri, 1)], loud[(ri, 0)]), auc(loud[(ri, 2)], loud[(ri, 0)])
        per_roll.append((a1 + a2) / 2)
    sup_load = float(np.mean([loud[(ri, 0)].mean() for ri in range(3) if len(loud[(ri, 0)])]))
    tip = float(np.mean(tips)) if tips else 0.0
    score = min(per_roll) - 0.5 * tip - max(0.0, sup_load - 0.3)
    return {"score": float(score), "per_roll": [float(x) for x in per_roll], "tip_rate": tip, "supported_load": sup_load}


def work(u: list[float]) -> dict:
    return evaluate((np.array(u) * 2 - 1) * QMAX)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--gens", type=int, default=40)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/rest_search.json"))
    a = ap.parse_args()
    t0 = time.time()
    base = evaluate(np.zeros(10))
    print(f"REST baseline straight posture: score {base['score']:.3f}, AUC per roll (0,120,240) {np.round(base['per_roll'], 2)}, tip {base['tip_rate']:.2f}", flush=True)
    es = cma.CMAEvolutionStrategy([0.5] * 10, 0.25, {"bounds": [0, 1], "popsize": a.pop, "seed": 1, "verbose": -9})
    best, hist = (-9, None, None), []
    with get_context("spawn").Pool(a.workers) as pool:
        for g in range(a.gens):
            cands = es.ask()
            res = pool.map(work, [c.tolist() for c in cands])
            es.tell(cands, [-r["score"] for r in res])
            i = int(np.argmax([r["score"] for r in res]))
            if res[i]["score"] > best[0]:
                best = (res[i]["score"], cands[i].tolist(), res[i])
            hist.append({"gen": g, "best": best[0], "gen_best": res[i]["score"], "gen_mean": float(np.mean([r["score"] for r in res]))})
            print(f"REST gen {g + 1}/{a.gens} best {best[0]:.3f} (per roll {np.round(best[2]['per_roll'], 2)}, tip {best[2]['tip_rate']:.2f}, load {best[2]['supported_load']:.2f}) [{time.time() - t0:.0f}s]", flush=True)
    q = ((np.array(best[1]) * 2 - 1) * QMAX).tolist()
    final = evaluate(np.array(q), seed0=777_000)                    # re-score on fresh placements (the search score is optimistically biased)
    a.out.write_text(json.dumps({"baseline_straight": base, "best_q": q, "search_score": best[0], "search_detail": best[2], "fresh_rescore": final, "history": hist}, indent=1))
    print(f"REST_DONE best posture {np.round(q, 2).tolist()} | search score {best[0]:.3f} | FRESH re-score {final['score']:.3f}, AUC per roll {np.round(final['per_roll'], 2)}, tip {final['tip_rate']:.2f} | baseline straight {base['score']:.3f}", flush=True)


if __name__ == "__main__":
    main()
