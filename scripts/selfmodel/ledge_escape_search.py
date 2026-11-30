"""Search an ESCAPE GAIT for the ledge: start at rest (straight posture) on the 25 cm platform with k = 1-2 modules beyond the edge (random heading, resting roll 0 / 120 / 240, placed as in
edge_rest_test.py), run a candidate CPG parameter vector for 4 s with the 7 rad/s target-rate limit and no parameter smoothing (a reflex), score = fraction RESCUED (no fall, no module beyond the edge,
head >= 3 cm inside it at 4 s). CMA-ES over the 11 CPG parameters, like scripts/rl/gait_search_cma.py. Baselines: the six r7 gaits, standing still.

    python scripts/selfmodel/ledge_escape_search.py baselines
    python scripts/selfmodel/ledge_escape_search.py search --gens 25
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
from r7_gaits import OBJECTIVES, R7Gaits  # noqa: E402

from petctl.rl.cpg import CPG, PARAM_BOUNDS, PARAM_NAMES  # noqa: E402

LO = np.array([PARAM_BOUNDS[k][0] for k in PARAM_NAMES])
HI = np.array([PARAM_BOUNDS[k][1] for k in PARAM_NAMES])
DT, RATE = 0.05, 7.0
import os  # noqa: E402
DURATION = float(os.environ.get("ESCAPE_SECONDS", "4.0"))                 # seconds of the candidate gait (workers inherit the environment)
N_PLACE = 24
R7 = R7Gaits()


def place(s, k: int, roll_deg: float, yaw: float) -> bool:
    d = s.data
    s.reset(np.zeros(E.NJ))
    r = math.radians(roll_deg)
    qyaw, qroll, qh = np.array([math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]), np.array([math.cos(r / 2), math.sin(r / 2), 0, 0]), np.zeros(4)
    mujoco.mju_mulQuat(qh, qyaw, qroll)
    d.qpos[3:7] = qh
    d.qpos[0:3] = [0.0, 0.0, s.z0 + E.H + 0.03]
    mujoco.mj_forward(s.model, d)
    xs = np.sort(E.positions(s)[:, 0])[::-1]
    d.qpos[0], d.qpos[1] = E.HALF + 0.004 - xs[k - 1], 0.0
    mujoco.mj_forward(s.model, d)
    p = E.positions(s)
    return int(((np.abs(p[:, 0]) > E.HALF) | (np.abs(p[:, 1]) > E.HALF)).sum()) == k


def episode(job: tuple) -> dict:
    params, seed = job[0], job[1]
    roll_fixed = job[2] if len(job) > 2 else None                                 # optional: fixed resting roll (deg)
    s, rng = E.sim(), np.random.default_rng(seed)
    d = s.data
    s.model.geom_friction[E._S["obs"], 0] = E._S["mu0"] * rng.uniform(0.9, 1.3)
    for _ in range(30):
        k, roll, yaw = int(rng.integers(1, 3)), float(rng.choice([0.0, 120.0, 240.0])) if roll_fixed is None else float(roll_fixed), float(rng.uniform(-math.pi, math.pi))
        if place(s, k, roll, yaw):
            break
    else:
        return {"ok": False}
    s.step(np.zeros(E.NJ), 1.0)                                                  # settle at rest (the robot has frozen)
    if E.positions(s)[:, 2].min() < E.H - 0.08:
        return {"ok": False}
    if isinstance(params, str):                                                   # ORACLE: pick the r7 gait whose direction of travel points INWARD (the edge is at +x)
        fw = (E.positions(s)[0] - E.positions(s)[-1])[:2]; fw /= np.linalg.norm(fw) + 1e-9
        lf = np.array([-fw[1], fw[0]]); inward = np.array([-1.0, 0.0])
        cf, cl = float(inward @ fw), float(inward @ lf)
        name = ("forward" if cf > 0 else "reverse") if abs(cf) >= abs(cl) else ("left" if cl > 0 else "right")
        params = R7.table[name]["params"]
    cpg = CPG(E.NJ, smooth_hz=0.0)
    cpg.reset(np.asarray(params, float), 0.0)
    prev = s.joint_pos().copy()
    for _ in range(int(DURATION / DT)):
        tgt = cpg.step(DT, np.asarray(params, float))
        tgt = prev + np.clip(tgt - prev, -RATE * DT, RATE * DT); prev = tgt
        s.step(tgt, DT)
        p = E.positions(s)
        if p[:, 2].min() < E.H - 0.08 or not np.isfinite(d.qpos).all():
            return {"ok": True, "rescued": False, "fell": True, "k": k, "roll": roll}
    p = E.positions(s)
    over = int(((np.abs(p[:, 0]) > E.HALF) | (np.abs(p[:, 1]) > E.HALF)).sum())
    head_in = float(E.HALF - max(abs(p[0, 0]), abs(p[0, 1])))
    return {"ok": True, "rescued": bool(over == 0 and head_in >= 0.03), "fell": False, "k": k, "inside": head_in, "roll": roll}


def score(params, pool, seed0: int = 0) -> tuple[float, float, int]:
    res = [r for r in pool.map(episode, [(params if isinstance(params, str) else list(params), seed0 + 7 * i + 1) for i in range(N_PLACE)]) if r.get("ok")]
    if len(res) < 8:
        return -1.0, 1.0, len(res)
    return float(np.mean([r["rescued"] for r in res])), float(np.mean([r["fell"] for r in res])), len(res)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("mode", choices=("baselines", "search"))
    ap.add_argument("--gens", type=int, default=25)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--workers", type=int, default=6)
    ap.add_argument("--out", type=Path, default=Path("data/selfmodel/ledge_escape.json"))
    a = ap.parse_args()
    t0 = time.time()
    g = R7Gaits()
    base = {"stand still": np.zeros(11)} | {f"r7 {k}": g.table[k]["params"] for k in OBJECTIVES if k in g.table} | {"ORACLE inward gait": "ORACLE"}
    out = {"baselines": {}}
    with get_context("spawn").Pool(a.workers) as pool:
        for name, p in base.items():
            sc, fl, n = score(p, pool, 100)
            out["baselines"][name] = {"rescued": sc, "fell": fl, "n": n}
            print(f"ESCAPE baseline {name:16s} rescued {sc:.2f} fell {fl:.2f} (n={n})", flush=True)
        if a.mode == "baselines":
            return
        es = cma.CMAEvolutionStrategy([0.5] * 11, 0.3, {"bounds": [0, 1], "popsize": a.pop, "seed": 1, "verbose": -9})
        best, hist = (-1, None, None), []
        for gen in range(a.gens):
            cands = es.ask()
            res = [score(LO + np.array(c) * (HI - LO), pool, gen * 1000) for c in cands]
            es.tell(cands, [-(r[0] - 0.3 * r[1]) for r in res])
            i = int(np.argmax([r[0] - 0.3 * r[1] for r in res]))
            if res[i][0] - 0.3 * res[i][1] > best[0]:
                best = (res[i][0] - 0.3 * res[i][1], (LO + np.array(cands[i]) * (HI - LO)).tolist(), res[i])
            hist.append(best[0])
            print(f"ESCAPE gen {gen + 1}/{a.gens} best {best[0]:+.2f} (rescued {best[2][0]:.2f}, fell {best[2][1]:.2f}) [{time.time() - t0:.0f}s]", flush=True)
        fin = score(best[1], pool, 900_000)
        out.update(best_params=best[1], search=best[2], fresh_rescued=fin[0], fresh_fell=fin[1], fresh_n=fin[2], history=hist)
        a.out.write_text(json.dumps(out, indent=1))
        print(f"ESCAPE_DONE FRESH rescued {fin[0]:.2f}, fell {fin[1]:.2f} (n={fin[2]}) | search {best[2][0]:.2f} | baselines: " + ", ".join(f"{k} {v['rescued']:.2f}" for k, v in out["baselines"].items()), flush=True)


if __name__ == "__main__":
    main()
