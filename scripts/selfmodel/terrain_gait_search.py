"""Terrain-robust gait search: CMA-ES over the 11 CPG parameters for one objective, scored on a mixture of ROLLING terrains (hills and valleys), the 7 rad/s ramp, n = 11, 14 s episodes.

Score per candidate = mean over K terrains (levels 0.5 / 0.8 / 1.0, fresh seeds each generation) of the speed along the objective direction minus 0.1 per stuck episode (speed < 2 cm/s); warm start from the
library gait, sigma 0.07 (0.2 scattered the first generation around the library gait with nothing as good as it); the library gait is also scored in generation 1 as a reference. The best candidate of the final generation's history is re-evaluated on 36 FRESH terrains per level (seeds 5000+, the baseline's seeds) next to the library gait.

    python scripts/selfmodel/terrain_gait_search.py forward --workers 8
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
import time
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

from petctl.rl.cpg import PARAM_BOUNDS, PARAM_NAMES
from petctl.rl.gait_eval import build_sim, evaluate_gait
from petctl.sim.terrain import generate_terrain

LO = np.array([PARAM_BOUNDS[k][0] for k in PARAM_NAMES])
HI = np.array([PARAM_BOUNDS[k][1] for k in PARAM_NAMES])
DIRECTION = {"forward": lambda r: r.vx, "reverse": lambda r: -r.vx, "left": lambda r: r.vy, "right": lambda r: -r.vy, "turn_left": lambda r: 0.1 * r.yaw_rate, "turn_right": lambda r: -0.1 * r.yaw_rate}
FAMILY = {"rolling": dict(rolling=True), "dunes": dict(rolling=False, ridges=3.0), "ridges": dict(rolling=True, ridges=1.0)}
FAM = {"name": "rolling"}
_S: dict = {}


def _init(family: str) -> None:
    FAM["name"] = family


def episode(job: tuple[str, list[float], float, int]) -> float:
    obj, params, level, seed = job
    if "sim" not in _S:
        _S["sim"] = build_sim(11, terrain=generate_terrain(0.0, 0, **FAMILY[FAM["name"]]))
    sim = _S["sim"]
    sim.set_terrain(generate_terrain(level, seed, **FAMILY[FAM["name"]]))
    r = evaluate_gait(np.array(params), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    if not r.ok:
        return -0.1
    v = DIRECTION[obj](r)
    return float(v - (0.1 if r.speed < 0.02 else 0.0))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("objective", choices=tuple(DIRECTION))
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--gens", type=int, default=25)
    ap.add_argument("--k", type=int, default=6)
    ap.add_argument("--pop", type=int, default=16)
    ap.add_argument("--levels", type=str, default="0.5,0.8,1.0", help="comma-separated terrain levels of the search mix")
    ap.add_argument("--family", choices=tuple(FAMILY), default="rolling")
    ap.add_argument("--tag", type=str, default="", help="suffix of the output file (data/selfmodel/terrain_gait_<objective><tag>.json)")
    a = ap.parse_args()
    FAM["name"] = a.family
    lib = max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{a.objective}_n11_s*.json")), key=lambda d: d["score"])["params"]
    u0 = (np.array(lib) - LO) / (HI - LO)
    es = cma.CMAEvolutionStrategy(np.clip(u0, 0.02, 0.98).tolist(), 0.07, {"bounds": [0, 1], "popsize": a.pop, "seed": 1, "verbose": -9})
    levels = tuple(float(x) for x in a.levels.split(","))
    t0, best = time.time(), (-9, None)
    hist: list[tuple[float, list[float]]] = []
    with get_context("spawn").Pool(a.workers, initializer=_init, initargs=(a.family,)) as pool:
        for gen in range(a.gens):
            cands = es.ask()
            if gen == 0:
                cands[0] = np.clip(u0, 0.0, 1.0)                                # reference: the library gait itself
            jobs, owner = [], []
            for ci, c in enumerate(cands):
                p = (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()
                for k in range(a.k):
                    jobs.append((a.objective, p, levels[k % len(levels)], 20000 + gen * 100 + k)); owner.append(ci)
            sc = np.array(pool.map(episode, jobs, chunksize=2))
            fit = [float(np.mean(sc[[i for i, o in enumerate(owner) if o == ci]])) for ci in range(len(cands))]
            es.tell(cands, [-f for f in fit])
            hist += [(fit[ci], (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()) for ci, c in enumerate(cands)]
            i = int(np.argmax(fit))
            if fit[i] > best[0]:
                best = (fit[i], (LO + np.clip(cands[i], 0, 1) * (HI - LO)).tolist())
            print(f"TSEARCH {a.objective} gen {gen + 1}/{a.gens} best-in-search {best[0] * 100:.1f} cm/s [{time.time() - t0:.0f}s]", flush=True)
        # selection on a COMMON set of terrains (the per-generation fits use different terrains, so their maximum is a lucky draw): library, the search's final mean and the 5 best candidates by fit
        pool_c = [("library", lib), ("final mean", (LO + np.clip(es.result.xfavorite, 0, 1) * (HI - LO)).tolist())] + [(f"top{r + 1}", p_) for r, (_, p_) in enumerate(sorted(hist, key=lambda t: -t[0])[:5])]
        sel = []
        for nm, p_ in pool_c:
            sc = pool.map(episode, [(a.objective, p_, lv, 30000 + 13 * k) for lv in (0.35, 0.7, 1.0) for k in range(8)], chunksize=2)
            sel.append(float(np.mean(sc)))
            print(f"TSEARCH select {a.objective} {nm}: {sel[-1] * 100:.1f} cm/s", flush=True)
        best = (max(sel), pool_c[int(np.argmax(sel))][1])
        out = {}
        for name, p in (("library", lib), ("searched", best[1])):
            out[name] = {}
            for lv in (0.0, 0.35, 0.7, 1.0):
                sc = pool.map(episode, [(a.objective, p, lv, 5000 + 17 * k) for k in range(36)], chunksize=2)
                out[name][lv] = (float(np.mean(sc)), float(np.mean([s < 0.0 for s in sc])))
        Path(f"data/selfmodel/terrain_gait_{a.objective}{a.tag}.json").write_text(json.dumps({"params": best[1], "library": lib, "fresh": out}, indent=1))
        for lv in (0.0, 0.35, 0.7, 1.0):
            print(f"TSEARCH_DONE {a.objective} level {lv}: library {out['library'][lv][0] * 100:5.1f} cm/s (stuck-or-backwards {out['library'][lv][1]:.2f}) | searched {out['searched'][lv][0] * 100:5.1f} cm/s ({out['searched'][lv][1]:.2f})", flush=True)


if __name__ == "__main__":
    main()
