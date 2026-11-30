"""Adaptive terrain curriculum for one gait: dense hills, valleys and flats (`generate_rugged`, several per square metre) whose height and depth grow ONLY after the gait has proved itself.

Ladder of amplitudes A (peak height / depth, cm): 2, 3, 4, 5, 6, 8, 10, 12, 14. At each stage:
  1. PROVE: score the current gait on 24 fresh terrains of amplitude A (14 s, 7 rad/s ramp). Pass (PASS = 0.3, set after the library baseline: it already makes 7 cm/s at A = 2 cm and 3 cm/s from 6 cm) = mean speed along the gait direction >= PASS x the library gait's flat speed AND fewer than 15 % of the
     episodes stuck / backwards. A passing gait advances without any search.
  2. LEARN: otherwise CMA-ES (warm start from the current gait, sigma 0.07, 16 candidates x 6 terrains per generation, terrains of amplitude A for 2/3 of the episodes and of the previous stage for 1/3 so earlier
     skill is retained), up to 30 generations; the winner is selected on common terrains among {start, final mean, 5 best by fit}; then PROVE again on fresh terrains. Two learning attempts per stage; if the gait
     still fails, the ladder stops: that amplitude is the limit.
At the end the ladder gait and the flat-tuned library gait are scored on fresh terrains at every amplitude reached (and on flat ground).

    python scripts/selfmodel/terrain_curriculum.py forward --workers 8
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
from petctl.sim.terrain import generate_rugged

LO = np.array([PARAM_BOUNDS[k][0] for k in PARAM_NAMES])
HI = np.array([PARAM_BOUNDS[k][1] for k in PARAM_NAMES])
DIRECTION = {"forward": lambda r: r.vx, "reverse": lambda r: -r.vx, "left": lambda r: r.vy, "right": lambda r: -r.vy}
LADDER = (0.02, 0.03, 0.04, 0.05, 0.06, 0.08, 0.10, 0.12, 0.14)
PASS, STUCK_MAX = 0.3, 0.15
_S: dict = {}


def episode(job: tuple[str, list[float], float, int]) -> float:
    obj, params, amp, seed = job
    if "sim" not in _S:
        _S["sim"] = build_sim(11, terrain=generate_rugged(0.0, 0))
    sim = _S["sim"]
    sim.set_terrain(generate_rugged(amp, seed))
    r = evaluate_gait(np.array(params), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    return float(DIRECTION[obj](r)) if r.ok else -0.1


def prove(pool, obj, params, amp, seed0, flat_speed, n=24):
    sc = np.array(pool.map(episode, [(obj, params, amp, seed0 + 17 * k) for k in range(n)], chunksize=2))
    return float(sc.mean()), float(np.mean(sc < 0.02)), bool(sc.mean() >= PASS * flat_speed and np.mean(sc < 0.02) < STUCK_MAX)


def learn(pool, obj, start, amp, amp_prev, gens, seed):
    u0 = np.clip((np.array(start) - LO) / (HI - LO), 0.02, 0.98)
    es = cma.CMAEvolutionStrategy(u0.tolist(), 0.07, {"bounds": [0, 1], "popsize": 16, "seed": seed, "verbose": -9})
    hist = []
    for gen in range(gens):
        cands = es.ask()
        if gen == 0:
            cands[0] = u0
        jobs, owner = [], []
        for ci, c in enumerate(cands):
            p = (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()
            for k in range(6):
                jobs.append((obj, p, amp if k % 3 else amp_prev, 70000 + seed * 1000 + gen * 100 + k)); owner.append(ci)
        sc = np.array(pool.map(episode, jobs, chunksize=2))
        fit = [float(np.mean(sc[[i for i, o in enumerate(owner) if o == ci]])) for ci in range(len(cands))]
        es.tell(cands, [-f for f in fit])
        hist += [(fit[ci], (LO + np.clip(c, 0, 1) * (HI - LO)).tolist()) for ci, c in enumerate(cands)]
    pool_c = [start, (LO + np.clip(es.result.xfavorite, 0, 1) * (HI - LO)).tolist()] + [p for _, p in sorted(hist, key=lambda t: -t[0])[:5]]
    sel = [float(np.mean(pool.map(episode, [(obj, p, amp, 90000 + seed * 100 + 13 * k) for k in range(16)], chunksize=2))) for p in pool_c]
    return pool_c[int(np.argmax(sel))], max(sel)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("objective", choices=tuple(DIRECTION))
    ap.add_argument("--workers", type=int, default=8)
    ap.add_argument("--gens", type=int, default=30)
    a = ap.parse_args()
    obj = a.objective
    lib = max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{obj}_n11_s*.json")), key=lambda d: d["score"])["params"]
    t0 = time.time()
    cur, ladder, amp_prev, reached = list(lib), [], LADDER[0], []
    with get_context("spawn").Pool(a.workers) as pool:
        flat_speed = float(np.mean(pool.map(episode, [(obj, lib, 0.0, 5000 + 17 * k) for k in range(12)], chunksize=2)))
        print(f"CURR {obj}: library flat speed {flat_speed * 100:.1f} cm/s; pass = {PASS * 100:.0f} % of it ({PASS * flat_speed * 100:.1f} cm/s), stuck < {STUCK_MAX * 100:.0f} %", flush=True)
        for si, amp in enumerate(LADDER):
            passed, attempts = False, 0
            v, st, ok = prove(pool, obj, cur, amp, 100000 + si * 1000, flat_speed)
            print(f"CURR {obj} stage {si + 1} A={amp * 100:.0f} cm: prove current gait {v * 100:.1f} cm/s, stuck {st:.2f} -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            while not ok and attempts < 2:
                attempts += 1
                cur, selv = learn(pool, obj, cur, amp, amp_prev, a.gens, seed=si * 10 + attempts)
                v, st, ok = prove(pool, obj, cur, amp, 200000 + si * 1000 + attempts * 100, flat_speed)
                print(f"CURR {obj} stage {si + 1} A={amp * 100:.0f} cm: learning attempt {attempts} (selection {selv * 100:.1f} cm/s) -> fresh {v * 100:.1f} cm/s, stuck {st:.2f} -> {'PASS' if ok else 'fail'} [{time.time() - t0:.0f}s]", flush=True)
            ladder.append({"amp": amp, "params": list(cur), "speed": v, "stuck": st, "passed": ok})
            if not ok:
                print(f"CURR {obj}: LIMIT reached at A = {amp * 100:.0f} cm", flush=True)
                break
            reached.append(amp); amp_prev = amp
        final = {}
        for name, p in (("library", lib), ("ladder", cur)):
            final[name] = {}
            for amp in (0.0,) + tuple(reached) + ((LADDER[len(reached)],) if len(reached) < len(LADDER) else ()):
                sc = np.array(pool.map(episode, [(obj, p, amp, 300000 + 17 * k) for k in range(24)], chunksize=2))
                final[name][amp] = (float(sc.mean()), float(np.mean(sc < 0.02)))
        Path(f"data/selfmodel/terrain_curriculum_{obj}.json").write_text(json.dumps({"ladder": ladder, "final": {k: {str(a_): v for a_, v in d.items()} for k, d in final.items()}, "flat_speed": flat_speed, "lib": lib}, indent=1))
        for amp in final["library"]:
            print(f"CURR_DONE {obj} A={amp * 100:4.0f} cm: library {final['library'][amp][0] * 100:5.1f} cm/s (stuck {final['library'][amp][1]:.2f}) | ladder gait {final['ladder'][amp][0] * 100:5.1f} (stuck {final['ladder'][amp][1]:.2f})", flush=True)


if __name__ == "__main__":
    main()
