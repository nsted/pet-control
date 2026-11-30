"""Is a pure SLITHER (planar travelling wave, twist amplitude 0) competitive? CMA-ES over a slither-only subfamily of the CPG (f, dphi, a_yaw, taper_yaw, b_yaw0, b_yaw1, b_twist0, b_twist1; a_twist = taper_twist = 0)
for the forward objective, searched (a) on flat ground, (b) on rugged terrain (`generate_rugged`, relief 6 cm), 30 generations x 16 candidates x 6 terrains from several random starts (best kept), 7 rad/s ramp;
then the best slither of each search, the library forward gait and the rugged-curriculum forward gait are scored on 24 fresh terrains at relief 0 / 3 / 6 / 10 cm.
    python scripts/selfmodel/slither_search.py --workers 4
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import cma
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import terrain_curriculum as C  # noqa: E402

from petctl.rl.cpg import PARAM_BOUNDS, PARAM_NAMES  # noqa: E402

FREE = ("f", "dphi", "a_yaw", "taper_yaw", "b_yaw0", "b_yaw1", "b_twist0", "b_twist1")
IDX = [PARAM_NAMES.index(k) for k in FREE]
LO8 = np.array([PARAM_BOUNDS[k][0] for k in FREE]); HI8 = np.array([PARAM_BOUNDS[k][1] for k in FREE])


def full(u8) -> list[float]:
    p = np.zeros(11)
    for j, v in zip(IDX, LO8 + np.clip(u8, 0, 1) * (HI8 - LO8)):
        p[j] = v
    return p.tolist()


def search(pool, amp: float, seed: int, gens: int = 30):
    rng = np.random.default_rng(seed)
    es = cma.CMAEvolutionStrategy(rng.uniform(0.3, 0.7, len(FREE)).tolist(), 0.25, {"bounds": [0, 1], "popsize": 16, "seed": seed, "verbose": -9})
    best = (-9.0, None)
    for gen in range(gens):
        cands = es.ask()
        jobs = [("forward", full(c), amp, 400000 + seed * 1000 + gen * 10 + k) for c in cands for k in range(6)]
        sc = np.array(pool.map(C.episode, jobs, chunksize=2)).reshape(len(cands), 6).mean(1)
        es.tell(cands, (-sc).tolist())
        i = int(np.argmax(sc))
        if sc[i] > best[0]:
            best = (float(sc[i]), cands[i])
    return best


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args()
    lib = max((json.load(open(f)) for f in glob.glob("data/rl/gait_search/r7/forward_n11_s*.json")), key=lambda d: d["score"])["params"]
    lad = json.loads(Path("data/selfmodel/terrain_curriculum_forward.json").read_text())["ladder"][-1]["params"]
    gaits = {"library": lib, "rugged-curriculum gait": lad}
    with get_context("spawn").Pool(a.workers) as pool:
        for tag, amp in (("flat", 0.0), ("rugged 6 cm", 0.06)):
            res = [search(pool, amp, s) for s in range(3)]
            b = max(res, key=lambda t: t[0])
            gaits[f"slither searched on {tag}"] = full(b[1])
            print(f"SLITHER search on {tag}: best of 3 random starts {b[0] * 100:.1f} cm/s (in-search); params {dict(zip(FREE, np.round(LO8 + np.clip(b[1], 0, 1) * (HI8 - LO8), 2).tolist()))}", flush=True)
        for amp in (0.0, 0.03, 0.06, 0.10):
            row = []
            for name, p in gaits.items():
                sc = np.array(pool.map(C.episode, [("forward", p, amp, 500000 + 17 * k) for k in range(24)], chunksize=2))
                row.append(f"{name}: {sc.mean() * 100:5.1f}")
            print(f"SLITHER_DONE relief {amp * 100:4.0f} cm | " + " | ".join(row), flush=True)


if __name__ == "__main__":
    main()
