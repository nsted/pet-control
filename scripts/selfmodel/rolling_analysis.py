"""Do the best rugged-terrain gaits ROLL? (owner 2026-11-30: "rolling seems to be useful for rugged terrain"). For the library and the rugged-curriculum gait of each translating direction, on 24 fresh rugged terrains at relief
0 / 4 / 8 / 12 cm: mean speed along the gait direction, mean whole-body roll rate about the long axis (rad/s, from gait_eval: all five sampled modules must roll the same way, the slowest one counts), and the fraction of episodes
that roll (|roll rate| > 1 rad/s). Output: ROLLAN lines.
    python scripts/selfmodel/rolling_analysis.py --workers 8
"""

from __future__ import annotations

import argparse
import glob
import json
import sys
from multiprocessing import get_context
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import terrain_curriculum as C  # noqa: E402

from petctl.rl.gait_eval import build_sim, evaluate_gait  # noqa: E402
from petctl.sim.terrain import generate_rugged  # noqa: E402

_S: dict = {}


def episode(job):
    obj, params, amp, seed = job
    if "sim" not in _S:
        _S["sim"] = build_sim(11, terrain=generate_rugged(0.0, 0))
    sim = _S["sim"]
    sim.set_terrain(generate_rugged(amp, seed))
    r = evaluate_gait(np.array(params), 11, seconds=14.0, sim=sim, max_target_rate=7.0)
    if not r.ok:
        return None
    return {"v": float(C.DIRECTION[obj](r)), "roll": float(r.roll_rate), "flipped": bool(r.flipped)}


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--workers", type=int, default=8)
    a = ap.parse_args()
    with get_context("spawn").Pool(a.workers) as pool:
        for obj in ("forward", "reverse", "left", "right"):
            lib = max((json.load(open(f)) for f in glob.glob(f"data/rl/gait_search/r7/{obj}_n11_s*.json")), key=lambda d: d["score"])["params"]
            lad = json.loads(Path(f"data/selfmodel/terrain_curriculum_{obj}.json").read_text())["ladder"][-1]["params"]
            for name, p in (("library", lib), ("curriculum", lad)):
                row = []
                for amp in (0.0, 0.04, 0.08, 0.12):
                    res = [x for x in pool.map(episode, [(obj, p, amp, 600000 + 17 * k) for k in range(24)], chunksize=2) if x is not None]
                    v = np.array([x["v"] for x in res]) * 100; ro = np.array([x["roll"] for x in res])
                    row.append(f"{amp * 100:2.0f} cm: {v.mean():5.1f} cm/s, roll {np.abs(ro).mean():4.2f} rad/s, rolling {np.mean(np.abs(ro) > 1.0) * 100:3.0f}%")
                print(f"ROLLAN {obj:8s} {name:10s} | " + " | ".join(row), flush=True)
    print("ROLLAN_DONE", flush=True)


if __name__ == "__main__":
    main()
